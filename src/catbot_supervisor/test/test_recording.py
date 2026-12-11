import json

import pytest
from catbot_policy.recording import SessionRecorder, SharedCapture, SourceJournal


def test_segment_order_metadata_and_completed_rotation(tmp_path):
    first = SessionRecorder(
        tmp_path, {"policy_hash": "abc"}, segment_bytes=1, min_free_bytes=0
    )
    first.append("feedback", {"value": 1})
    first.append("action", {"value": 2})
    rows = [json.loads(p.read_text()) for p in sorted(first.path.glob("*.jsonl"))]
    assert [r["sequence"] for r in rows] == [0, 1]
    assert [r["kind"] for r in rows] == ["feedback", "action"]
    assert json.loads((first.path / "metadata.json").read_text()) == {
        "policy_hash": "abc"
    }
    active = SessionRecorder(tmp_path, {}, min_free_bytes=0, retain=1)
    assert first.path.exists()
    first.close()
    final = SessionRecorder(tmp_path, {}, min_free_bytes=0, retain=1)
    assert not first.path.exists() and active.path.exists()
    active.close()
    final.close()


def test_disk_reserve_and_mcap_selection(tmp_path):
    recorder = SessionRecorder(tmp_path, {}, min_free_bytes=10**30)
    with pytest.raises(OSError, match="reserve"):
        recorder.append("action", {})
    command = recorder.mcap_command(["/policy/action"])
    assert command[3:5] == ["-s", "mcap"]
    with pytest.raises(ValueError):
        recorder.mcap_command(["--all"])
    recorder.close()


def test_source_journal_freezes_payload_and_finishes_with_capture_status(tmp_path):

    journal = SourceJournal(tmp_path, {"session": "test"})
    journal.recorder.min_free_bytes = 0
    payload = {"value": [1]}
    assert journal.submit("action", payload)
    payload["value"][0] = 2
    journal.close()
    rows = [
        json.loads(line)
        for file in sorted(journal.recorder.path.glob("*.jsonl"))
        for line in file.read_text().splitlines()
    ]
    assert rows[0]["payload"] == {"value": [1]}
    assert rows[-1]["payload"] == {"dropped": 0}
    assert (journal.recorder.path / "complete").exists()


def test_stalled_writer_has_bounded_close_and_source_timestamps(tmp_path, monkeypatch):
    import threading
    import time

    from catbot_policy import recording

    entered, release = threading.Event(), threading.Event()
    original = recording.SessionRecorder.append_encoded

    def blocked(self, data):
        entered.set()
        assert release.wait(2)
        original(self, data)

    monkeypatch.setattr(recording.SessionRecorder, "append_encoded", blocked)
    journal = recording.SourceJournal(tmp_path, {}, capacity=1)
    journal.recorder.min_free_bytes = 0
    monkeypatch.setattr(recording.time, "time_ns", lambda: 123)
    assert journal.submit("first", {})
    assert entered.wait(1)
    assert journal.submit("second", {})
    assert not journal.submit("overflow", {})
    monkeypatch.setattr(recording.time, "time_ns", lambda: 456)
    started = time.monotonic()
    journal.close(timeout=0.02)
    assert time.monotonic() - started < 0.5
    assert journal.status()["dropped"] == 1
    assert journal.error == "source journal shutdown timed out"
    assert not (journal.recorder.path / "complete").exists()
    release.set()
    journal.thread.join(timeout=2)
    assert not journal.thread.is_alive()
    rows = [
        json.loads(line)
        for p in journal.recorder.path.glob("*.jsonl")
        for line in p.read_text().splitlines()
    ]
    assert [row["wall_ns"] for row in rows[:2]] == [123, 123]


def test_shared_capture_one_folder_for_journal_and_mcap(tmp_path):
    capture = SharedCapture(tmp_path)
    # Policy claims first and mints the session; recording attaches.
    session = capture.claim("policy", {"operator": "hiro", "configuration": {}})
    journal = SourceJournal(
        tmp_path,
        {"session": "abc", "worker": {}, "parameters": {}},
        path=session.path,
        metadata_name="journal-metadata.json",
        complete_on_close=False,
    )
    journal.recorder.min_free_bytes = 0
    assert journal.submit("action", {"value": 1})
    recorder = capture.claim(
        "recording", {"policy_bundle_id": "bundle-1", "clock": {"offset": 0}}
    )
    assert recorder.path == session.path == journal.recorder.path
    command = recorder.mcap_command(["/policy/action"])
    assert command[command.index("-o") + 1] == str(session.path / "mcap")
    # One session folder total, holding both metadata files.
    assert [p for p in tmp_path.iterdir() if p.is_dir()] == [session.path]
    metadata = json.loads((session.path / "metadata.json").read_text())
    assert metadata["operator"] == "hiro"
    assert metadata["policy_bundle_id"] == "bundle-1"
    journal_metadata = json.loads((session.path / "journal-metadata.json").read_text())
    assert journal_metadata["session"] == "abc"
    journal.close()
    # Journal close alone does not complete the shared session.
    assert not (session.path / "complete").exists()
    assert list(session.path.glob("source-*.jsonl"))
    capture.release("recording")
    assert not (session.path / "complete").exists()
    capture.release("policy")
    assert (session.path / "complete").exists()
    assert capture.path is None


def test_shared_capture_recording_first_then_policy_reuses(tmp_path):
    capture = SharedCapture(tmp_path)
    recorder = capture.claim("recording", {"policy_bundle_id": "bundle-1"})
    session = capture.claim("policy", {"operator": "hiro"})
    assert session.path == recorder.path
    metadata = json.loads((session.path / "metadata.json").read_text())
    assert metadata == {"policy_bundle_id": "bundle-1", "operator": "hiro"}
    capture.release("policy")
    capture.release("recording")
    # The next run mints a fresh session instead of reusing the old one.
    assert capture.claim("policy", {}).path != session.path
    capture.close()


def test_mcap_restart_in_shared_session_takes_next_name(tmp_path):
    capture = SharedCapture(tmp_path)
    recorder = capture.claim("recording", {})
    first = recorder.mcap_command(["/policy/action"])
    (recorder.path / "mcap").mkdir()  # rosbag2 creates its output dir
    second = recorder.mcap_command(["/policy/action"])
    assert first[first.index("-o") + 1].endswith("/mcap")
    assert second[second.index("-o") + 1].endswith("/mcap-2")
    capture.close()


def test_attached_journal_continues_segment_numbering(tmp_path):
    capture = SharedCapture(tmp_path)
    session = capture.claim("policy", {})
    first = SourceJournal(
        tmp_path,
        {},
        path=session.path,
        metadata_name="journal-metadata.json",
        complete_on_close=False,
    )
    first.recorder.min_free_bytes = 0
    assert first.submit("action", {"value": 1})
    first.close()
    # A restarted policy attaches to the same folder and writes a new
    # segment instead of appending its restarted sequence to the old one.
    second = SourceJournal(
        tmp_path,
        {},
        path=session.path,
        metadata_name="journal-metadata.json",
        complete_on_close=False,
    )
    second.recorder.min_free_bytes = 0
    assert second.submit("action", {"value": 2})
    second.close()
    segments = sorted(p.name for p in session.path.glob("source-*.jsonl"))
    assert segments == ["source-000000.jsonl", "source-000001.jsonl"]
    capture.close()
