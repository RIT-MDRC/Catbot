"""Segmented, recoverable source journal and explicit MCAP capture commands."""

import json
import math
import os
import queue
import shutil
import threading
import time
import uuid
from pathlib import Path


class SessionRecorder:
    """One capture session folder under a recordings root.

    By default each recorder mints its own ``<timestamp>-<uuid>`` folder.
    Passing ``path`` attaches to a folder another recorder already minted,
    so the policy source journal and the supervisor MCAP bag for one run
    share a single session directory instead of creating lookalike
    siblings. Attaching writers use their own ``metadata_name`` and leave
    the ``complete`` marker to the session owner
    (``complete_on_close=False``); retention rotation runs only when a
    session is minted, once per session.
    """

    def __init__(
        self,
        root,
        metadata,
        *,
        segment_bytes=16777216,
        min_free_bytes=1073741824,
        retain=10,
        path=None,
        metadata_name="metadata.json",
        complete_on_close=True,
    ):
        if (
            any(
                type(value) is not int
                for value in (segment_bytes, min_free_bytes, retain)
            )
            or segment_bytes < 1
            or min_free_bytes < 0
            or retain < 1
        ):
            raise ValueError("invalid recording limits")
        if Path(metadata_name).name != metadata_name or not metadata_name:
            raise ValueError("metadata_name must be a plain file name")
        encoded_metadata = json.dumps(metadata, allow_nan=False, indent=2)
        self.root = Path(root).expanduser()
        self.root.mkdir(parents=True, exist_ok=True)
        self.segment_bytes, self.min_free_bytes = segment_bytes, min_free_bytes
        self.complete_on_close = complete_on_close
        minted = path is None
        if minted:
            self.path = self.root / (
                time.strftime("%Y%m%dT%H%M%S") + "-" + uuid.uuid4().hex
            )
            self.path.mkdir()
        else:
            self.path = Path(path).expanduser()
            self.path.mkdir(parents=True, exist_ok=True)
            # A session being written again is not complete, whatever a
            # previous owner left behind; retention must not reap it.
            (self.path / "complete").unlink(missing_ok=True)
        self.stream = None
        # Continue after any journal segments already in a shared folder
        # rather than appending a restarted sequence to the last one.
        existing = [
            int(segment.name[7:13])
            for segment in self.path.glob("source-??????.jsonl")
            if segment.name[7:13].isdigit()
        ]
        self.index = max(existing, default=-1) + 1
        self.sequence = 0
        (self.path / metadata_name).write_text(encoded_metadata)
        if minted:
            completed = sorted(
                p
                for p in self.root.iterdir()
                if p.is_dir() and (p / "complete").is_file()
            )
            for old in completed[: max(0, len(completed) - retain + 1)]:
                shutil.rmtree(old)

    def update_metadata(self, metadata):
        """Merge fields into the session metadata.json in place."""
        target = self.path / "metadata.json"
        merged = {}
        if target.is_file():
            try:
                existing = json.loads(target.read_text())
            except ValueError:
                existing = {}
            if isinstance(existing, dict):
                merged = existing
        merged.update(metadata)
        target.write_text(json.dumps(merged, allow_nan=False, indent=2))

    def append(self, kind, payload):
        self.append_encoded(encode_event(kind, payload, self.sequence))

    def append_encoded(self, data):
        """Write a frozen UTF-8 JSONL event without serializing it again."""
        if shutil.disk_usage(self.root).free < self.min_free_bytes:
            raise OSError("recording disk reserve reached")
        if self.stream is None or self.stream.tell() + len(data) > self.segment_bytes:
            self._close_segment()
            self.stream = (self.path / f"source-{self.index:06d}.jsonl").open("ab")
            self.index += 1
        self.stream.write(data)
        self.stream.flush()
        self.sequence += 1

    def _close_segment(self):
        if self.stream is not None:
            self.stream.flush()
            os.fsync(self.stream.fileno())
            self.stream.close()
            self.stream = None

    def close(self):
        self._close_segment()
        if self.complete_on_close:
            (self.path / "complete").touch()

    def mcap_command(self, topics, *, duration=60, size=268435456):
        if not topics or any(
            not isinstance(t, str) or not t.startswith("/") for t in topics
        ):
            raise ValueError("explicit absolute recording topics required")
        if duration <= 0 or size <= 0:
            raise ValueError("positive split limits required")
        # rosbag2 refuses an existing output directory, so a recording
        # restarted inside a shared session takes the next free name.
        output = self.path / "mcap"
        suffix = 2
        while output.exists():
            output = self.path / f"mcap-{suffix}"
            suffix += 1
        return [
            "ros2",
            "bag",
            "record",
            "-s",
            "mcap",
            "-o",
            str(output),
            "--max-bag-duration",
            str(duration),
            "--max-bag-size",
            str(size),
            *topics,
        ]


class SharedCapture:
    """The supervisor-owned capture session shared by policy and recording.

    The first claimant (policy start or a manual recording start) mints
    the session folder; the other attaches to the same folder. The
    session is marked complete only once every claim is released, so a
    recording that stops mid-run, or a policy that stops while a manual
    recording continues, does not complete (and expose to retention) a
    folder still being written.
    """

    def __init__(self, root):
        self.root = root
        self.recorder = None
        self.claims = set()

    @property
    def path(self):
        return self.recorder.path if self.recorder is not None else None

    def claim(self, name, metadata):
        if self.recorder is None:
            self.recorder = SessionRecorder(self.root, metadata)
        else:
            self.recorder.update_metadata(metadata)
        self.claims.add(name)
        return self.recorder

    def release(self, name):
        self.claims.discard(name)
        if self.recorder is not None and not self.claims:
            self.recorder.close()
            self.recorder = None

    def close(self):
        self.claims.clear()
        if self.recorder is not None:
            self.recorder.close()
            self.recorder = None


def encode_event(kind, payload, sequence):
    """Freeze source values and capture clocks before any writer queue delay."""
    return (
        json.dumps(
            {
                "sequence": sequence,
                "kind": kind,
                "wall_ns": time.time_ns(),
                "monotonic_ns": time.monotonic_ns(),
                "payload": payload,
            },
            allow_nan=False,
            separators=(",", ":"),
        )
        + "\n"
    ).encode("utf-8")


class SourceJournal:
    """Single-producer capture with bounded memory and bounded shutdown waiting."""

    def __init__(
        self,
        root,
        metadata,
        capacity=1024,
        *,
        path=None,
        metadata_name="metadata.json",
        complete_on_close=True,
    ):
        if type(capacity) is not int or capacity < 1:
            raise ValueError("journal capacity must be positive")
        self.queue = queue.Queue(maxsize=capacity)
        self.recorder = SessionRecorder(
            root,
            metadata,
            path=path,
            metadata_name=metadata_name,
            complete_on_close=complete_on_close,
        )
        self.dropped = 0
        self.error = ""
        self.closed = False
        self.sequence = 0
        self.high_watermark = 0
        self.stopping = threading.Event()
        self.thread = threading.Thread(target=self._write, daemon=True)
        self.thread.start()

    def submit(self, kind, payload):
        if self.closed or self.error or self.queue.full():
            self.dropped += 1
            return False
        try:
            self.queue.put_nowait(encode_event(kind, payload, self.sequence))
        except queue.Full:
            self.dropped += 1
            return False
        self.sequence += 1
        self.high_watermark = max(self.high_watermark, self.queue.qsize())
        return True

    def status(self):
        return {
            "submitted": self.sequence,
            "written_records": self.recorder.sequence,
            "capacity": self.queue.maxsize,
            "writer_alive": self.thread.is_alive(),
            "dropped": self.dropped,
            "error": self.error,
            "queue_depth": self.queue.qsize(),
            "high_watermark": self.high_watermark,
        }

    def _write(self):
        try:
            while not self.stopping.is_set() or not self.queue.empty():
                try:
                    item = self.queue.get(timeout=0.1)
                except queue.Empty:
                    continue
                self.recorder.append_encoded(item)
            self.recorder.append("capture_status", {"dropped": self.dropped})
            self.recorder.close()
        except (OSError, ValueError) as error:
            self.error = str(error)
            try:
                self.recorder._close_segment()
            except (OSError, ValueError):
                pass  # Preserve the original write error; leave the session incomplete.

    def close(self, timeout=5.0):
        """A stalled filesystem can outlive this wait, but cannot block shutdown."""
        if not math.isfinite(timeout) or timeout < 0:
            raise ValueError("journal close timeout must be finite and nonnegative")
        self.closed = True
        self.stopping.set()
        self.thread.join(timeout=timeout)
        if self.thread.is_alive():
            self.error = "source journal shutdown timed out"
