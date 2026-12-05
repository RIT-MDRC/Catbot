import signal
import subprocess
import sys
import time
from unittest.mock import Mock

import pytest
from catbot_supervisor.jobs import Jobs


@pytest.mark.parametrize(
    "commands", [{"bad": "shell"}, {"bad": []}, {"": ["cmd"]}, {"bad": ["cmd", 2]}]
)
def test_jobs_reject_unregistered_or_malformed_commands(commands):
    with pytest.raises(ValueError):
        Jobs(commands)


def test_only_registered_jobs_start_and_repeated_start_is_idempotent(monkeypatch):
    child = Mock(pid=123)
    child.poll.return_value = None
    spawn = Mock(return_value=child)
    monkeypatch.setattr(subprocess, "Popen", spawn)
    jobs = Jobs({"record": ["recorder", "--output", "/tmp/file"]})
    with pytest.raises(ValueError):
        jobs.start("unknown")
    jobs.start("record")
    jobs.start("record")
    assert jobs.running("record")
    spawn.assert_called_once_with(
        ["recorder", "--output", "/tmp/file"],
        start_new_session=True,
        stdin=subprocess.DEVNULL,
    )


def test_stop_escalates_and_cleans_descendants_after_leader_exit(monkeypatch):
    child = Mock(pid=123)
    child.poll.return_value = None
    monkeypatch.setattr(subprocess, "Popen", Mock(return_value=child))
    signals = []
    monkeypatch.setattr("os.killpg", lambda pid, sig: signals.append((pid, sig)))
    jobs = Jobs({"policy": ["policy"]})
    jobs.start("policy")
    jobs.stop("policy", 1)
    assert not jobs.running("policy")
    jobs.start("policy", 1)
    assert jobs.status("policy")["policy"]["state"] == "restarting"
    jobs.stop("policy", 1)
    jobs.tick(4)
    child.poll.return_value = 0
    jobs.tick(6)
    assert signals == [
        (123, signal.SIGINT),
        (123, signal.SIGTERM),
        (123, signal.SIGKILL),
    ]
    assert not jobs.children


def test_stopping_child_that_already_exited_is_reaped_without_escalation_wait(
    monkeypatch,
):
    child = Mock(pid=123)
    child.poll.return_value = None
    monkeypatch.setattr(subprocess, "Popen", Mock(return_value=child))
    signals = []
    monkeypatch.setattr("os.killpg", lambda pid, sig: signals.append((pid, sig)))
    jobs = Jobs({"policy": ["policy"]})
    jobs.start("policy")
    jobs.stop("policy", 1)
    signals.clear()  # drop the SIGINT sent by stop() itself
    child.poll.return_value = 0
    child.returncode = 0
    # Still inside the SIGTERM grace window: the reap must not wait for it.
    jobs.tick(2)
    assert not jobs.children and not jobs.stopping
    assert jobs.is_stopped("policy")
    # The group still gets one SIGKILL so descendants cannot outlive it.
    assert signals == [(123, signal.SIGKILL)]


def test_wait_stopped_returns_once_a_real_job_is_reaped():
    jobs = Jobs({"worker": [sys.executable, "-c", "import time; time.sleep(30)"]})
    try:
        jobs.start("worker")
        assert not jobs.is_stopped("worker")
        started = time.monotonic()
        jobs.stop("worker", started)
        assert jobs.wait_stopped("worker", timeout=8.0)
        # The worker dies on SIGINT; the reap must follow promptly, not
        # after the full 3 s + 2 s escalation grace for live processes.
        assert time.monotonic() - started < 3.0
        assert jobs.is_stopped("worker")
        assert not jobs.children and not jobs.stopping
    finally:
        jobs.close()


def test_wait_stopped_times_out_while_the_job_is_still_stopping(monkeypatch):
    child = Mock(pid=123)
    child.poll.return_value = None
    monkeypatch.setattr(subprocess, "Popen", Mock(return_value=child))
    monkeypatch.setattr("os.killpg", Mock())
    jobs = Jobs({"policy": ["policy"]})
    jobs.start("policy")
    jobs.stop("policy", time.monotonic())
    assert not jobs.wait_stopped("policy", timeout=0.3)
    assert not jobs.is_stopped("policy")
    assert jobs.status("policy")["policy"]["state"] == "stopping"


def test_wait_stopped_drives_the_escalation_to_sigkill(monkeypatch):
    child = Mock(pid=123)
    child.poll.return_value = None
    monkeypatch.setattr(subprocess, "Popen", Mock(return_value=child))
    signals = []
    monkeypatch.setattr("os.killpg", lambda pid, sig: signals.append(sig))
    jobs = Jobs({"policy": ["policy"]})
    jobs.start("policy")
    jobs.stop("policy", 0.0)
    signals.clear()  # drop the SIGINT sent by stop() itself

    def kill_on_sigkill(pid, sig):
        signals.append(sig)
        if sig == signal.SIGKILL:
            child.poll.return_value = -signal.SIGKILL

    monkeypatch.setattr("os.killpg", kill_on_sigkill)
    assert jobs.wait_stopped("policy", timeout=30.0)
    assert signals[0] == signal.SIGTERM
    assert signal.SIGKILL in signals
    assert jobs.is_stopped("policy")


def test_actual_local_job_is_reaped_on_close():
    jobs = Jobs({"worker": [sys.executable, "-c", "import time; time.sleep(30)"]})
    try:
        jobs.start("worker")
        child = jobs.children["worker"]
        assert jobs.running("worker")
    finally:
        jobs.close()
    assert child.poll() is not None
    assert not jobs.children


def test_restart_is_coalesced_and_rechecks_preflight_before_new_process(monkeypatch):
    children = [Mock(pid=123), Mock(pid=124)]
    children[0].poll.return_value = None
    children[1].poll.return_value = None
    spawn = Mock(side_effect=children)
    prepare = Mock()
    monkeypatch.setattr(subprocess, "Popen", spawn)
    monkeypatch.setattr("os.killpg", Mock())
    jobs = Jobs({"policy": ["policy"]}, before_start=prepare)
    jobs.start("policy", 0)
    jobs.restart("policy", 1)
    jobs.restart("policy", 2)
    assert spawn.call_count == 1
    jobs.tick(4)
    children[0].poll.return_value = 0
    jobs.tick(6)
    assert spawn.call_count == 2 and prepare.call_count == 2
    assert jobs.children["policy"].pid == 124
    jobs.restart("policy", 7)
    jobs.stop("policy", 7)
    jobs.tick(10)
    children[1].poll.return_value = 0
    jobs.tick(12)
    assert not jobs.pending and spawn.call_count == 2


def test_queued_restart_fails_closed_if_preflight_changes(monkeypatch):
    child = Mock(pid=1)
    child.poll.return_value = None
    monkeypatch.setattr(subprocess, "Popen", Mock(return_value=child))
    monkeypatch.setattr("os.killpg", Mock())
    prepare = Mock(side_effect=[None, ValueError("clock skew")])
    jobs = Jobs({"policy": ["worker"]}, before_start=prepare)
    jobs.start("policy")
    jobs.restart("policy", 0)
    jobs.tick(3)
    child.poll.return_value = 0
    jobs.tick(5)
    assert jobs.status("policy")["policy"]["state"] == "failed"
    assert "clock skew" in jobs.status("policy")["policy"]["error"]
