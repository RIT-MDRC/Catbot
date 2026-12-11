"""Clock offset bounds and a bounded compute probe in the inference environment."""

import contextlib
import json
import math
import os
import signal
import subprocess
import tempfile
from pathlib import Path

# Bounded boot grace shared by the Orin supervisor's Pi lease decisions:
# before the first probe has ever been received, an unseen Pi is waiting,
# not lost, for this long after supervisor start. Job starts stay blocked
# throughout by the waiting readiness/preflight reasons; only the loss
# declaration waits for the grace to expire.
BOOT_GRACE_SECONDS = 15.0


def pi_lease_lost(received, now, timeout, started_at, grace=BOOT_GRACE_SECONDS):
    """Whether the Pi probe lease counts as lost.

    A probe that has never arrived cannot be lost until the boot grace
    expires; after the first receipt the plain lease applies.
    """
    if received is None:
        return now - started_at > grace
    return not 0 <= now - received <= timeout


def wait_out_refusal(probe, timeout, *, clock, sleep, interval=0.05):
    """Re-check a start-gate refusal probe for a bounded wait.

    Returns "" as soon as the probe clears; otherwise the probe's
    refusal from the final sample at the deadline, so the surfaced
    reason is the same one an instantaneous check would have raised.
    """
    deadline = clock() + timeout
    while True:
        reason = probe()
        if not reason:
            return ""
        if clock() >= deadline:
            return reason
        sleep(interval)


def name_ground_acquisition(lifecycle, ground):
    """Surface ground acquisition behind an unavailable action stream.

    The hardware bridge withholds policy feedback until the depth
    ground estimate first acquires, so the policy publishes nothing
    and the lifecycle fault reads as a dead stream. When the ground
    tracker is still in first acquisition, name it instead; the fault
    itself, its timing, and the state are unchanged.
    """
    if lifecycle["fault"] != "policy action stream unavailable":
        return lifecycle
    if not ground or not ground.get("enabled") or ground.get("state") != "starting":
        return lifecycle
    age = ground.get("source_age_seconds")
    if age is None or not 0 <= age <= 2.0:
        return lifecycle
    detail = ground.get("detail") or "waiting for depth ground reference"
    reason = f"policy action stream unavailable: ground acquiring ({detail})"
    return {**lifecycle, "fault": reason, "detail": reason}


def pi_link_status(received, now, timeout):
    """Report observed supervisor availability without guessing physical power state."""
    age = None if received is None else now - received
    available = age is not None and 0 <= age <= timeout
    return {
        "available": available,
        "state": "connected"
        if available
        else "waiting"
        if received is None
        else "lost",
        "last_probe_age_seconds": age,
        "reason": ""
        if available
        else (
            "Pi unavailable: "
            + (
                "no supervisor probes received"
                if received is None
                else "supervisor connection lost"
            )
            + ". Pi may be powered off, disconnected, or its supervisor stopped. "
            "Power on the Pi and start its supervisor; policy and motion remain blocked."
        ),
    }


# Bounded policy startup windows. Loading and verifying a bundle and
# starting the inference worker legitimately take seconds, so "not ready"
# and "no action yet" are startup phases, not faults, until these expire.
# Motion stays gated on readiness itself (the Pi's wait_policy_ready step),
# so a generous ready window does not weaken safety; it only keeps the
# degraded signal meaningful.
POLICY_READY_TIMEOUT = 30.0
POLICY_FIRST_ACTION_TIMEOUT = 5.0


def policy_lifecycle(
    *,
    present,
    stopping,
    pending,
    error,
    ready,
    action_at,
    started_at,
    ready_at,
    now,
    timeout,
    ready_timeout=POLICY_READY_TIMEOUT,
    first_action_timeout=POLICY_FIRST_ACTION_TIMEOUT,
):
    """Derive the one policy lifecycle from job, readiness and stream facts.

    ``state`` is one of stopped, starting, awaiting_action, active,
    stopping, failed. ``active`` is true only when the policy is verified
    ready and its action stream is fresh; ``present`` stays true until the
    process is fully stopped and reaped (a pending restart counts as
    present, so consumers waiting for a stop never see one early).
    ``fault`` is the degraded reason, or "" when the phase is healthy:
    startup phases fault only after their bounded windows expire, while a
    stream that flowed and then stalls faults at the watchdog timeout,
    exactly as before.
    """
    if not present and not pending:
        state = "failed" if error else "stopped"
        return {
            "state": state,
            "active": False,
            "present": False,
            "fault": error,
            "detail": error if error else "standby",
        }
    if stopping:
        return {
            "state": "stopping",
            "active": False,
            "present": True,
            "fault": error,
            "detail": error if error else "policy stopping",
        }
    if pending or not ready:
        fault = ""
        if not pending and (started_at is None or now - started_at > ready_timeout):
            fault = "policy not ready"
        return {
            "state": "starting",
            "active": False,
            "present": True,
            "fault": fault,
            "detail": fault if fault else "policy starting",
        }
    if action_at is None:
        fault = ""
        if ready_at is None or now - ready_at > first_action_timeout:
            fault = "policy action stream unavailable"
        return {
            "state": "awaiting_action",
            "active": False,
            "present": True,
            "fault": fault,
            "detail": fault if fault else "policy awaiting first action",
        }
    if not 0 <= now - action_at <= timeout:
        return {
            "state": "awaiting_action",
            "active": False,
            "present": True,
            "fault": "policy action stream unavailable",
            "detail": "policy action stream unavailable",
        }
    return {
        "state": "active",
        "active": True,
        "present": True,
        "fault": "",
        "detail": "policy running",
    }


def recording_auto_start_reason(
    *,
    enabled,
    suppressed,
    active,
    policy_active,
    lease_lost,
    preflight_reason,
    disk_ready,
    attempt_age,
    interval=10.0,
):
    """Why the MCAP backup recorder is not starting itself, or "" to start.

    The recorder is a backup: it runs whenever the policy does, but an
    operator stop latches it off for the supervisor's lifetime, and the
    disk reserve that stops a running recording also blocks a restart.
    """
    if not enabled:
        return "recording auto-start disabled"
    if suppressed:
        return "recording stopped by operator"
    if active:
        return "recording already active"
    if not policy_active:
        return "policy not running"
    if lease_lost:
        return "Pi lease lost"
    if preflight_reason:
        return preflight_reason
    if not disk_ready:
        return "recording disk reserve reached"
    if attempt_age < interval:
        return "recording auto-start backing off"
    return ""


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class ClockMonitor:
    def __init__(self, tolerance=0.05, max_age=2.0, max_rtt=0.15):
        if not all(math.isfinite(v) and v > 0 for v in (tolerance, max_age, max_rtt)):
            raise ValueError("Clock limits must be positive and finite")
        self.tolerance, self.max_age, self.max_rtt = tolerance, max_age, max_rtt
        self.pending = {}
        self.offset = self.uncertainty = self.received = None
        self.reason = "clock exchange unavailable"

    def sent(self, identity, wall, now):
        self.pending = {
            key: value
            for key, value in self.pending.items()
            if now - value[1] <= self.max_age
        }
        self.pending[identity] = wall, now

    def reply(self, identity, origin, received, sent, wall_now, now):
        previous = self.pending.pop(identity, None)
        if previous is None:
            return False
        start, started_at = previous
        elapsed = now - started_at
        processing = sent - received
        if (
            origin != start
            or not all(math.isfinite(v) for v in (origin, received, sent, wall_now))
            or not 0 <= elapsed <= self.max_rtt
            or processing < 0
            or processing > elapsed + 0.001
            or abs((wall_now - start) - elapsed) > 0.005
        ):
            self.reason = "invalid clock exchange or local clock step"
            self.received = None
            return False
        self.offset = ((received - start) + (sent - wall_now)) / 2
        self.uncertainty = max(0.0, (elapsed - processing) / 2)
        self.received = now
        self.reason = ""
        return True

    def verdict(self, now):
        if self.received is None or not 0 <= now - self.received <= self.max_age:
            return self.reason or "clock exchange stale"
        if (
            self.offset is None
            or self.uncertainty is None
            or abs(self.offset) + self.uncertainty > self.tolerance
        ):
            return "Pi clock skew bound exceeds tolerance"
        return ""

    def status(self, now):
        reason = self.verdict(now)
        bound = (
            abs(self.offset) + self.uncertainty
            if self.offset is not None and self.uncertainty is not None
            else None
        )
        return {
            "offset_seconds": self.offset,
            "uncertainty_seconds": self.uncertainty,
            "bound_seconds": bound,
            "warning": not reason and bound is not None and bound >= 0.02,
            "reason": reason,
        }


class ComputeProbe:
    """One finite probe. No PyTorch import or blocking wait in the ROS process."""

    def __init__(self, parameters, timeout=30.0):
        self.parameters, self.timeout = parameters, timeout
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("Compute probe timeout must be positive and finite")
        self.files = contextlib.ExitStack()
        self.child = self.output = self.started = None
        self.available = False
        self.reason = "compute probe pending"

    def start(self, now):
        p = self.parameters
        try:
            # catbot_policy is owned by catbot-orin; only the Orin workspace
            # has it. Import lazily so Pi-side supervisor code and Catbot's
            # standalone tests work without the policy package.
            from catbot_policy.configuration import inference_python
            from catbot_policy.worker_launch import WorkerLaunchSpec

            project = Path(str(p["policy_worker_project"])).expanduser()
            device = str(p["policy_device"])
            environment, sync = WorkerLaunchSpec.resolve(
                device, project, p["policy_worker_environment"], p["policy_worker_sync"]
            )
            if device.startswith("cuda"):
                if sync:
                    raise ValueError("CUDA preflight requires its prepared environment")
                project = project / "cuda"
            spec = WorkerLaunchSpec.build(
                project,
                str(p["policy_uv_executable"]),
                [
                    str(
                        Path(str(p["policy_worker_project"])).expanduser()
                        / "run_worker.py"
                    ),
                    "--preflight",
                ],
                device=device,
                environment=environment,
                sync=sync,
                python=inference_python(device, str(p["policy_python"])),
            )
            self.output = self.files.enter_context(tempfile.TemporaryFile())  # noqa: SIM115 - ExitStack owns process-lifetime output
            self.child = subprocess.Popen(
                spec.command,
                env=spec.environment,
                stdin=subprocess.DEVNULL,
                stdout=self.output,
                start_new_session=True,
            )
            self.started = now
        except (ImportError, OSError, ValueError) as error:
            self.reason = str(error)
            self.close()

    def tick(self, now):
        if self.child is None:
            return
        code = self.child.poll()
        if code is None and now - self.started < self.timeout:
            return
        if code is None:
            self.reason = "compute probe timed out"
            self.close()
            return
        if self.output is None:
            raise RuntimeError("Compute probe has no output stream")
        self.output.seek(0)
        raw = self.output.read(131073)
        try:
            result = json.loads(raw)
            self.available = (
                code == 0
                and result.get("type") == "preflight"
                and result.get("available") is True
                and result.get("device") == str(self.parameters["policy_device"])
            )
            self.reason = "" if self.available else "compute device unavailable"
        except (ValueError, AttributeError):
            self.reason = "invalid compute probe response"
        self.close()

    def close(self):
        if self.child is not None:
            try:
                os.killpg(self.child.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            self.child.wait(timeout=3)
            self.child = None
        if self.output is not None:
            self.files.close()
            self.output = None


def verdict(resources, clock, compute, now, max_temperature, min_disk):
    if resources is None:
        return "resource sample unavailable"
    errors = [
        error for error in resources["errors"] if not error.startswith("cpu/memory:")
    ]
    if errors:
        return "; ".join(errors)
    if (
        resources["temperature_c"] is None
        or resources["temperature_c"] >= max_temperature
    ):
        return "Orin temperature exceeds limit"
    if resources["disk_free_bytes"] < min_disk:
        return "Orin disk space below limit"
    return clock.verdict(now)


def compute_warning(resources, compute):
    """Report compute probe and CPU telemetry issues without blocking startup."""
    issues = (
        []
        if resources is None
        else [error for error in resources["errors"] if error.startswith("cpu/memory:")]
    )
    if not compute.available and compute.reason != "compute probe pending":
        issues.append(compute.reason or "compute device unavailable")
    return "; ".join(issues)
