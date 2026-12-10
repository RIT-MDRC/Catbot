from types import SimpleNamespace

import pytest
from catbot_supervisor.preflight import ClockMonitor, compute_warning, verdict


@pytest.mark.parametrize(
    "offset,uncertainty,warning,rejected",
    [
        (0.0, 0.019, False, False),
        (0.0, 0.02, True, False),
        (0.0, 0.025, True, False),
        (-0.02, 0.0, True, False),
        (0.019, 0.001, True, False),
        (0.0151, 0.0048, False, False),
        (0.0151, 0.0, False, False),
        (0.05, 0.0, True, False),
        (0.001, 0.05, False, True),
    ],
)
def test_clock_status_warning_and_rejection(offset, uncertainty, warning, rejected):
    clock = ClockMonitor()
    clock.offset, clock.uncertainty, clock.received = offset, uncertainty, 10.0
    clock.reason = ""
    status = clock.status(10.1)
    assert status["bound_seconds"] == pytest.approx(abs(offset) + uncertainty)
    assert status["warning"] is warning
    assert bool(status["reason"]) is rejected
    assert clock.status(13.0)["reason"] == "clock exchange stale"


@pytest.mark.parametrize("offset,passes", [(0.0, True), (0.05, False), (-0.05, False)])
def test_clock_exchange_bounds_skew_in_both_directions(offset, passes):
    clock = ClockMonitor()
    clock.sent(1, 100, 10)
    assert clock.reply(1, 100, 100.002 + offset, 100.003 + offset, 100.005, 10.005)
    assert clock.offset == pytest.approx(offset)
    assert clock.uncertainty == pytest.approx(0.002)
    assert bool(not clock.verdict(10.01)) == passes
    assert clock.verdict(13) == "clock exchange stale"
    assert not clock.reply(1, 100, 100, 100, 100, 10)


@pytest.mark.parametrize(
    "origin,rx,tx,end,now",
    [
        (99, 100, 100, 100.01, 10.01),
        (100, 101, 100, 100.01, 10.01),
        (100, 100, 100, 200, 10.01),
        (100, 100, 100, 100.5, 10.5),
    ],
)
def test_invalid_or_delayed_clock_exchange_cannot_pass(origin, rx, tx, end, now):
    clock = ClockMonitor()
    clock.sent(1, 100, 10)
    assert not clock.reply(1, origin, rx, tx, end, now)
    assert clock.verdict(now)


def test_preflight_rejects_temperature_disk_and_unknown():
    resources = {"errors": [], "temperature_c": 50, "disk_free_bytes": 100}
    compute = SimpleNamespace(available=True, reason="no CUDA")
    clock = ClockMonitor()
    clock.sent(1, 100, 10)
    clock.reply(1, 100, 100.001, 100.001, 100.002, 10.002)
    assert not verdict(resources, clock, compute, 10.01, 80, 10)
    assert verdict(None, clock, compute, 10.01, 80, 10)
    resources["temperature_c"] = 81
    assert "temperature" in verdict(resources, clock, compute, 10.01, 80, 10)
    resources["temperature_c"] = 50
    assert "disk" in verdict(resources, clock, compute, 10.01, 80, 101)
    compute.available = False
    assert not verdict(resources, clock, compute, 10.01, 80, 10)
    assert "CUDA" in compute_warning(resources, compute)
    resources["errors"] = ["cpu/memory: unavailable"]
    assert not verdict(resources, clock, compute, 10.01, 80, 10)
    assert "cpu/memory" in compute_warning(resources, compute)
    resources["errors"] = ["disk: unavailable"]
    assert "disk" in verdict(resources, clock, compute, 10.01, 80, 10)


def _lifecycle(**overrides):
    from catbot_supervisor.preflight import policy_lifecycle

    state = {
        "present": True,
        "stopping": False,
        "pending": False,
        "error": "",
        "ready": False,
        "action_at": None,
        "started_at": 0.0,
        "ready_at": None,
        "now": 10.0,
        "timeout": 0.25,
    }
    state.update(overrides)
    return policy_lifecycle(**state)


def test_policy_stopped_is_standby_and_failed_surfaces_the_error():
    stopped = _lifecycle(present=False, started_at=None)
    assert stopped["state"] == "stopped"
    assert not stopped["active"] and not stopped["present"]
    assert stopped["fault"] == ""

    failed = _lifecycle(present=False, error="job exited (1)", started_at=None)
    assert failed["state"] == "failed"
    assert not failed["active"] and not failed["present"]
    assert "job exited" in failed["fault"]


def test_policy_starting_is_not_active_and_not_degraded_within_grace():
    starting = _lifecycle(now=29.9)
    assert starting["state"] == "starting"
    assert starting["present"] and not starting["active"]
    assert starting["fault"] == ""


def test_policy_starting_past_ready_grace_is_degraded_not_ready():
    starting = _lifecycle(now=30.1)
    assert starting["state"] == "starting"
    assert not starting["active"]
    assert "not ready" in starting["fault"]


def test_policy_awaiting_first_action_within_grace_is_not_degraded():
    awaiting = _lifecycle(ready=True, ready_at=9.0, now=13.9)
    assert awaiting["state"] == "awaiting_action"
    assert awaiting["present"] and not awaiting["active"]
    assert awaiting["fault"] == ""


def test_policy_awaiting_first_action_past_grace_reports_stream_unavailable():
    awaiting = _lifecycle(ready=True, ready_at=9.0, now=14.1)
    assert awaiting["state"] == "awaiting_action"
    assert not awaiting["active"]
    assert "stream unavailable" in awaiting["fault"]


def test_policy_active_requires_ready_and_a_fresh_action_stream():
    active = _lifecycle(ready=True, ready_at=9.0, action_at=10.0, now=10.1)
    assert active["state"] == "active"
    assert active["active"] and active["present"]
    assert active["fault"] == ""


def test_policy_established_stream_going_stale_is_degraded_as_before():
    stale = _lifecycle(ready=True, ready_at=9.0, action_at=9.0, now=10.1)
    assert not stale["active"]
    assert "stream unavailable" in stale["fault"]


def test_policy_stopping_is_neither_active_nor_degraded():
    stopping = _lifecycle(stopping=True, ready=True, action_at=10.0, now=10.1)
    assert stopping["state"] == "stopping"
    assert stopping["present"] and not stopping["active"]
    assert stopping["fault"] == ""


def test_policy_stopping_after_a_crash_keeps_the_error_visible():
    stopping = _lifecycle(stopping=True, error="job exited (1)")
    assert stopping["state"] == "stopping"
    assert not stopping["active"]
    assert "job exited" in stopping["fault"]


def test_policy_pending_restart_counts_as_present_but_not_active():
    restarting = _lifecycle(present=False, pending=True, started_at=None)
    assert restarting["state"] == "starting"
    assert restarting["present"] and not restarting["active"]
    assert restarting["fault"] == ""


def test_pi_lease_boot_grace():
    from catbot_supervisor.preflight import pi_lease_lost

    # Never received: not lost inside the boot grace, lost after it.
    assert not pi_lease_lost(None, 10.0, 0.5, started_at=0.0)
    assert not pi_lease_lost(None, 15.0, 0.5, started_at=0.0)
    assert pi_lease_lost(None, 15.01, 0.5, started_at=0.0)
    # Received: the plain lease applies regardless of the grace.
    assert not pi_lease_lost(9.9, 10.0, 0.5, started_at=0.0)
    assert pi_lease_lost(9.4, 10.0, 0.5, started_at=0.0)


def test_wait_out_refusal_returns_as_soon_as_the_probe_clears():
    from catbot_supervisor.preflight import wait_out_refusal

    clock = {"now": 0.0}
    answers = iter(["busy", "busy", ""])
    result = wait_out_refusal(
        lambda: next(answers),
        5.0,
        clock=lambda: clock["now"],
        sleep=lambda seconds: clock.__setitem__("now", clock["now"] + seconds),
    )
    assert result == ""
    assert clock["now"] == pytest.approx(0.1)


def test_wait_out_refusal_surfaces_the_final_refusal_at_the_deadline():
    from catbot_supervisor.preflight import wait_out_refusal

    clock = {"now": 0.0}
    calls = {"count": 0}

    def probe():
        calls["count"] += 1
        return f"refusal {calls['count']}"

    result = wait_out_refusal(
        probe,
        0.2,
        clock=lambda: clock["now"],
        sleep=lambda seconds: clock.__setitem__("now", clock["now"] + seconds),
    )
    # The refusal from the last sample at the deadline, not the first.
    assert result == "refusal 5"
    assert clock["now"] == pytest.approx(0.2)


def _fault_lifecycle(fault):
    return {
        "state": "awaiting_action",
        "active": False,
        "present": True,
        "fault": fault,
        "detail": fault,
    }


def test_ground_acquisition_is_named_behind_an_unavailable_stream():
    from catbot_supervisor.preflight import name_ground_acquisition

    ground = {
        "enabled": True,
        "state": "starting",
        "source_age_seconds": 0.3,
        "detail": "Waiting for depth ground reference",
        "error": "",
    }
    result = name_ground_acquisition(
        _fault_lifecycle("policy action stream unavailable"), ground
    )
    assert "ground acquiring" in result["fault"]
    assert "Waiting for depth ground reference" in result["fault"]
    assert result["detail"] == result["fault"]
    # Only the naming changes: state and activity are untouched.
    assert result["state"] == "awaiting_action"
    assert result["active"] is False


@pytest.mark.parametrize(
    "ground",
    [
        {
            "enabled": False,
            "state": "starting",
            "source_age_seconds": 0.1,
            "detail": "x",
        },
        {
            "enabled": True,
            "state": "active",
            "source_age_seconds": 0.1,
            "detail": "Tracking floor",
        },
        {
            "enabled": True,
            "state": "starting",
            "source_age_seconds": None,
            "detail": "x",
        },
        {
            "enabled": True,
            "state": "starting",
            "source_age_seconds": 3.0,
            "detail": "x",
        },
        {"enabled": True, "state": "error", "source_age_seconds": 0.1, "detail": "x"},
    ],
)
def test_ground_acquisition_naming_requires_fresh_acquiring_status(ground):
    from catbot_supervisor.preflight import name_ground_acquisition

    lifecycle = _fault_lifecycle("policy action stream unavailable")
    assert name_ground_acquisition(lifecycle, ground) is lifecycle


def test_ground_acquisition_naming_ignores_other_faults():
    from catbot_supervisor.preflight import name_ground_acquisition

    ground = {
        "enabled": True,
        "state": "starting",
        "source_age_seconds": 0.1,
        "detail": "x",
    }
    lifecycle = _fault_lifecycle("policy not ready")
    assert name_ground_acquisition(lifecycle, ground) is lifecycle


@pytest.mark.parametrize(
    "received,now,state",
    [(None, 10, "waiting"), (9, 10, "lost"), (11, 10, "lost"), (9.9, 10, "connected")],
)
def test_pi_absence_has_actionable_reason_and_recovery(received, now, state):
    from catbot_supervisor.preflight import pi_link_status

    status = pi_link_status(received, now, 0.5)
    assert status["state"] == state
    assert status["available"] == (state == "connected")
    if state != "connected":
        assert "Pi unavailable" in status["reason"]
        assert "powered off" in status["reason"]
        assert "motion remain blocked" in status["reason"]
    else:
        assert status["reason"] == ""


def _auto_start_reason(**overrides):
    from catbot_supervisor.preflight import recording_auto_start_reason

    state = {
        "enabled": True,
        "suppressed": False,
        "active": False,
        "policy_active": True,
        "lease_lost": False,
        "preflight_reason": "",
        "disk_ready": True,
        "attempt_age": 60.0,
    }
    state.update(overrides)
    return recording_auto_start_reason(**state)


def test_recording_auto_start_runs_with_a_healthy_policy():
    assert _auto_start_reason() == ""


@pytest.mark.parametrize(
    "overrides,fragment",
    [
        ({"enabled": False}, "disabled"),
        ({"suppressed": True}, "operator"),
        ({"active": True}, "already active"),
        ({"policy_active": False}, "policy not running"),
        ({"lease_lost": True}, "lease"),
        ({"preflight_reason": "clock offset"}, "clock offset"),
        ({"disk_ready": False}, "disk reserve"),
        ({"attempt_age": 9.9}, "backing off"),
    ],
)
def test_recording_auto_start_refusals(overrides, fragment):
    assert fragment in _auto_start_reason(**overrides)


def test_recording_auto_start_attempt_interval_boundary():
    assert _auto_start_reason(attempt_age=10.0) == ""
    assert _auto_start_reason(attempt_age=5.0, interval=5.0) == ""


def test_recording_auto_start_is_the_supervisor_default():
    from catbot_supervisor.configuration import ORIN_DEFAULTS

    assert ORIN_DEFAULTS["recording_auto_start"] is True


def test_future_pi_probe_receipt_does_not_keep_lease_alive():
    from catbot_supervisor.preflight import pi_lease_lost

    assert pi_lease_lost(10.1, 10.0, 1.0, started_at=0.0)
