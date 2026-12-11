"""Adversarial link decisions without ROS, clocks, or hardware."""

import math

import pytest
from catbot_supervisor.core import (
    ActionGate,
    Limits,
    Mode,
    status_bool,
    status_float,
    status_sequence,
    status_string,
    status_uint32,
    status_uint64,
)


@pytest.mark.parametrize(
    ("value", "expected"),
    [(None, 0), (-1, 0), (0, 0), (1.9, 1), ("7", 7), ("bad", 0)],
)
def test_status_sequence_normalizes_unsigned_values(value, expected):
    result = status_sequence(value)
    assert type(result) is int
    assert result == expected


@pytest.mark.parametrize(
    ("value", "expected"),
    [(None, 0), (-1, 0), (0, 0), (12, 12), (0x100000000, 0xFFFFFFFF)],
)
def test_status_uint32_normalizes_values(value, expected):
    result = status_uint32(value)
    assert type(result) is int
    assert result == expected


@pytest.mark.parametrize(
    ("value", "expected"),
    [(None, 0), (-1, 0), (0, 0), (12, 12), ("42", 42)],
)
def test_status_uint64_normalizes_values(value, expected):
    result = status_uint64(value)
    assert type(result) is int
    assert result == expected


@pytest.mark.parametrize(
    ("value", "expected"),
    [(None, 0.0), (float("nan"), 0.0), (float("inf"), 0.0), (3, 3.0)],
)
def test_status_float_normalizes_values(value, expected):
    result = status_float(value)
    assert type(result) is float
    assert result == expected


@pytest.mark.parametrize(
    ("value", "expected"),
    [(None, ""), (False, "False"), (7, "7"), ("ready", "ready")],
)
def test_status_string_normalizes_values(value, expected):
    result = status_string(value)
    assert type(result) is str
    assert result == expected


@pytest.mark.parametrize(
    ("value", "expected"),
    [(None, False), (0, False), (1, True), ("", False), ("false", True)],
)
def test_status_bool_normalizes_values(value, expected):
    result = status_bool(value)
    assert type(result) is bool
    assert result is expected


def healthy(mode=Mode.READY, blend_steps=0):
    gate = ActionGate(
        Limits(
            action_age=0.25,
            heartbeat_age=0.5,
            max_rtt=0.15,
            max_jitter=0.05,
            future_tolerance=0.02,
        ),
        blend_steps=blend_steps,
    )
    probe = gate.probe(10.0)
    assert gate.heartbeat("session", 1, False, probe, 10.01)
    gate.mode = mode
    return gate


def action(gate, **changes):
    values = {
        "session": "session",
        "sequence": 1,
        "stamp": 100.0,
        "wall_now": 100.01,
        "now": 10.02,
        "names": ["flk"],
        "positions": [1.0],
    }
    values.update(changes)
    return gate.action(**values)


def test_gate_tracks_actions_in_ready_but_only_forwards_running():
    gate = healthy()
    assert not action(gate)
    gate.start(10.03)
    assert action(gate, sequence=2, stamp=100.02)
    assert gate.mode == Mode.RUNNING


@pytest.mark.parametrize(
    "changes,reason",
    [
        ({"session": "other"}, "session"),
        ({"stamp": 99.0}, "stale"),
        ({"stamp": 101.0}, "clocks"),
        ({"stamp": math.nan}, "stale"),
        ({"stamp": math.inf}, "stale"),
        ({"names": []}, "malformed"),
        ({"names": ["flk", "flk"], "positions": [1.0, 2.0]}, "malformed"),
        ({"positions": [math.nan]}, "malformed"),
        ({"positions": [math.inf]}, "malformed"),
    ],
)
def test_bad_actions_degrade_and_never_forward(changes, reason):
    gate = healthy(Mode.RUNNING)
    assert not action(gate, **changes)
    assert gate.mode == Mode.DEGRADED
    assert reason in gate.reason


@pytest.mark.parametrize("sequence", [0, 1, 3, 100])
def test_duplicate_reordered_or_gapped_actions_fail(sequence):
    gate = healthy(Mode.RUNNING)
    assert action(gate)
    assert not action(gate, sequence=sequence)
    assert gate.mode == Mode.DEGRADED


@pytest.mark.parametrize("mode", [Mode.BOOT, Mode.IDLE])
def test_closed_gate_resynchronizes_forward_gaps_without_forwarding(mode):
    gate = healthy(mode)
    assert not action(gate, sequence=1)
    assert gate.action_sequence == 1
    assert not action(gate, sequence=4, stamp=99.0)
    assert gate.action_sequence == 1
    assert not action(gate, sequence=4, stamp=100.02)
    assert gate.action_sequence == 4
    assert not action(gate, sequence=4, stamp=100.03)
    assert gate.action_sequence == 4
    assert not action(gate, sequence=3, stamp=100.03)
    assert gate.action_sequence == 4
    assert not action(gate, sequence=5, stamp=100.03)
    assert gate.action_sequence == 5


@pytest.mark.parametrize(
    "changes",
    [
        {"session": "other"},
        {"stamp": 99.0},
        {"stamp": 101.0},
        {"stamp": math.nan},
        {"names": []},
        {"positions": [math.nan]},
    ],
)
def test_idle_gap_cannot_bypass_action_validation(changes):
    gate = healthy(Mode.IDLE)
    action(gate, sequence=1)
    assert not action(gate, sequence=4, **changes)
    assert gate.action_sequence == 1
    assert gate.action_at == 10.02
    assert not action(gate, sequence=4, stamp=100.02)
    assert gate.action_sequence == 4


@pytest.mark.parametrize("mode", [Mode.READY, Mode.HOLDING, Mode.RUNNING])
def test_open_or_armed_gate_never_resynchronizes_a_gap(mode):
    gate = healthy(mode)
    action(gate, sequence=1)
    assert not action(gate, sequence=3, stamp=100.02)
    assert gate.action_sequence == 1
    assert gate.mode == (Mode.DEGRADED if mode != Mode.HOLDING else Mode.HOLDING)
    with pytest.raises(ValueError):
        gate.start(10.03)


def test_timestamp_regression_even_if_age_is_fresh():
    gate = healthy(Mode.RUNNING)
    assert action(gate)
    assert not action(gate, sequence=2, stamp=99.99)
    assert "regressed" in gate.reason


@pytest.mark.parametrize(
    "fault,reason",
    [
        ("heartbeat", "heartbeat lost"),
        ("actions", "action stream stale"),
        ("probe", "probe echo lost"),
        ("degraded", "reported degraded"),
        ("rtt", "RTT or jitter"),
        ("jitter", "RTT or jitter"),
    ],
)
def test_link_faults_close_running_gate(fault, reason):
    gate = healthy(Mode.RUNNING)
    assert action(gate)
    now = 10.03
    if fault == "heartbeat":
        gate.heartbeat_at = 9.0
    elif fault == "actions":
        now, gate.heartbeat_at, gate.probe_at = 10.4, 10.4, 10.4
    elif fault == "probe":
        gate.probe_at = 9.0
    elif fault == "degraded":
        gate.orin_degraded = True
    elif fault == "rtt":
        gate.rtt = 0.2
    else:
        gate.jitter = 0.1
    assert not gate.check(now)
    assert reason in gate.reason
    if fault == "degraded":
        # An Orin degraded report without a freshness detail is a hard
        # fault: it degrades on the first trip, as before.
        assert gate.mode == Mode.DEGRADED
        return
    # Freshness-class faults close the gate on the trip (the check
    # fails, so nothing forwards) but degrade only once the failure
    # persists for the whole latch window.
    assert gate.mode == Mode.RUNNING
    later = now + gate.freshness_window
    if fault != "heartbeat":
        gate.heartbeat_at = later
    if fault in ("actions", "rtt", "jitter"):
        gate.probe_at = later
    assert not gate.check(later)
    assert gate.mode == Mode.DEGRADED
    assert reason in gate.reason


def test_transient_heartbeat_gap_never_degrades_a_running_gate():
    gate = healthy(Mode.RUNNING)
    assert action(gate)
    gate.heartbeat_at = gate.probe_at = 9.0
    assert not gate.check(10.03)
    assert gate.mode == Mode.RUNNING
    # The stream recovers inside the latch window: healthy again, and
    # the gate never left RUNNING.
    probe = gate.probe(10.5)
    assert gate.heartbeat("session", 2, False, probe, 10.51)
    assert gate.mode == Mode.RUNNING
    assert gate.reason == "Orin action stream stale"
    assert action(gate, sequence=2, stamp=100.5, wall_now=100.51, now=10.52)
    assert gate.reason == "healthy"


def test_probe_echoes_are_consumed_once_and_expire():
    gate = healthy()
    rtt = gate.rtt
    assert gate.heartbeat("session", 2, False, 1, 10.02)
    assert gate.rtt == rtt
    old = gate.probe(10.03)
    gate.probe(11.0)
    assert old not in gate.probes
    gate.heartbeat("session", 3, False, old, 11.01)
    assert "probe" in gate.reason


def test_rtt_jitter_is_measured_from_pi_round_trips():
    gate = healthy()
    probe = gate.probe(10.1)
    assert gate.heartbeat("session", 2, False, probe, 10.15)
    assert gate.rtt == pytest.approx(0.05)
    assert gate.jitter == pytest.approx(0.008)


@pytest.mark.parametrize("sequence", [0, 1])
def test_replayed_heartbeat_does_not_refresh_lease(sequence):
    gate = healthy()
    before = gate.heartbeat_at
    # Stay within the link's time limits so a missing replay check cannot pass
    # this test by tripping an unrelated timeout.
    assert not gate.heartbeat("session", sequence, False, 0, 10.03)
    assert gate.heartbeat_at == before
    assert gate.mode == Mode.DEGRADED


def test_session_restart_latches_until_explicit_recovery():
    gate = healthy(Mode.RUNNING)
    assert not gate.heartbeat("new", 1, False, 0, 10.02)
    gate.emergency(gate.reason)
    latched_reason = gate.reason
    assert not action(gate)
    gate.heartbeat("session", 2, False, 0, 10.03)
    assert gate.mode == Mode.EMERGENCY
    assert gate.reason == latched_reason
    gate.recover()
    assert gate.mode == Mode.IDLE
    probe = gate.probe(11.0)
    assert gate.heartbeat("new", 1, False, probe, 11.01)
    assert gate.session == "new"


@pytest.mark.parametrize("value", [0, -1, math.nan, math.inf])
def test_invalid_limits_fail_closed(value):
    with pytest.raises(ValueError):
        Limits(action_age=value)


def test_running_requires_ready_and_fresh_action():
    gate = healthy(Mode.IDLE)
    with pytest.raises(ValueError):
        gate.start(10.02)
    gate.mode = Mode.READY
    with pytest.raises(ValueError, match="stale"):
        gate.start(10.02)


def test_local_holding_requires_explicit_run_and_fresh_policy():
    gate = healthy(Mode.HOLDING)
    with pytest.raises(ValueError, match="Orin action stream stale"):
        gate.start(10.02)
    assert not action(gate)
    assert gate.mode == Mode.HOLDING
    gate.start(10.03)
    assert gate.mode == Mode.RUNNING


def test_idle_or_degraded_orin_does_not_interrupt_local_hold():
    gate = healthy(Mode.HOLDING)
    # Missing/degraded Orin is irrelevant to local holding; never enters RUNNING.
    gate.heartbeat("session", 2, True, 0, 10.03)
    assert gate.mode == Mode.HOLDING


def test_never_seen_heartbeat_is_waiting_during_boot_grace():
    gate = ActionGate()
    gate.probe(100.0)
    assert not gate.check(101.0)
    assert gate.mode == Mode.BOOT
    assert gate.reason == "waiting for first Orin heartbeat"
    assert gate.last_rejection == "waiting for first Orin heartbeat"


@pytest.mark.parametrize("mode", [Mode.BOOT, Mode.IDLE])
def test_never_seen_heartbeat_waits_indefinitely_in_boot_and_idle(mode):
    # The grace clock starts with the Pi supervisor; the Orin chain
    # (chrony, ping, bring-up) can take far longer. Never-seen must
    # not expire into "lost" while motion is blocked in BOOT/IDLE:
    # that reclassification failed the first cold-boot enable while
    # the warm retry succeeded.
    gate = ActionGate()
    gate.mode = mode
    gate.probe(100.0)
    assert not gate.check(100.0 + 3600.0)
    assert gate.reason == "waiting for first Orin heartbeat"
    assert gate.mode == mode


@pytest.mark.parametrize("mode", [Mode.HOLDING, Mode.READY, Mode.RUNNING])
def test_never_seen_heartbeat_is_lost_after_grace_outside_boot_idle(mode):
    from catbot_supervisor.core import BOOT_GRACE_SECONDS

    gate = ActionGate()
    gate.mode = mode
    gate.probe(100.0)
    assert not gate.check(100.0 + BOOT_GRACE_SECONDS + 0.01)
    # HOLDING preserves its displayed reason; last_rejection carries it.
    assert gate.last_rejection == "Orin heartbeat lost"


def test_heartbeat_without_probe_echo_waits_in_boot_and_trips_in_holding():
    from catbot_supervisor.core import BOOT_GRACE_SECONDS

    gate = ActionGate()
    gate.probe(100.0)
    # Heartbeats arrive but never echo a probe: waiting, not lost,
    # and in BOOT the wait does not expire with the grace.
    assert not gate.heartbeat("session", 1, False, 999, 100.01)
    assert gate.reason == "waiting for first Orin probe echo"
    assert gate.mode == Mode.BOOT
    assert not gate.heartbeat(
        "session", 2, False, 999, 100.0 + BOOT_GRACE_SECONDS + 60.0
    )
    assert gate.reason == "waiting for first Orin probe echo"
    # Outside BOOT/IDLE the bounded grace still applies.
    gate.mode = Mode.HOLDING
    assert not gate.heartbeat(
        "session", 3, False, 999, 100.0 + BOOT_GRACE_SECONDS + 60.01
    )
    assert gate.last_rejection == "Orin probe echo lost"


def test_first_heartbeat_ends_the_wait_and_the_lease_applies():
    gate = ActionGate()
    gate.probe(100.0)
    assert not gate.check(101.0)
    probe = gate.probe(102.0)
    assert gate.heartbeat("session", 1, False, probe, 102.01)
    assert gate.reason == "healthy"
    # After first receipt the plain lease applies (default age 1.0 s).
    assert not gate.check(103.02)
    assert gate.reason == "Orin heartbeat lost"


def test_action_stamp_is_only_a_coarse_clock_sanity_check():
    # healthy() pins action_age=0.25: stamp ages inside the sanity
    # bound pass even past action_age, because freshness is the
    # receipt age + sequence, not the cross-machine wall stamp.
    gate = healthy(Mode.RUNNING)
    assert action(gate, stamp=99.71, wall_now=100.01)  # 0.30 s old stamp
    gate = healthy(Mode.RUNNING)
    assert action(gate, stamp=100.31, wall_now=100.01)  # 0.30 s future stamp


@pytest.mark.parametrize("stamp", [99.49, 100.53])
def test_action_stamp_outside_sanity_bound_is_rejected(stamp):
    gate = healthy(Mode.RUNNING)
    assert not action(gate, stamp=stamp, wall_now=100.01)
    assert "unsynchronized ROS clocks" in gate.reason
    assert gate.mode == Mode.DEGRADED


def test_freshness_reason_classification():
    from catbot_supervisor.core import is_freshness_reason

    for reason in (
        "Orin heartbeat lost",
        "Orin probe echo lost",
        "Orin RTT or jitter exceeds limit",
        "Orin action stream stale",
        "Link or Foundation lost during script: Orin heartbeat lost",
        "Orin reported degraded: policy action stream unavailable",
        "Orin reported degraded: Pi unavailable: no supervisor probes received",
        "Orin reported degraded: clock exchange stale",
        "Orin reported degraded: Pi hardware readiness stale",
    ):
        assert is_freshness_reason(reason), reason
    for reason in (
        "Orin reported degraded",
        "Orin reported degraded: Orin temperature exceeds limit",
        "Orin reported degraded: policy not ready",
        "malformed policy action",
        "action out of sequence",
        "stale action or unsynchronized ROS clocks",
        "Foundation state stream stale",
        "operator emergency",
    ):
        assert not is_freshness_reason(reason), reason


def test_freshness_latch_ignores_transient_gaps_and_latches_persistent_ones():
    from catbot_supervisor.core import FreshnessLatch

    latch = FreshnessLatch(window=1.0)
    assert not latch.due("Orin heartbeat lost", 100.0)
    assert not latch.due("Orin heartbeat lost", 100.99)
    latch.clear()
    # A gap that recovered inside the window starts a fresh window,
    # and persistence accumulates across freshness reasons.
    assert not latch.due("Orin heartbeat lost", 200.0)
    assert not latch.due("Orin action stream stale", 200.5)
    assert latch.due("Orin heartbeat lost", 201.0)


def test_freshness_latch_never_delays_hard_faults():
    from catbot_supervisor.core import FreshnessLatch

    latch = FreshnessLatch(window=1.0)
    assert not latch.due("Orin heartbeat lost", 100.0)
    assert latch.due("malformed policy action", 100.1)
    # The hard fault also reset the persistence clock.
    assert not latch.due("Orin heartbeat lost", 100.2)


def test_freshness_latch_clears_on_link_recovery_not_action_recovery():
    from catbot_supervisor.core import FreshnessLatch

    latch = FreshnessLatch(window=1.0)
    assert not latch.due("Orin heartbeat lost", 100.0)
    latch.clear_link()
    assert latch.tripped_at is None
    # The next brief gap gets a fresh window, not an instant latch.
    assert not latch.due("Orin heartbeat lost", 200.0)
    # An action-stream trip is not cleared by link recovery.
    assert not latch.due("Orin action stream stale", 200.5)
    latch.clear_link()
    assert latch.tripped_at == 200.0
    assert latch.due("Orin action stream stale", 201.0)


def test_gate_link_recovery_disarms_latch_without_fresh_action():
    gate = healthy(Mode.RUNNING)
    # Heartbeat gap arms the latch; forwarding stops but no emergency yet.
    assert not gate.check(10.6)
    assert gate.reason == "Orin heartbeat lost"
    assert gate.mode == Mode.RUNNING
    assert gate.freshness_latch.tripped_at == 10.6
    # Heartbeat + probe echo recover; no fresh action has arrived.
    probe = gate.probe(10.6)
    assert gate.heartbeat("session", 2, False, probe, 10.61)
    assert gate.freshness_latch.tripped_at is None
    # A later brief gap starts a fresh debounce window.
    assert not gate.check(11.2)
    assert gate.mode == Mode.RUNNING


def test_freshness_latch_window_must_be_positive():
    from catbot_supervisor.core import FreshnessLatch

    with pytest.raises(ValueError):
        FreshnessLatch(window=0)


def test_delayed_queue_never_refreshes_action_watchdog():
    from catbot_supervisor.core import ActionGate, Mode

    gate = ActionGate()
    gate.mode = Mode.RUNNING
    gate.session = "session"
    gate.heartbeat_at = gate.probe_at = 10.0
    gate.orin_degraded = False
    gate.rtt = 0.001
    gate.action_at = 9.99
    # DDS delivers a previously queued action while monotonic link health is fresh.
    assert not gate.action(
        "session",
        1,
        100.0 - gate.limits.action_age - 0.01,
        100.0,
        10.0,
        ["motor"],
        [0.0],
    )
    assert gate.action_at == 9.99
    assert gate.mode == Mode.DEGRADED
    # Later queued messages cannot reopen a fail-latched gate.
    assert not gate.action("session", 2, 100.0, 100.0, 10.01, ["motor"], [1.0])
    assert gate.action_at == 9.99


@pytest.mark.parametrize(
    "changes,expected",
    [
        ({"heartbeat_at": None}, "Orin heartbeat lost"),
        ({"orin_degraded": True}, "Orin reported degraded"),
        ({"probe_at": None}, "Orin probe echo lost"),
        ({"rtt": None}, "Orin RTT or jitter exceeds limit"),
        ({"action_at": None}, "Orin action stream stale"),
    ],
)
def test_holding_run_reports_the_actual_link_failure(changes, expected):
    gate = healthy(Mode.HOLDING)
    gate.action_at = 10.01
    for name, value in changes.items():
        setattr(gate, name, value)
    with pytest.raises(ValueError, match=expected):
        gate.start(10.02)
    assert gate.mode == Mode.HOLDING


def test_degraded_heartbeat_reports_orin_reason():
    gate = healthy(Mode.READY)
    assert not gate.heartbeat(
        "session", 2, True, 0, 10.02, reason="Pi clock skew bound exceeds tolerance"
    )
    assert (
        gate.reason == "Orin reported degraded: Pi clock skew bound exceeds tolerance"
    )


def running_blend(blend_steps=4, origin=10.0):
    gate = healthy(blend_steps=blend_steps)
    assert not action(gate)
    gate.start(10.03)
    gate.begin_blend({"flk": origin})
    return gate


def forward(gate, sequence, positions):
    """Drive one accepted action and return what the node would publish."""
    assert action(
        gate,
        sequence=sequence,
        stamp=100.0 + 0.01 * sequence,
        wall_now=100.01 + 0.01 * sequence,
        now=10.02 + 0.01 * sequence,
        positions=positions,
    )
    return gate.blend_positions(["flk"], list(positions))


def test_enable_blend_ramps_from_measured_pose_with_cosine_weights():
    gate = running_blend()
    # k=0: weight 0, the first forwarded action is the measured pose itself.
    assert forward(gate, 2, [30.0]) == [10.0]
    # k=1..3: weights 0.5 - 0.5*cos(pi*k/4).
    assert forward(gate, 3, [30.0]) == pytest.approx([12.928932188134524])
    assert forward(gate, 4, [30.0]) == pytest.approx([20.0])
    assert forward(gate, 5, [30.0]) == pytest.approx([27.071067811865476])
    # The ramp is complete: later actions pass through unchanged.
    assert gate.blend_origin is None
    assert forward(gate, 6, [30.0]) == [30.0]
    assert forward(gate, 7, [-2.5]) == [-2.5]


def test_enable_blend_restarts_fresh_after_mid_blend_close():
    gate = running_blend()
    assert forward(gate, 2, [30.0]) == [10.0]
    assert forward(gate, 3, [30.0]) == pytest.approx([12.928932188134524])
    gate.emergency("operator emergency")
    assert gate.blend_origin is None
    gate.recover()
    assert gate.mode == Mode.IDLE
    assert gate.blend_steps == 4
    probe = gate.probe(11.0)
    assert gate.heartbeat("new", 1, False, probe, 11.01)
    gate.mode = Mode.READY
    assert not action(
        gate, session="new", sequence=1, stamp=200.0, wall_now=200.01, now=11.02
    )
    gate.start(11.03)
    gate.begin_blend({"flk": -5.0})
    # A fresh blend from the new origin, not a resumption of the old one.
    assert action(
        gate, session="new", sequence=2, stamp=200.02, wall_now=200.03, now=11.04
    )
    assert gate.blend_positions(["flk"], [30.0]) == [-5.0]


def test_rejected_action_during_blend_stays_rejected_and_clears_blend():
    gate = running_blend()
    assert forward(gate, 2, [30.0]) == [10.0]
    # A duplicate sequence is rejected exactly as without a blend, the gate
    # degrades, and the abandoned blend cannot affect later output.
    assert not action(gate, sequence=2, stamp=100.03, wall_now=100.04, now=10.05)
    assert gate.mode == Mode.DEGRADED
    assert gate.blend_origin is None
    assert gate.blend_positions(["flk"], [30.0]) == [30.0]


def test_blend_without_origin_or_steps_passes_actions_through():
    gate = healthy(Mode.RUNNING)
    assert gate.blend_positions(["flk"], [3.25]) == [3.25]
    gate = running_blend(blend_steps=0)
    assert gate.blend_positions(["flk"], [3.25]) == [3.25]


@pytest.mark.parametrize("origin", [{}, {"flk": math.nan}, {"flk": math.inf}])
def test_blend_origin_must_be_finite_measured_positions(origin):
    gate = healthy()
    with pytest.raises(ValueError, match="Blend origin"):
        gate.begin_blend(origin)


@pytest.mark.parametrize("blend_steps", [-1, 1.5, True, "25"])
def test_invalid_blend_steps_fail_closed(blend_steps):
    with pytest.raises(ValueError, match="Blend steps"):
        ActionGate(blend_steps=blend_steps)


def test_action_loss_persistence_survives_healthy_heartbeat_checks():
    gate = healthy(Mode.RUNNING)
    assert action(gate)
    assert not gate.check(10.30)
    assert gate.mode == Mode.RUNNING
    for sequence, now in enumerate((10.50, 10.80, 11.00, 11.31), start=2):
        probe = gate.probe(now)
        assert gate.heartbeat("session", sequence, False, probe, now + 0.001)
        assert gate.reason == "Orin action stream stale"
        assert not gate.check(now + 0.002)
        assert gate.mode == (Mode.DEGRADED if now >= 11.30 else Mode.RUNNING)


def test_fresh_valid_action_restarts_the_loss_persistence_window():
    gate = healthy(Mode.RUNNING)
    assert action(gate)
    assert not gate.check(10.30)
    probe = gate.probe(10.40)
    assert gate.heartbeat("session", 2, False, probe, 10.401)
    assert action(gate, sequence=2, stamp=100.4, wall_now=100.41, now=10.41)
    assert not gate.check(10.70)
    for sequence, now in enumerate((10.90, 11.15, 11.35), start=3):
        probe = gate.probe(now)
        assert gate.heartbeat("session", sequence, False, probe, now + 0.001)
        assert not gate.check(now + 0.002)
    # More than a second since the first loss, less than one since recovery.
    assert gate.mode == Mode.RUNNING
    probe = gate.probe(11.71)
    assert gate.heartbeat("session", 6, False, probe, 11.711)
    assert not gate.check(11.712)
    assert gate.mode == Mode.DEGRADED


def test_replacement_session_requires_its_own_action_before_start():
    gate = healthy(Mode.HOLDING)
    assert not action(gate, sequence=7)
    probe = gate.probe(10.10)
    assert gate.heartbeat("replacement", 1, False, probe, 10.11)
    with pytest.raises(ValueError, match="Orin action stream stale"):
        gate.start(10.12)
    assert not action(gate, session="replacement", sequence=1, stamp=100.12, now=10.13)
    gate.start(10.14)
    assert action(gate, session="replacement", sequence=2, stamp=100.14, now=10.15)
