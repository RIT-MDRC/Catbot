import math
from dataclasses import dataclass, field
from typing import TypeVar

import pytest
from catbot_supervisor.script_errors import ERROR_FIELDS
from catbot_supervisor_pi.homing import (
    StateCycle,
    at_position,
    fault_reason,
    readiness_reason,
)
from catbot_supervisor_pi.rpi_configuration import OperationalSettings
from catbot_supervisor_pi.scripts import calibrate_robot, home_robot, registry
from catbot_supervisor_pi.step import (
    MotorStep,
    PositionStep,
    StepInterface,
    WaitBodyStepInterface,
    WaitPositionStep,
)

_StepT = TypeVar("_StepT", bound=StepInterface)


def _as(step: StepInterface, step_type: type[_StepT]) -> _StepT:
    assert isinstance(step, step_type)
    return step


def _names(step: StepInterface) -> tuple[str, ...]:
    assert isinstance(step, (MotorStep, WaitBodyStepInterface))
    return step.names


@dataclass
class FakeErrorState:
    heartbeat_available: bool = True
    axis_state: int = 1
    ready: bool = True
    axis_error_flags: int = 0
    axis_error_messages: list[str] = field(default_factory=list)
    motor_error_flags: int = 0
    motor_error_messages: list[str] = field(default_factory=list)
    encoder_error_flags: int = 0
    encoder_error_messages: list[str] = field(default_factory=list)
    sensorless_error_flags: int = 0
    sensorless_error_messages: list[str] = field(default_factory=list)
    controller_error_flags: int = 0
    controller_error_messages: list[str] = field(default_factory=list)


@dataclass
class FakeKinematicState:
    valid: bool
    position_degrees: float
    velocity_degrees_per_second: float


NAMES = tuple(
    f"{leg}{joint}" for leg in ("fl", "fr", "bl", "br") for joint in ("a", "f", "k")
)


def healthy() -> dict[str, FakeErrorState]:
    return {n: FakeErrorState() for n in NAMES}


@pytest.mark.parametrize("field", ERROR_FIELDS)
@pytest.mark.parametrize("name", NAMES)
def test_any_fault_on_any_axis_blocks_homing(field, name):
    body = healthy()
    assert not fault_reason(body, NAMES)
    setattr(body[name], field, 8)
    assert name in fault_reason(body, NAMES)
    assert field in fault_reason(body, NAMES)


def test_missing_axis_or_heartbeat_blocks_homing():
    body = healthy()
    body["flk"].heartbeat_available = False
    assert "flk" in fault_reason(body, NAMES)
    del body["flk"]
    assert fault_reason(body, NAMES)


def test_readiness_error_reports_each_unready_axis_and_zero_fault_masks():
    body = healthy()
    for state in body.values():
        state.ready = True
    assert not readiness_reason(body)
    for name in ("brk", "flf"):
        body[name].ready = False
    body["flf"].axis_state = 8
    reason = readiness_reason(body)
    assert reason.startswith("Foundation actuator not ready: ")
    assert "brk (IDLE/disarmed (state 1), no controller faults" in reason
    assert "flf (closed loop (state 8), no controller faults" in reason
    assert "fla (" not in reason
    assert "motion requires closed-loop control (state 8)" in reason
    assert "waiting for fresh valid encoder/position feedback" in reason


def test_fault_error_includes_all_reported_decoded_masks_not_just_first_fault():
    body = healthy()
    state = body["brk"]
    state.axis_error_flags = 576
    state.axis_error_messages = ["MOTOR_FAILED", "CONTROLLER_FAILED"]
    state.motor_error_flags = 2
    state.motor_error_messages = ["PHASE_INDUCTANCE_OUT_OF_RANGE"]
    state.controller_error_flags = 32
    state.controller_error_messages = ["INVALID_ESTIMATE"]
    reason = fault_reason(body, NAMES)
    assert "brk" in reason
    assert "axis_error_flags=576 [MOTOR_FAILED, CONTROLLER_FAILED]" in reason
    assert "motor_error_flags=2 [PHASE_INDUCTANCE_OUT_OF_RANGE]" in reason
    assert "controller_error_flags=32 [INVALID_ESTIMATE]" in reason


def test_undecoded_and_unknown_fault_bits_are_preserved_in_readiness_error():
    state = healthy()["brk"]
    state.ready = False
    state.motor_error_flags = 1 << 50
    state.axis_error_flags = 1 << 60
    state.axis_error_messages = ["UNKNOWN_BITS_0x1000000000000000"]
    reason = readiness_reason({"brk": state})
    assert f"motor_error_flags={1 << 50} [UNDECODED]" in reason
    assert f"axis_error_flags={1 << 60} [UNKNOWN_BITS_0x1000000000000000]" in reason


@pytest.mark.parametrize(
    ("state", "active"), [(3, 4), (3, 6), (3, 7), (3, 12), (3, 13), (11, 11)]
)
def test_parallel_cycle_tracks_each_axis_even_when_active_windows_do_not_overlap(
    state, active
):
    body = healthy()
    names = ("flk", "frk")
    cycle = StateCycle(names, state)
    assert not cycle.complete(body)  # Initial IDLE is not completion.
    body["flk"].axis_state = active
    cycle.observe(body)
    body["flk"].axis_state = 1
    assert not cycle.complete(body)  # frk has never begun.
    body["frk"].axis_state = active
    assert not cycle.complete(body)
    body["frk"].axis_state = 1
    assert cycle.complete(body)


@pytest.mark.parametrize("field", ERROR_FIELDS)
def test_parallel_cycle_does_not_accept_faulted_idle_axis(field):
    body = healthy()
    cycle = StateCycle(("flk", "frk"), 11)
    for name in cycle.names:
        body[name].axis_state = 11
    cycle.observe(body)
    for name in cycle.names:
        body[name].axis_state = 1
    setattr(body["frk"], field, 8)
    with pytest.raises(RuntimeError, match="frk"):
        cycle.complete(body)


@pytest.mark.parametrize("missing", ["axis", "heartbeat"])
def test_parallel_cycle_requires_every_axis_heartbeat(missing):
    body = healthy()
    if missing == "axis":
        del body["frk"]
    else:
        body["frk"].heartbeat_available = False
    with pytest.raises(RuntimeError):
        StateCycle(("flk", "frk"), 3).complete(body)


def test_calibration_batches_and_orders_homing_with_group_barriers():
    settings = OperationalSettings(
        front_flexion_clearance_degrees=12.0,
        position_move_timeout_seconds=9.0,
    )
    steps = registry(settings)["calibrate"].build(NAMES)
    assert registry(settings)["full_calibrate"].build(NAMES) == steps
    assert steps[0].kind == "motor"
    assert _as(steps[0], MotorStep).operation == "trajectory_cap"
    assert _as(steps[0], MotorStep).names == NAMES
    assert _as(steps[0], MotorStep).value > 0
    assert [s for s in steps if getattr(s, "operation", "") == "trajectory_cap"] == [
        steps[0]
    ]
    assert steps[-1] == MotorStep("trajectory_default", NAMES, cleanup=True)
    assert [
        s for s in steps if getattr(s, "operation", "") == "trajectory_default"
    ] == [steps[-1]]
    assert [
        (s.names, s.state) for s in steps if isinstance(s, MotorStep) and s.state == 3
    ] == [(NAMES, 3)]
    groups = [
        ("flk", "frk", "blk", "brk", "flf", "frf", "blf", "brf"),
        ("bla", "bra"),
        ("fla", "fra"),
    ]
    assert [
        s.names for s in steps if isinstance(s, MotorStep) and s.state == 11
    ] == groups
    calibration_barrier = next(
        i
        for i, s in enumerate(steps)
        if s.kind == "wait_cycle" and getattr(s, "state", None) == 3
    )
    first_home = next(i for i, s in enumerate(steps) if getattr(s, "state", None) == 11)
    early_arms = steps[calibration_barrier + 1 : first_home]
    assert [
        (
            s.kind,
            _names(s),
            getattr(s, "state", 0),
        )
        for s in early_arms
    ] == [
        item
        for name in ("fla", "fra", "bla", "bra")
        for item in (("motor", (name,), 8), ("wait_ready", (name,), 0))
    ]
    for group in groups:
        start = next(
            i
            for i, s in enumerate(steps)
            if s.kind == "motor"
            and getattr(s, "state", None) == 11
            and getattr(s, "names", ()) == group
        )
        assert steps[start + 1].kind == "wait_cycle"
        assert _as(steps[start + 1], WaitBodyStepInterface).names == group
        for name in group:
            arm = next(
                i
                for i, s in enumerate(steps)
                if i > start
                and s.kind == "motor"
                and getattr(s, "state", None) == 8
                and getattr(s, "names", ()) == (name,)
            )
            assert arm > start + 1
    move = next(i for i, s in enumerate(steps) if s.kind == "position")
    assert _as(steps[move], PositionStep).names == ("flf", "frf")
    assert _as(steps[move], PositionStep).positions == (12.0, 12.0)
    assert [s.kind for s in steps[move : move + 3]] == [
        "position",
        "wait_position",
        "motor",
    ]
    assert _as(steps[move + 2], MotorStep).names == ("fla", "fra")
    assert steps[-3:-1] == [
        PositionStep(names=NAMES, positions=(0.0,) * len(NAMES)),
        WaitPositionStep(names=NAMES, positions=(0.0,) * len(NAMES), timeout=9.0),
    ]
    assert (
        next(
            i
            for i, s in enumerate(steps)
            if i > first_home
            and s.kind == "wait_ready"
            and getattr(s, "names", ()) == ("fra",)
        )
        < len(steps) - 3
    )
    assert not any(s.kind.startswith("job_") for s in steps)
    for names in (NAMES[:-1], (*NAMES, "extra"), (*NAMES, NAMES[0])):
        with pytest.raises(
            ValueError,
            match="complete standard 12-actuator roster",
        ):
            calibrate_robot(names)


def test_homing_stages_arm_each_axis_and_gate_abduction_on_operator():
    settings = OperationalSettings(
        front_flexion_clearance_degrees=12.0,
        homing_delay_seconds=2.0,
        position_move_timeout_seconds=9.0,
    )
    steps = [
        settings.apply_timeout(step)
        for step in home_robot(
            NAMES,
            front_flexion_degrees=settings.front_flexion_clearance_degrees,
        )
    ]
    first = ("flk", "frk", "blk", "brk", "flf", "frf", "blf", "brf")
    assert [s.names for s in steps if isinstance(s, MotorStep) and s.state == 11] == [
        first,
        ("fla",),
        ("fra",),
        ("bla",),
        ("bra",),
    ]
    barrier = next(i for i, s in enumerate(steps) if s.kind == "wait_cycle")
    assert _as(steps[barrier], WaitBodyStepInterface).names == first
    for name in first:
        arm = next(
            i
            for i, s in enumerate(steps)
            if getattr(s, "state", None) == 8 and getattr(s, "names", ()) == (name,)
        )
        assert arm > barrier
    assert not any(getattr(s, "operation", "") == "clear_errors" for s in steps)
    for name in ("fla", "fra", "bla", "bra"):
        start = next(
            i
            for i, s in enumerate(steps)
            if getattr(s, "state", None) == 11 and getattr(s, "names", ()) == (name,)
        )
        assert [
            (s.kind, getattr(s, "operation", ""), getattr(s, "state", 0))
            for s in steps[start : start + 5]
        ] == [
            ("motor", "state", 11),
            ("wait_state", "", 11),
            ("wait_state", "", 1),
            ("motor", "state", 8),
            ("wait_ready", "", 0),
        ]
    move = next(i for i, s in enumerate(steps) if s.kind == "position")
    assert _as(steps[move], PositionStep).names == ("flf", "frf")
    assert _as(steps[move], PositionStep).positions == (12.0, 12.0)
    assert [s.kind for s in steps[move : move + 6]] == [
        "position",
        "wait_position",
        "delay",
        "wait_operator",
        "delay",
        "motor",
    ]
    assert _as(steps[move + 5], MotorStep).names == ("fla",)
    assert [s.timeout for s in steps if s.kind == "delay"] == [2.0] * 4
    assert all(math.isclose(s.timeout, 9.0) for s in steps if s.kind == "wait_position")
    for name in ("brf", "bra"):
        ready = next(
            i
            for i, s in enumerate(steps)
            if s.kind == "wait_ready" and getattr(s, "names", ()) == (name,)
        )
        assert steps[ready + 1].kind == "delay"
    with pytest.raises(
        ValueError,
        match="complete standard 12-actuator roster",
    ):
        home_robot(NAMES[:-1], front_flexion_degrees=12.0)


@pytest.mark.parametrize(
    ("position", "velocity", "valid", "expected"),
    [
        (30.0, 0.0, True, True),
        (27.0, 0.0, True, False),
        (30.0, 2.0, True, False),
        (30.0, 0.0, False, False),
        (float("nan"), 0.0, True, False),
        (30.0, float("inf"), True, False),
    ],
)
def test_position_wait_requires_valid_settled_measured_feedback(
    position, velocity, valid, expected
):
    body = {
        "flf": FakeKinematicState(
            position_degrees=position, velocity_degrees_per_second=velocity, valid=valid
        )
    }
    assert at_position(body, ("flf",), (30.0,)) == expected
    assert not at_position(body, ("flf", "frf"), (30.0, 30.0))
