import math
from collections.abc import Collection, Mapping
from concurrent.futures import Future
from dataclasses import dataclass, field
from types import SimpleNamespace
from typing import TypeVar

import pytest
from catbot_supervisor_pi.homing import ErrorState, KinematicState, StateCycle
from catbot_supervisor_pi.link_health import LinkHealthSnapshot
from catbot_supervisor_pi.rpi_configuration import OperationalSettings
from catbot_supervisor_pi.scripts import (
    ScriptFactory,
    ScriptRunner,
    arm_steps,
    enable_policy_steps,
    maintenance,
    registry,
    zero_position,
)
from catbot_supervisor_pi.step import (
    DelayStep,
    JobStep,
    MotorStep,
    OperatorStep,
    PositionStep,
    StepFuture,
    StepInterface,
    WaitPolicyReadyStep,
    WaitPositionStep,
    WaitReadyStep,
    WaitStateStep,
)

_StepT = TypeVar("_StepT", bound=StepInterface)


def _as(step: StepInterface, step_type: type[_StepT]) -> _StepT:
    assert isinstance(step, step_type)
    return step


def _success_future() -> StepFuture:
    future: Future[SimpleNamespace] = Future()
    future.set_result(SimpleNamespace(success=True))
    return future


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


class FakeStepContext:
    """StepContext double recording hardware effects step strategies request."""

    def __init__(
        self,
        *,
        motor_results: list[StepFuture | None] | None = None,
        job_results: list[StepFuture | None] | None = None,
        body: dict[str, FakeErrorState] | None = None,
    ) -> None:
        self.actuator_names: tuple[str, ...] = ("a", "b")
        self.script_name = ""
        self.script_link_required = False
        self.positions_at = 0.0
        self.script_position_at = float("inf")
        self.body_timeout = 0.5
        self.gate_reason = ""
        self.dispatched: list[StepInterface] = []
        self.motor_results = list(motor_results or [])
        self.job_results = list(job_results or [])
        self.body = body or {}
        self.ready: dict[str, bool] = {"value": False}
        self.seen_now: list[tuple[object, ...]] = []

    def before_dispatch(self, step: StepInterface, now: float) -> None:
        self.seen_now.append(("before_dispatch", step.kind, now))

    def gate_check(self, require_action: bool, now: float) -> bool:
        self.seen_now.append(("gate_check", require_action, now))
        return True

    def health_reason(self, now: float) -> str:
        self.seen_now.append(("health_reason", now))
        return ""

    def link_health_snapshot(self, now: float) -> LinkHealthSnapshot:
        self.seen_now.append(("link_health_snapshot", now))
        return LinkHealthSnapshot(
            orin_fresh=True,
            orin_preflight_passed=True,
            orin_policy_ready=self.ready["value"],
            orin_policy_verified=True,
            orin_bundle_id="b" * 64,
            orin_policy_present=False,
            health_reason="",
            heartbeat_age_seconds=0.0,
            orin_action_sequence=0,
            orin_policy_active=False,
            orin_load_error="",
            last_accepted_orin_policy_ready=True,
            last_accepted_orin_policy_verified=True,
            health_available=True,
            health_age_seconds=0.0,
            health_sample_monotonic_seconds=now,
            health_sample=None,
        )

    def body_fresh(self, now: float) -> bool:
        self.seen_now.append(("body_fresh", now))
        return bool(self.body)

    def body_axes(self) -> Mapping[str, ErrorState]:
        return self.body

    def position_axes(self) -> Mapping[str, KinematicState]:
        return {}

    def position_tolerances(self) -> tuple[float, float]:
        return (1.0, 1.0)

    def motor_service_ready(self) -> bool:
        return True

    def job_service_ready(self) -> bool:
        return True

    def motor_command(
        self,
        names: Collection[str],
        operation: str,
        state: int,
        value: float,
        accel_value: float,
    ) -> StepFuture | None:
        self.dispatched.append(
            MotorStep(operation, tuple(names), state, value, accel_value)
        )
        if self.motor_results:
            return self.motor_results.pop(0)
        return _success_future()

    def supervisor_job(
        self, name: str, start: bool, operation: str
    ) -> StepFuture | None:
        self.dispatched.append(JobStep(name, operation))
        if self.job_results:
            return self.job_results.pop(0)
        return _success_future()

    def publish_position(
        self,
        names: Collection[str],
        positions: Collection[float],
        armed: bool,
        now: float,
    ) -> StepFuture | None:
        self.seen_now.append(("publish_position", now))
        self.dispatched.append(
            PositionStep(names=tuple(names), positions=tuple(positions), armed=armed)
        )
        return _success_future()

    def begin_state_cycle(self, names: Collection[str], state: int) -> None:
        pass

    def current_state_cycle(self) -> StateCycle | None:
        return None


def _axis(state: int = 1) -> FakeErrorState:
    return FakeErrorState(axis_state=state)


def test_arm_only_requests_closed_loop_and_waits_for_readiness():
    assert arm_steps(("flf", "frf")) == [
        MotorStep("state", ("flf",), 8),
        WaitReadyStep(names=("flf",)),
        MotorStep("state", ("frf",), 8),
        WaitReadyStep(names=("frf",)),
    ]


@pytest.mark.parametrize(
    "name",
    [
        "startup",
        "restart_policy",
        "home",
        "home_robot",
        "calibrate",
        "full_calibrate",
        "clear_errors",
        "sample_home",
        "sample_calibrate",
    ],
)
def test_builtin_arming_never_reconfigures_or_overwrites_motor_targets(name):
    names = tuple(
        f"{leg}{joint}" for leg in ("fl", "fr", "bl", "br") for joint in ("a", "f", "k")
    )
    steps = registry()[name].build(names)
    assert any(s.kind == "motor" and getattr(s, "state", None) == 8 for s in steps)
    reconfiguring = [
        s
        for s in steps
        if s.kind == "motor"
        and getattr(s, "operation", "")
        in ("trajectory", "trajectory_cap", "trajectory_default", "hold")
    ]
    if name in ("calibrate", "full_calibrate"):
        # Calibration deliberately pushes Foundation's trajectory config as
        # its first step (speed-capped, before any motion) and restores the
        # profile defaults as its last step; arming itself never does.
        assert reconfiguring == [steps[0], steps[-1]]
        assert _as(steps[0], MotorStep).operation == "trajectory_cap"
        assert _as(steps[-1], MotorStep).operation == "trajectory_default"
    else:
        # Includes startup/restart_policy: starting policy must not reset
        # operator speed/acceleration to profile defaults.
        assert not reconfiguring


def test_calibration_speed_cap_comes_from_operational_settings():

    names = tuple(
        f"{leg}{joint}" for leg in ("fl", "fr", "bl", "br") for joint in ("a", "f", "k")
    )
    settings = OperationalSettings(calibration_speed_cap_motor_turns_s=7.5)
    steps = registry(settings)["calibrate"].build(names)
    assert isinstance(steps[0], MotorStep)
    assert _as(steps[0], MotorStep).operation == "trajectory_cap"
    assert math.isclose(steps[0].value, 7.5)
    with pytest.raises(
        ValueError,
        match="calibration_speed_cap_motor_turns_s",
    ):
        registry(OperationalSettings(calibration_speed_cap_motor_turns_s=0))


def test_calibration_accel_cap_comes_from_operational_settings():

    names = tuple(
        f"{leg}{joint}" for leg in ("fl", "fr", "bl", "br") for joint in ("a", "f", "k")
    )
    settings = OperationalSettings(
        calibration_speed_cap_motor_turns_s=7.5,
        calibration_accel_cap_motor_turns_s2=12.5,
    )
    for script in ("calibrate", "full_calibrate"):
        steps = registry(settings)[script].build(names)
        assert isinstance(steps[0], MotorStep)
        assert _as(steps[0], MotorStep).operation == "trajectory_cap"
        assert math.isclose(steps[0].value, 7.5)
        assert math.isclose(steps[0].accel_value, 12.5)
    with pytest.raises(
        ValueError,
        match="calibration_accel_cap_motor_turns_s2",
    ):
        registry(OperationalSettings(calibration_accel_cap_motor_turns_s2=0))


def test_runner_waits_for_service_and_confirmation_then_advances():
    future = Future()
    context = FakeStepContext(
        motor_results=[None, future, _success_future()],
        body={"a": _axis(state=1)},
    )
    context.actuator_names = ("a",)
    idle, wait, hold = (
        MotorStep("idle"),
        WaitStateStep(state=1),
        MotorStep("hold"),
    )
    runner = ScriptRunner(context)
    runner.start([idle, wait, hold])
    runner.tick(0)
    runner.tick(0.1)
    runner.tick(0.15)
    assert context.dispatched == [idle, idle]
    future.set_result(SimpleNamespace(success=True))
    runner.tick(0.2)
    assert runner.active
    runner.tick(0.3)
    runner.tick(0.4)
    assert context.dispatched == [idle, idle, hold]
    assert not runner.active
    assert not runner.error


def test_runner_passes_tick_now_to_before_dispatch_and_satisfied():
    context = FakeStepContext(body={"a": _axis(state=1)})
    context.actuator_names = ("a",)
    context.script_link_required = True
    runner = ScriptRunner(context)
    runner.start([MotorStep("state", ("a",), 8), WaitStateStep(state=1, timeout=1.0)])
    runner.tick(10.0)
    runner.tick(10.25)
    assert context.seen_now == [
        ("before_dispatch", "motor", 10.0),
        ("gate_check", False, 10.0),
        ("health_reason", 10.0),
        ("body_fresh", 10.25),
    ]


@pytest.mark.parametrize("kind", ["service", "wait"])
def test_script_timeouts_fail_instead_of_claiming_success(kind):
    context = FakeStepContext(motor_results=[Future()])
    runner = ScriptRunner(context)
    timed = (
        MotorStep("idle", timeout=1) if kind == "service" else WaitStateStep(timeout=1)
    )
    runner.start([timed, MotorStep("hold")])
    runner.tick(0)
    runner.tick(1)
    runner.tick(2)
    assert not runner.active
    assert "timed out" in runner.error
    assert [
        step.operation for step in context.dispatched if isinstance(step, MotorStep)
    ] == (["idle"] if kind == "service" else [])


@pytest.mark.parametrize("failure", ["response", "exception"])
def test_failed_service_never_dispatches_followup_work(failure):
    future = Future()
    if failure == "response":
        future.set_result(SimpleNamespace(success=False, message="CAN failed"))
    else:
        future.set_exception(OSError("CAN failed"))
    context = FakeStepContext(motor_results=[future])
    runner = ScriptRunner(context)
    arm = MotorStep("state", state=8)
    runner.start([arm, MotorStep("hold")])
    runner.tick(0)
    runner.tick(0.1)
    assert not runner.active
    assert runner.error == "CAN failed"
    assert context.dispatched == [arm]


def test_emergency_dispatches_idle_without_waiting_for_pending_service():
    pending = Future()
    context = FakeStepContext(
        motor_results=[pending, _success_future()], body={"a": _axis(state=1)}
    )
    context.actuator_names = ("a",)
    runner = ScriptRunner(context)
    arm = MotorStep("state", state=8)
    runner.start([arm, MotorStep("hold")])
    runner.tick(1)
    assert not pending.done()
    runner.start(registry()["emergency"].build(("a",)))
    runner.tick(1.1)
    assert context.dispatched == [arm, MotorStep("emergency")]
    # A late reply from the replaced script must not resume its remaining work.
    pending.set_result(SimpleNamespace(success=True))
    runner.tick(1.2)
    runner.tick(1.3)
    assert len(context.dispatched) == 2
    assert not runner.active
    assert not runner.error


def test_script_registry_and_axis_order_are_extensible(monkeypatch):
    class CustomScriptFactory(ScriptFactory):
        def build(self, names):
            return [JobStep("record", "start")]

    monkeypatch.setattr(
        "catbot_supervisor_pi.scripts.entry_points",
        lambda **kwargs: [SimpleNamespace(name="custom", load=CustomScriptFactory)],
    )
    scripts = registry()
    assert isinstance(scripts["custom"], ScriptFactory)
    assert _as(scripts["custom"].build(())[0], JobStep).job_name == "record"
    steps = maintenance(("a", "b"), 4)
    assert _as(steps[0], MotorStep).operation == "idle"
    calibration = [
        step
        for step in steps
        if isinstance(step, MotorStep) and step.operation == "state" and step.state == 4
    ]
    assert [step.names for step in calibration] == [("a",), ("b",)]
    assert all(
        step.names
        for step in steps
        if isinstance(step, MotorStep) and step.operation == "state" and step.state == 8
    )
    assert _as(scripts["emergency"].build(())[0], MotorStep).operation == "emergency"


def test_plugins_cannot_replace_emergency(monkeypatch):
    monkeypatch.setattr(
        "catbot_supervisor_pi.scripts.entry_points",
        lambda **kwargs: [SimpleNamespace(name="emergency")],
    )
    with pytest.raises(ValueError, match="Script already registered: emergency"):
        registry()


def test_operator_confirmation_is_specific_and_consumed_once():
    context = FakeStepContext()
    runner = ScriptRunner(context)
    runner.start([OperatorStep("Check clearance"), MotorStep("hold")])
    with pytest.raises(ValueError, match="No matching operator prompt"):
        runner.respond("early", 0)
    runner.tick(0)
    assert runner.prompt is not None
    token = runner.prompt["id"]
    runner.tick(0.1)
    assert context.dispatched == []
    with pytest.raises(ValueError, match="No matching operator prompt"):
        runner.respond("stale", 0.2)
    runner.respond(token, 0.2)
    with pytest.raises(ValueError, match="No matching operator prompt"):
        runner.respond(token, 0.3)
    runner.tick(0.3)
    assert context.dispatched == [MotorStep("hold")]


def test_prompt_timeout_and_preemption_reject_old_confirmation():
    context = FakeStepContext()
    runner = ScriptRunner(context)
    prompt = OperatorStep("Check setup", timeout=1)
    runner.start([prompt])
    runner.tick(0)
    assert runner.prompt is not None
    token = runner.prompt["id"]
    with pytest.raises(ValueError, match="expired"):
        runner.respond(token, 1)
    runner.tick(1)
    assert not runner.active
    assert runner.prompt is None
    runner.start([prompt])
    runner.tick(2)
    assert runner.prompt is not None
    assert runner.prompt["id"] != token
    runner.start(registry()["emergency"].build(()))
    with pytest.raises(ValueError, match="No matching operator prompt"):
        runner.respond(token, 2.1)
    assert runner.prompt is None


@pytest.mark.parametrize(
    ("script", "state"), [("sample_home", 11), ("sample_calibrate", 4)]
)
def test_sample_requires_confirmation_before_each_axis_operation(script, state):
    steps = registry()[script].build(("a", "b"))
    operations = [
        i
        for i, s in enumerate(steps)
        if getattr(s, "operation", "") == "state" and getattr(s, "state", None) == state
    ]
    assert [_as(steps[i], MotorStep).names for i in operations] == [("a",), ("b",)]
    assert all(steps[i - 1].kind == "wait_operator" for i in operations)
    assert len([s for s in steps if s.kind == "wait_operator"]) == 2


def test_buffer_waits_full_duration_without_dispatch_and_can_be_preempted():
    context = FakeStepContext()
    runner = ScriptRunner(context)
    runner.start([DelayStep(timeout=15.0), MotorStep("hold")])
    runner.tick(10)
    runner.tick(24.99)
    assert context.dispatched == []
    runner.tick(25)
    assert not runner.error
    runner.tick(25.01)
    assert context.dispatched == [MotorStep("hold")]
    runner.start([DelayStep(timeout=15.0)])
    runner.tick(30)
    runner.start([MotorStep("idle")])
    runner.tick(30.01)
    assert context.dispatched[-1] == MotorStep("idle")


def test_enable_policy_steps_start_a_stopped_policy_without_touching_limits():
    # No trajectory step: operator speed/acceleration stays as set.
    assert enable_policy_steps(("a", "b"), policy_present=False) == [
        JobStep("policy", "start"),
        WaitPolicyReadyStep(),
    ]


def test_enable_policy_steps_never_restart_a_present_policy():
    # Present covers starting and running: the wait observes readiness
    # without starting the worker again or touching speed/acceleration.
    assert enable_policy_steps(("a",), policy_present=True) == [
        WaitPolicyReadyStep(),
    ]


def _enable_runner(
    policy_present: bool,
    ready: dict[str, bool],
    dispatched: list[StepInterface],
) -> ScriptRunner:

    context = FakeStepContext()
    context.ready = ready
    dispatched.extend(context.dispatched)
    # Share the recorded dispatch list with the caller.
    context.dispatched = dispatched
    settings = OperationalSettings(policy_startup_timeout_seconds=10.0)
    runner = ScriptRunner(context)
    runner.start([
        settings.apply_timeout(step)
        for step in enable_policy_steps(("a",), policy_present=policy_present)
    ])
    return runner


def test_enable_sequence_waits_for_readiness_then_completes():
    ready, dispatched = {"value": False}, []
    runner = _enable_runner(False, ready, dispatched)
    runner.tick(0.0)
    assert [
        (step.kind, step.job_name) for step in dispatched if isinstance(step, JobStep)
    ] == [
        ("job_start", "policy"),
    ]
    runner.tick(0.02)
    runner.tick(5.0)
    assert runner.active
    assert not runner.error
    ready["value"] = True
    runner.tick(5.02)
    assert not runner.active
    assert not runner.error


def test_enable_sequence_for_present_policy_dispatches_no_start():
    ready, dispatched = {"value": False}, []
    runner = _enable_runner(True, ready, dispatched)
    runner.tick(0.0)
    runner.tick(1.0)
    assert dispatched == []
    assert runner.active
    assert not runner.error
    ready["value"] = True
    runner.tick(1.02)
    assert not runner.active
    assert not runner.error


def test_enable_sequence_readiness_timeout_is_an_error_not_a_completion():
    ready, dispatched = {"value": False}, []
    runner = _enable_runner(False, ready, dispatched)
    runner.tick(0.0)
    runner.tick(0.02)
    runner.tick(0.04)
    runner.tick(10.05)
    assert not runner.active
    assert "wait_policy_ready" in runner.error


def test_enable_sequence_job_start_failure_stops_the_sequence():
    failed = Future()
    failed.set_result(SimpleNamespace(success=False, message="Preflight failed"))
    context = FakeStepContext(job_results=[failed])
    runner = ScriptRunner(context)
    runner.start(enable_policy_steps(("a",), policy_present=False))
    runner.tick(0.0)
    runner.tick(0.02)
    assert not runner.active
    assert runner.error == "Preflight failed"


def test_zero_scripts_target_selected_motor_and_wait_for_settled_feedback():
    names = tuple(
        f"{leg}{joint}" for leg in ("fl", "fr", "bl", "br") for joint in ("a", "f", "k")
    )

    settings = OperationalSettings(
        zero_ready_timeout_seconds=6.0, position_move_timeout_seconds=9.0
    )
    scripts = registry(settings)
    steps = scripts["zero_flk"].build(names)
    assert steps == [
        WaitReadyStep(
            names=names, timeout=6.0, timeout_policy="zero_ready_timeout_seconds"
        ),
        PositionStep(names=("flk",), positions=(0.0,), armed=True),
        WaitPositionStep(names=("flk",), positions=(0.0,), timeout=9.0),
    ]
    all_steps = scripts["zero_all"].build(names)
    assert all_steps == [
        PositionStep(names=names, positions=(0.0,) * len(names)),
        WaitReadyStep(
            names=names, timeout=6.0, timeout_policy="zero_ready_timeout_seconds"
        ),
        WaitPositionStep(names=names, positions=(0.0,) * len(names), timeout=9.0),
    ]
    assert _as(scripts["zero_bra"].build(names)[1], PositionStep).names == ("bra",)
    with pytest.raises(
        ValueError,
        match="distinct configured actuator names",
    ):
        scripts["zero_flk"].build(("fra",))
    with pytest.raises(
        ValueError,
        match="distinct configured actuator names",
    ):
        zero_position(("flk",), ("flk", "flk"))


@pytest.mark.parametrize(
    ("name", "job"), [("startup", "job_start"), ("restart_policy", "job_restart")]
)
def test_policy_process_starts_only_after_every_axis_is_armed(name, job):
    names = ("axis1", "axis2", "axis3")
    steps = registry()[name].build(names)
    start = next(i for i, step in enumerate(steps) if step.kind == job)
    armed = {
        axis
        for step in steps[:start]
        if isinstance(step, WaitReadyStep)
        for axis in step.names
    }
    assert armed == set(names)
    assert not any(step.kind == "motor" for step in steps[start + 1 :])


def test_clear_errors_clears_policy_latch_after_stopping_and_hardware_maintenance():
    steps = registry()["clear_errors"].build(("axis",))
    assert steps[0].kind == "job_stop"
    assert steps[-1].kind == "job_clear_errors"
    assert all(step.kind != "job_start" for step in steps)


def _cleanup_runner(
    dispatched: list[StepInterface],
    fail_operations: Collection[str] = (),
) -> ScriptRunner:
    context = FakeStepContext(body={"a": _axis(state=1)})
    context.actuator_names = ("a",)
    context.dispatched = dispatched
    original_motor_command = context.motor_command

    def motor_command(
        names: Collection[str],
        operation: str,
        state: int,
        value: float,
        accel_value: float,
    ) -> StepFuture | None:
        if operation in fail_operations:
            dispatched.append(
                MotorStep(operation, tuple(names), state, value, accel_value)
            )
            future: Future[SimpleNamespace] = Future()
            future.set_result(
                SimpleNamespace(success=False, message=f"{operation} failed")
            )
            return future
        return original_motor_command(names, operation, state, value, accel_value)

    context.motor_command = motor_command
    return ScriptRunner(context)


def test_cleanup_runs_after_failure_and_preserves_original_error():
    dispatched = []
    runner = _cleanup_runner(dispatched, fail_operations=("state",))
    runner.start([
        MotorStep("trajectory_cap", ("a",)),
        MotorStep("state", ("a",), 11),
        MotorStep("hold"),
        MotorStep("trajectory_default", ("a",), cleanup=True),
    ])
    for tick in range(5):
        runner.tick(tick * 0.02)
    assert [step.operation for step in dispatched if isinstance(step, MotorStep)] == [
        "trajectory_cap",
        "state",
        "trajectory_default",
    ]
    assert not runner.active
    assert runner.error == "state failed"


def test_cleanup_runs_after_timeout_and_on_success():
    dispatched = []
    runner = _cleanup_runner(dispatched)
    runner.start([
        WaitStateStep(state=11, timeout=1.0),
        MotorStep("trajectory_default", ("a",), cleanup=True),
    ])
    runner.tick(0)
    runner.tick(1.0)
    runner.tick(1.02)
    assert [step.operation for step in dispatched if isinstance(step, MotorStep)] == [
        "trajectory_default"
    ]
    assert "timed out" in runner.error

    dispatched.clear()
    runner = _cleanup_runner(dispatched)
    runner.start([
        MotorStep("state", ("a",), 11),
        MotorStep("trajectory_default", ("a",), cleanup=True),
    ])
    runner.tick(0)
    runner.tick(0.02)
    assert [step.operation for step in dispatched if isinstance(step, MotorStep)] == [
        "state",
        "trajectory_default",
    ]
    assert not runner.active
    assert not runner.error


@pytest.mark.parametrize("preempt", ["emergency", "shutdown"])
def test_cleanup_is_carried_after_preempting_script(preempt):
    dispatched = []
    runner = _cleanup_runner(dispatched)
    runner.start([
        MotorStep("trajectory_cap", ("a",)),
        WaitStateStep(state=11, timeout=60.0),
        MotorStep("trajectory_default", ("a",), cleanup=True),
    ])
    runner.tick(0)
    runner.tick(0.02)
    runner.start(registry()[preempt].build(("a",)))
    for tick in range(2, 12):
        runner.tick(tick * 0.02)
    operations = [step.operation for step in dispatched if isinstance(step, MotorStep)]
    assert operations[0] == "trajectory_cap"
    assert operations[-1] == "trajectory_default"
    assert not runner.active
    assert not runner.error


def test_cleanup_failure_surfaces_without_masking_original_error():
    dispatched = []
    runner = _cleanup_runner(
        dispatched, fail_operations=("state", "trajectory_default")
    )
    runner.start([
        MotorStep("state", ("a",), 11),
        MotorStep("trajectory_default", ("a",), cleanup=True),
    ])
    runner.tick(0)
    runner.tick(0.02)
    assert not runner.active
    assert runner.error == "state failed; cleanup failed: trajectory_default failed"
