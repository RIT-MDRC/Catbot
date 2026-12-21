"""StepInterface strategies and ScriptFactory contract, via fake StepContext."""

import math
from collections.abc import Collection, Mapping
from concurrent.futures import Future
from dataclasses import dataclass, field
from types import SimpleNamespace

import pytest
from catbot_description.protocol import MotorState
from catbot_supervisor_pi.homing import ErrorState, KinematicState, StateCycle
from catbot_supervisor_pi.link_health import LinkHealthSnapshot
from catbot_supervisor_pi.rpi_configuration import OperationalSettings
from catbot_supervisor_pi.scripts import ScriptFactory, registry
from catbot_supervisor_pi.step import (
    DelayStep,
    JobStep,
    MotorStep,
    OperatorStep,
    PositionStep,
    StepFuture,
    StepInterface,
    WaitClearStep,
    WaitCycleStep,
    WaitHealthStep,
    WaitLinkStep,
    WaitPolicyReadyStep,
    WaitPolicyStoppedStep,
    WaitPositionStep,
    WaitPreflightStep,
    WaitReadyStep,
    WaitStateStep,
)


def _success() -> StepFuture:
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


@dataclass
class FakeKinematicState:
    valid: bool = True
    position_degrees: float = 0.0
    velocity_degrees_per_second: float = 0.0


def _axis(state: int = 1, ready: bool = True, errors: int = 0) -> FakeErrorState:
    return FakeErrorState(axis_state=state, ready=ready, axis_error_flags=errors)


class FakeStepContext:
    def __init__(self) -> None:
        self.actuator_names: tuple[str, ...] = ("a", "b")
        self.script_name = ""
        self.script_link_required = False
        self.positions_at = 10.0
        self.script_position_at = 9.0
        self.body_timeout = 0.5
        self.gate_reason = "gate closed"
        self.gate_result = True
        self.health = ""
        self.body = {"a": _axis(), "b": _axis()}
        self.positions = {name: FakeKinematicState() for name in self.actuator_names}
        self.orin_fresh = True
        self.motor_ready = True
        self.job_ready = True
        self.calls: list[tuple[object, ...]] = []
        self.cycle: StateCycle | None = None

    def before_dispatch(self, step: StepInterface, now: float) -> None:
        self.calls.append(("before_dispatch", step.kind, now))

    def gate_check(self, require_action: bool, now: float) -> bool:
        self.calls.append(("gate_check", require_action, now))
        return self.gate_result

    def health_reason(self, now: float) -> str:
        self.calls.append(("health_reason", now))
        return self.health

    def link_health_snapshot(self, now: float) -> LinkHealthSnapshot:
        self.calls.append(("link_health_snapshot", now))
        return LinkHealthSnapshot(
            orin_fresh=self.orin_fresh,
            orin_preflight_passed=True,
            orin_policy_ready=True,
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
        self.calls.append(("body_fresh", now))
        return True

    def body_axes(self) -> Mapping[str, ErrorState]:
        return self.body

    def position_axes(self) -> Mapping[str, KinematicState]:
        return self.positions

    def position_tolerances(self) -> tuple[float, float]:
        return (1.0, 1.0)

    def motor_service_ready(self) -> bool:
        return self.motor_ready

    def job_service_ready(self) -> bool:
        return self.job_ready

    def motor_command(
        self,
        names: Collection[str],
        operation: str,
        state: int,
        value: float,
        accel_value: float,
    ) -> StepFuture | None:
        self.calls.append((
            "motor_command",
            names,
            operation,
            state,
            value,
            accel_value,
        ))
        return _success()

    def supervisor_job(
        self, name: str, start: bool, operation: str
    ) -> StepFuture | None:
        self.calls.append(("supervisor_job", name, start, operation))
        return _success()

    def publish_position(
        self,
        names: Collection[str],
        positions: Collection[float],
        armed: bool,
        now: float,
    ) -> StepFuture | None:
        self.calls.append(("publish_position", names, positions, armed, now))
        return _success()

    def begin_state_cycle(self, names: Collection[str], state: int) -> None:
        self.calls.append(("begin_state_cycle", names, state))

    def current_state_cycle(self) -> StateCycle | None:
        return self.cycle


def test_motor_step_dispatch_checks_gate_health_and_service():
    context = FakeStepContext()
    step = MotorStep("state", ("a",), MotorState.HOMING)
    future = step.dispatch(context, 10.1)
    assert future is not None
    assert future.done()
    assert ("begin_state_cycle", ("a",), MotorState.HOMING) in context.calls
    assert context.calls[-1][0] == "motor_command"

    context.script_link_required = True
    context.gate_result = False
    with pytest.raises(RuntimeError, match="gate closed"):
        MotorStep("state", ("a",), 8).dispatch(context, 10.1)
    # Exempt operations skip gate and health checks.
    context.health = "Pi hot"
    idle_future = MotorStep("idle").dispatch(context, 10.1)
    assert idle_future is not None
    assert idle_future.done()
    context.gate_result = True
    with pytest.raises(RuntimeError, match="Pi health prevents"):
        MotorStep("state", ("a",), 8).dispatch(context, 10.1)
    context.health = ""
    context.motor_ready = False
    assert MotorStep("state", ("a",), 8).dispatch(context, 10.1) is None


def test_motor_step_refuses_arm_while_homing_in_home_scripts():
    context = FakeStepContext()
    context.script_name = "home_robot"
    context.body["a"].axis_state = MotorState.HOMING
    with pytest.raises(RuntimeError, match="Cannot arm"):
        MotorStep("state", ("b",), MotorState.CLOSED_LOOP_CONTROL).dispatch(
            context, 10.1
        )


def test_position_step_dispatch_checks_axes_and_armed_state():
    context = FakeStepContext()
    context.body = {
        name: _axis(state=MotorState.CLOSED_LOOP_CONTROL) for name in ("a", "b")
    }
    step = PositionStep(names=("a",), positions=(0.0,), armed=True)
    assert step.kind == "position_armed"
    future = step.dispatch(context, 10.1)
    assert future is not None
    assert future.done()
    assert context.calls[-1] == ("publish_position", ("a",), (0.0,), True, 10.1)
    context.body["a"].ready = False
    with pytest.raises(RuntimeError, match="closed loop"):
        step.dispatch(context, 10.1)
    context.body["a"].ready = True
    context.body["a"].axis_state = MotorState.HOMING
    with pytest.raises(RuntimeError, match="fresh idle or closed-loop"):
        PositionStep(names=("a",), positions=(0.0,)).dispatch(context, 10.1)


def test_job_step_dispatch_and_timeout_policies():
    context = FakeStepContext()
    future = JobStep("policy", "start").dispatch(context, 10.1)
    assert future is not None
    assert future.done()
    assert context.calls[-1] == ("supervisor_job", "policy", True, "start")
    assert JobStep("policy", "start").timeout_policy == "job_restart_timeout_seconds"
    assert JobStep("policy", "stop").timeout_policy == "policy_stop_timeout_seconds"
    assert (
        JobStep("policy", "clear_errors").timeout_policy
        == "script_step_timeout_seconds"
    )
    context.job_ready = False
    assert JobStep("policy", "stop").dispatch(context, 10.1) is None


def test_wait_body_steps_satisfied_from_body_axes():
    context = FakeStepContext()
    assert WaitStateStep(state=1).satisfied(context, 10.1)
    assert WaitClearStep().satisfied(context, 10.1)
    context.body = {
        name: _axis(state=MotorState.CLOSED_LOOP_CONTROL) for name in ("a", "b")
    }
    assert WaitReadyStep().satisfied(context, 10.1)
    context.body["a"].axis_error_flags = 4
    assert not WaitClearStep().satisfied(context, 10.1)
    assert "wait_clear" in WaitClearStep().describe_timeout(context, 10.1)


def test_wait_cycle_step_requires_matching_completed_cycle():
    context = FakeStepContext()
    cycle = StateCycle(("a",), MotorState.HOMING)
    context.body["a"].axis_state = MotorState.HOMING
    cycle.observe(context.body)
    context.body["a"].axis_state = MotorState.IDLE
    context.cycle = cycle
    step = WaitCycleStep(names=("a",), state=MotorState.HOMING)
    assert step.satisfied(context, 10.1)
    assert step.timeout_policy == "homing_timeout_seconds"
    calibration = WaitCycleStep(
        names=("a",), state=MotorState.FULL_CALIBRATION_SEQUENCE
    )
    assert calibration.timeout_policy == "calibration_timeout_seconds"
    assert not calibration.satisfied(context, 10.1)


def test_wait_position_and_link_health_steps():
    context = FakeStepContext()
    assert WaitPositionStep(names=("a", "b"), positions=(0.0, 0.0)).satisfied(
        context, 10.1
    )
    assert WaitPreflightStep().satisfied(context, 10.1)
    assert WaitPolicyReadyStep().satisfied(context, 10.1)
    assert WaitPolicyStoppedStep().satisfied(context, 10.1)
    assert WaitHealthStep().satisfied(context, 10.1)
    context.orin_fresh = False
    assert not WaitPolicyReadyStep().satisfied(context, 10.1)
    assert not WaitPolicyStoppedStep().satisfied(context, 10.1)


def test_wait_link_step_records_link_requirement():
    context = FakeStepContext()
    assert WaitLinkStep().satisfied(context, 10.1)
    assert context.script_link_required is True
    context.gate_result = False
    assert not WaitLinkStep().satisfied(context, 10.1)
    assert context.script_link_required is False


def test_operator_and_delay_step_contract():
    operator = OperatorStep("Check clearance", timeout=120.0)
    assert operator.is_wait
    assert operator.prompt_text == "Check clearance"
    assert operator.timeout_policy == "operator_timeout_seconds"
    delay = DelayStep(timeout=15.0)
    assert delay.complete_at_deadline
    assert delay.timeout_policy == "homing_delay_seconds"


def test_named_timeout_policies_replace_sentinel_values():
    settings = OperationalSettings(
        homing_timeout_seconds=47,
        state_transition_timeout_seconds=4,
        zero_ready_timeout_seconds=6,
        arm_timeout_seconds=2,
    )
    homing_wait = WaitStateStep(
        names=("a",), state=1, timeout=30.0, timeout_policy="homing_timeout_seconds"
    )
    assert settings.apply_timeout(homing_wait).timeout == 47
    assert settings.apply_timeout(WaitStateStep(state=1)).timeout == 4
    zero_wait = WaitReadyStep(
        names=("a",), timeout=5.0, timeout_policy="zero_ready_timeout_seconds"
    )
    assert settings.apply_timeout(zero_wait).timeout == 6
    assert settings.apply_timeout(WaitReadyStep(names=("a",))).timeout == 2


def test_registry_returns_script_factories_and_plugins_bypass_budgets(monkeypatch):
    class PluginScriptFactory(ScriptFactory):
        def build(self, names):
            return [WaitHealthStep(timeout=99.0)]

    monkeypatch.setattr(
        "catbot_supervisor_pi.scripts.entry_points",
        lambda **kwargs: [SimpleNamespace(name="custom", load=PluginScriptFactory)],
    )
    settings = OperationalSettings(health_wait_timeout_seconds=7.0)
    scripts = registry(settings)
    assert all(isinstance(factory, ScriptFactory) for factory in scripts.values())
    # Built-in factory steps get OperationalSettings budgets.
    assert math.isclose(scripts["startup"].build(("a",))[0].timeout, 7.0)
    # Plugin factory steps keep constructed timeouts.
    assert math.isclose(scripts["custom"].build(("a",))[0].timeout, 99.0)
    assert all(
        isinstance(step, StepInterface) for step in scripts["startup"].build(("a",))
    )


def test_plugin_must_load_to_script_factory(monkeypatch):
    monkeypatch.setattr(
        "catbot_supervisor_pi.scripts.entry_points",
        lambda **kwargs: [
            SimpleNamespace(name="custom", load=lambda: lambda names: [])
        ],
    )
    with pytest.raises(TypeError, match="ScriptFactory"):
        registry()
