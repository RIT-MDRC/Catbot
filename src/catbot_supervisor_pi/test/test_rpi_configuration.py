"""Operational overrides change real script deadlines and keep hardware data
separate."""

import json
from collections.abc import Collection, Mapping
from dataclasses import dataclass, field, replace
from unittest.mock import Mock

import pytest
from catbot_description.protocol import PROTOCOL_FILE, load_protocol
from catbot_description.validation import json_object
from catbot_supervisor_pi.homing import (
    ErrorState,
    KinematicState,
    StateCycle,
    at_position,
)
from catbot_supervisor_pi.link_health import LinkHealthSnapshot
from catbot_supervisor_pi.rpi_configuration import OperationalSettings
from catbot_supervisor_pi.scripts import ScriptRunner, registry
from catbot_supervisor_pi.step import JobStep, StepFuture, StepInterface

from tests.paths import PROJECT_ROOT_DIR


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


class FakeStepContext:
    """StepContext double with fixed body feedback; records motor commands."""

    def __init__(
        self,
        *,
        actuator_names: tuple[str, ...],
        body: dict[str, FakeErrorState] | None = None,
        fresh: bool = True,
        motor_command: Mock | None = None,
    ) -> None:
        self.actuator_names = actuator_names
        self.script_name = ""
        self.script_link_required = False
        self.positions_at = 0.0
        self.script_position_at = float("inf")
        self.body_timeout = 0.5
        self.gate_reason = ""
        self.body = body or {}
        self.fresh = fresh
        self.motor_command_mock = motor_command if motor_command is not None else Mock()

    def before_dispatch(self, step: StepInterface, now: float) -> None:
        pass

    def gate_check(self, require_action: bool, now: float) -> bool:
        return True

    def health_reason(self, now: float) -> str:
        return ""

    def link_health_snapshot(self, now: float) -> LinkHealthSnapshot:
        return LinkHealthSnapshot(
            orin_fresh=True,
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
        return self.fresh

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
        return self.motor_command_mock(names, operation, state, value, accel_value)

    def supervisor_job(
        self, name: str, start: bool, operation: str
    ) -> StepFuture | None:
        return None

    def publish_position(
        self,
        names: Collection[str],
        positions: Collection[float],
        armed: bool,
        now: float,
    ) -> StepFuture | None:
        return None

    def begin_state_cycle(self, names: Collection[str], state: int) -> None:
        pass

    def current_state_cycle(self) -> StateCycle | None:
        return None


NAMES = tuple(
    leg + joint for leg in ("fl", "fr", "bl", "br") for joint in ("a", "f", "k")
)


def test_clear_timeout_override_changes_when_script_fails():
    settings = OperationalSettings(clear_errors_timeout_seconds=0.8)
    steps = registry(settings)["clear_errors"].build(NAMES)
    step = next(step for step in steps if step.kind == "wait_clear")
    runner = ScriptRunner(FakeStepContext(actuator_names=NAMES, fresh=False))
    runner.start([step])
    runner.tick(1.0)
    runner.tick(1.79)
    assert not runner.error
    runner.tick(1.81)
    assert "wait_clear" in runner.error


def test_homing_overrides_clearance_delay_and_completion_budget():
    settings = OperationalSettings(
        front_flexion_clearance_degrees=12,
        homing_timeout_seconds=47,
        homing_delay_seconds=2,
        position_move_timeout_seconds=9,
    )
    steps = registry(settings)["home_robot"].build(NAMES)
    assert any(getattr(step, "positions", None) == (12, 12) for step in steps)
    assert all(step.timeout == 2 for step in steps if step.kind == "delay")
    assert all(step.timeout == 9 for step in steps if step.kind == "wait_position")
    assert all(step.timeout == 47 for step in steps if step.kind == "wait_cycle")


@pytest.mark.parametrize("value", [0, -1, float("nan"), float("inf"), True])
def test_invalid_operational_setting_rejected(value):
    with pytest.raises(ValueError, match="recovery_timeout_seconds"):
        replace(OperationalSettings(), recovery_timeout_seconds=value)


@pytest.mark.parametrize("value", [0, -1, float("nan"), float("inf"), True])
def test_invalid_enable_blend_rejected(value):
    with pytest.raises(ValueError, match="policy_enable_blend_seconds"):
        replace(OperationalSettings(), policy_enable_blend_seconds=value)


def test_configurable_settle_tolerances():
    body = {
        "a": FakeKinematicState(
            valid=True, position_degrees=0.7, velocity_degrees_per_second=0.6
        )
    }
    assert at_position(body, ["a"], [0], position_tolerance=1, velocity_tolerance=1)
    assert not at_position(
        body, ["a"], [0], position_tolerance=0.5, velocity_tolerance=1
    )
    assert not at_position(
        body, ["a"], [0], position_tolerance=1, velocity_tolerance=0.5
    )


def test_protocol_override_resolves_dbc_relative_to_selected_file(tmp_path):
    data = json.loads(PROTOCOL_FILE.read_text())
    # The bundled description protocol carries no DBC; Foundation
    # owns the CAN database and points the config at it.
    dbc = (
        PROJECT_ROOT_DIR
        / "src/foundation/foundation/component/motor/odrive-cansimple.dbc"
    )
    data["dbc_file"] = str(dbc)
    data["MotorState"]["HOMING"] = 42
    path = tmp_path / "protocol.json"
    path.write_text(json.dumps(data))
    motor_state = json_object(load_protocol(path)["MotorState"], "MotorState")
    assert motor_state["HOMING"] == 42
    data["MotorState"]["IDLE"] = 42
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="duplicate"):
        load_protocol(path)


def test_stop_service_has_the_full_policy_cleanup_budget():
    settings = OperationalSettings(policy_stop_timeout_seconds=11)
    assert settings.apply_timeout(JobStep("policy", "stop")).timeout == 11


def test_startup_job_call_uses_start_restart_budget_instead_of_generic_step_timeout():
    settings = OperationalSettings(
        script_step_timeout_seconds=0.2, job_restart_timeout_seconds=8.0
    )
    startup = registry(settings)["startup"].build(NAMES)
    job = next(step for step in startup if step.kind == "job_start")
    assert job.timeout == settings.job_restart_timeout_seconds
