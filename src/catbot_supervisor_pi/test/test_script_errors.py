from collections.abc import Collection, Mapping
from dataclasses import dataclass, field
from unittest.mock import Mock

from catbot_supervisor.script_errors import clear_timeout_reason
from catbot_supervisor_pi.homing import ErrorState, KinematicState, StateCycle
from catbot_supervisor_pi.link_health import LinkHealthSnapshot
from catbot_supervisor_pi.scripts import ScriptRunner
from catbot_supervisor_pi.step import (
    MotorStep,
    StepFuture,
    StepInterface,
    WaitClearStep,
)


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


def state(
    *,
    heartbeat_available: bool = True,
    axis_error_flags: int = 0,
    axis_error_messages: list[str] | None = None,
    encoder_error_flags: int = 0,
    encoder_error_messages: list[str] | None = None,
) -> FakeErrorState:
    return FakeErrorState(
        heartbeat_available=heartbeat_available,
        axis_error_flags=axis_error_flags,
        axis_error_messages=axis_error_messages or [],
        encoder_error_flags=encoder_error_flags,
        encoder_error_messages=encoder_error_messages or [],
    )


def test_timeout_reports_only_blocking_axes_and_their_decoded_faults():
    body = {
        "bra": state(
            axis_error_flags=256,
            axis_error_messages=["ENCODER_FAILED"],
            encoder_error_flags=128,
            encoder_error_messages=["ABS_SPI_COM_FAIL"],
        ),
        "bla": state(),
        "frk": state(heartbeat_available=False),
    }
    motor_command = Mock()
    context = FakeStepContext(
        actuator_names=tuple(body),
        body=body,
        motor_command=motor_command,
    )
    runner = ScriptRunner(context)
    runner.start([
        WaitClearStep(names=tuple(body), timeout=3),
        MotorStep("state", state=3),
    ])
    runner.tick(0)
    runner.tick(3)
    assert "wait_clear (3 s)" in runner.error
    assert (
        "bra: axis=256 [ENCODER_FAILED], encoder=128 [ABS_SPI_COM_FAIL]" in runner.error
    )
    assert "frk: no fresh CAN heartbeat" in runner.error
    assert "bla:" not in runner.error
    assert not runner.active
    motor_command.assert_not_called()


def test_missing_stale_and_already_cleared_feedback_have_distinct_messages():
    assert "No fresh /body/state/error" in clear_timeout_reason({}, ("a",), 3, False)
    assert "a: missing motor status" in clear_timeout_reason({}, ("a",), 3, True)
    assert "latest report has no blocking axis faults" in clear_timeout_reason(
        {"a": state()}, ("a",), 3, True
    )


def test_undecoded_flags_keep_numeric_value_and_selection_is_respected():
    body = {"a": state(axis_error_flags=256), "b": state(axis_error_flags=8192)}
    message = clear_timeout_reason(body, ("a",), 3, True)
    assert "axis=256 [UNDECODED]" in message
    assert "b:" not in message
