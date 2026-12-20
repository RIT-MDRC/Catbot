"""Step strategy classes for Pi supervisor scripts.

StepInterface strategies hold their fields plus dispatch and
satisfaction logic. RpiSupervisor implements StepContext, so concrete
step classes never import ROS message or client types; hardware
effects stay in RpiSupervisor. Script factories and ScriptRunner
live in catbot_supervisor_pi.scripts, which imports this module.
"""

from abc import ABC, abstractmethod
from collections.abc import Collection
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, ClassVar, Protocol

from catbot_description.protocol import MotorState
from catbot_supervisor.script_errors import clear_timeout_reason

from catbot_supervisor_pi.homing import StateCycle, at_position
from catbot_supervisor_pi.link_health import LinkHealthSnapshot

if TYPE_CHECKING:
    from catbot_interfaces.msg import ActuatorErrorState, ActuatorKinematicState

BUNDLE_ID_HEX_LENGTH = 64


class StepResult(Protocol):
    """Service result a dispatched step future resolves to."""

    success: bool


class StepFuture(Protocol):
    """Future returned by a dispatched step: ROS or concurrent future."""

    def done(self) -> bool: ...

    def result(self) -> StepResult | None: ...


class StepContext(Protocol):
    """Hardware and state access RpiSupervisor provides to step strategies."""

    script_name: str
    script_link_required: bool
    positions_at: float
    script_position_at: float
    body_timeout: float

    @property
    def actuator_names(self) -> tuple[str, ...]: ...

    @property
    def gate_reason(self) -> str: ...

    def before_dispatch(self, step: "StepInterface", now: float) -> None: ...

    def gate_check(self, require_action: bool, now: float) -> bool: ...

    def health_reason(self, now: float) -> str: ...

    def link_health_snapshot(self, now: float) -> LinkHealthSnapshot: ...

    def body_fresh(self, now: float) -> bool: ...

    def body_axes(self) -> dict[str, "ActuatorErrorState"]: ...

    def position_axes(self) -> dict[str, "ActuatorKinematicState"]: ...

    def position_tolerances(self) -> tuple[float, float]: ...

    def motor_service_ready(self) -> bool: ...

    def job_service_ready(self) -> bool: ...

    def motor_command(
        self,
        names: Collection[str],
        operation: str,
        state: int,
        value: float,
        accel_value: float,
    ) -> StepFuture: ...

    def supervisor_job(self, name: str, start: bool, operation: str) -> StepFuture: ...

    def publish_position(
        self,
        names: Collection[str],
        positions: Collection[float],
        armed: bool,
        now: float,
    ) -> StepFuture | None: ...

    def begin_state_cycle(self, names: Collection[str], state: int) -> None: ...

    def current_state_cycle(self) -> StateCycle | None: ...


@dataclass(frozen=True)
class StepInterface(ABC):
    """Strategy interface for one script step.

    Concrete step classes own their fields plus dispatch and
    satisfaction logic. ``timeout_policy`` names the
    OperationalSettings budget field that
    OperationalSettings.apply_timeout uses for built-in factory steps;
    plugin factory steps keep their constructed timeout.
    """

    timeout: float = field(default=3.0, kw_only=True)
    # Cleanup steps run after the script succeeds, fails, times out, or is
    # preempted (carried after the preempting script), like a finally block.
    cleanup: bool = field(default=False, kw_only=True)
    timeout_policy: str | None = field(default=None, kw_only=True)

    is_wait: ClassVar[bool] = False
    complete_at_deadline: ClassVar[bool] = False
    default_timeout_policy: ClassVar[str] = "script_step_timeout_seconds"

    def __post_init__(self) -> None:
        if self.timeout_policy is None:
            object.__setattr__(self, "timeout_policy", self.timeout_policy_name())

    @property
    def kind(self) -> str:
        return ""

    def timeout_policy_name(self) -> str:
        return self.default_timeout_policy

    @property
    def prompt_text(self) -> str | None:
        return None

    @property
    def timeout_label(self) -> str:
        return f"{self.kind} {getattr(self, 'operation', '')}"

    @abstractmethod
    def dispatch(self, context: StepContext, now: float) -> StepFuture | None:
        """Start the step effect; return a future, or None to retry."""

    @abstractmethod
    def satisfied(self, context: StepContext, now: float) -> bool:
        """Return whether a wait step condition currently holds."""

    def describe_timeout(self, context: StepContext, now: float) -> str | None:
        return None


@dataclass(frozen=True)
class ActionStepInterface(StepInterface):
    """StepInterface strategy completed by its dispatch future."""

    def satisfied(self, context: StepContext, now: float) -> bool:
        return False


@dataclass(frozen=True)
class WaitStepInterface(StepInterface):
    """StepInterface strategy completed by a satisfied condition."""

    is_wait: ClassVar[bool] = True

    def dispatch(self, context: StepContext, now: float) -> None:
        return None


@dataclass(frozen=True)
class MotorStep(ActionStepInterface):
    """Foundation MotorCommand strategy."""

    operation: str
    names: tuple[str, ...] = ()
    state: int = 0
    value: float = 0.0
    accel_value: float = 0.0

    kind: ClassVar[str] = "motor"

    def dispatch(self, context: StepContext, now: float) -> StepFuture | None:
        if self.operation not in ("idle", "emergency", "clear_errors"):
            if context.script_link_required and not context.gate_check(False, now):
                raise RuntimeError(context.gate_reason)
            if context.health_reason(now):
                raise RuntimeError("Pi health prevents motor operation")
        if not context.motor_service_ready():
            return None
        if (
            self.operation == "state"
            and self.state == MotorState.CLOSED_LOOP_CONTROL
            and context.script_name in ("home_robot", "calibrate", "full_calibrate")
            and (
                not context.body_fresh(now)
                or any(
                    axis.axis_state == MotorState.HOMING
                    for axis in context.body_axes().values()
                )
            )
        ):
            raise RuntimeError(
                "Cannot arm while an actuator is homing or feedback is stale"
            )
        if self.operation == "state" and self.state in (
            MotorState.FULL_CALIBRATION_SEQUENCE,
            MotorState.HOMING,
        ):
            context.begin_state_cycle(self.names or context.actuator_names, self.state)
        return context.motor_command(
            self.names,
            self.operation,
            self.state,
            self.value,
            self.accel_value,
        )


@dataclass(frozen=True)
class PositionStep(ActionStepInterface):
    """Actuator position publish strategy, armed or move publisher."""

    names: tuple[str, ...]
    positions: tuple[float, ...]
    armed: bool = False

    @property
    def kind(self) -> str:
        return "position_armed" if self.armed else "position"

    def dispatch(self, context: StepContext, now: float) -> StepFuture | None:
        if context.script_link_required and not context.gate_check(False, now):
            raise RuntimeError(context.gate_reason)
        reason = context.health_reason(now)
        if reason:
            raise RuntimeError(reason)
        body = context.body_axes()
        if not context.body_fresh(now) or not all(
            body[name].heartbeat_available
            and not body[name].axis_error_flags
            and body[name].axis_state
            in (MotorState.IDLE, MotorState.CLOSED_LOOP_CONTROL)
            for name in self.names
        ):
            raise RuntimeError("Position move requires fresh idle or closed-loop axes")
        if self.armed and not all(
            body[name].ready and body[name].axis_state == MotorState.CLOSED_LOOP_CONTROL
            for name in self.names
        ):
            raise RuntimeError("Zero position requires selected axes in closed loop")
        return context.publish_position(self.names, self.positions, self.armed, now)


@dataclass(frozen=True)
class JobStep(ActionStepInterface):
    """Orin SupervisorJob strategy."""

    job_name: str
    operation: str

    @property
    def kind(self) -> str:
        return f"job_{self.operation}"

    @property
    def timeout_label(self) -> str:
        return f"{self.kind} {self.job_name}"

    def timeout_policy_name(self) -> str:
        return {
            "start": "job_restart_timeout_seconds",
            "restart": "job_restart_timeout_seconds",
            "stop": "policy_stop_timeout_seconds",
        }.get(self.operation, "script_step_timeout_seconds")

    def dispatch(self, context: StepContext, now: float) -> StepFuture | None:
        if not context.job_service_ready():
            return None
        return context.supervisor_job(
            self.job_name,
            start=self.operation == "start",
            operation=self.operation,
        )


@dataclass(frozen=True)
class WaitBodyStepInterface(WaitStepInterface):
    """Wait strategy gated on fresh Foundation body state."""

    names: tuple[str, ...] = ()

    def satisfied(self, context: StepContext, now: float) -> bool:
        if not context.body_fresh(now):
            return False
        body = context.body_axes()
        values = [body[name] for name in self.names or context.actuator_names]
        return self.body_satisfied(context, values)

    @abstractmethod
    def body_satisfied(
        self, context: StepContext, values: list["ActuatorErrorState"]
    ) -> bool:
        """Return whether fresh body axes satisfy this wait step."""


@dataclass(frozen=True)
class WaitStateStep(WaitBodyStepInterface):
    """Wait until selected axes report one controller state."""

    state: int = 0

    kind: ClassVar[str] = "wait_state"
    default_timeout_policy: ClassVar[str] = "state_transition_timeout_seconds"

    def body_satisfied(
        self, context: StepContext, values: list["ActuatorErrorState"]
    ) -> bool:
        return all(
            axis.heartbeat_available and axis.axis_state == self.state
            for axis in values
        )


@dataclass(frozen=True)
class WaitClearStep(WaitBodyStepInterface):
    """Wait until selected axes report no axis errors."""

    kind: ClassVar[str] = "wait_clear"
    default_timeout_policy: ClassVar[str] = "clear_errors_timeout_seconds"

    def body_satisfied(
        self, context: StepContext, values: list["ActuatorErrorState"]
    ) -> bool:
        return all(
            axis.heartbeat_available and not axis.axis_error_flags for axis in values
        )

    def describe_timeout(self, context: StepContext, now: float) -> str:
        return clear_timeout_reason(
            context.body_axes(),
            self.names or context.actuator_names,
            self.timeout,
            context.body_fresh(now),
        )


@dataclass(frozen=True)
class WaitReadyStep(WaitBodyStepInterface):
    """Wait until selected axes are ready in closed loop."""

    kind: ClassVar[str] = "wait_ready"
    default_timeout_policy: ClassVar[str] = "arm_timeout_seconds"

    def body_satisfied(
        self, context: StepContext, values: list["ActuatorErrorState"]
    ) -> bool:
        return all(
            axis.ready
            and axis.axis_state == MotorState.CLOSED_LOOP_CONTROL
            and axis.heartbeat_available
            and not axis.axis_error_flags
            for axis in values
        )


@dataclass(frozen=True)
class WaitFaultStopStep(WaitBodyStepInterface):
    """Wait until every axis is idle or holding closed loop ready."""

    kind: ClassVar[str] = "wait_fault_stop"

    def body_satisfied(
        self, context: StepContext, values: list["ActuatorErrorState"]
    ) -> bool:
        return all(
            axis.heartbeat_available
            and (
                axis.axis_state == MotorState.IDLE
                or (axis.axis_state == MotorState.CLOSED_LOOP_CONTROL and axis.ready)
            )
            for axis in values
        )


@dataclass(frozen=True)
class WaitCycleStep(WaitBodyStepInterface):
    """Wait until a homing or calibration state cycle completes."""

    state: int = 0

    kind: ClassVar[str] = "wait_cycle"

    def timeout_policy_name(self) -> str:
        return (
            "calibration_timeout_seconds"
            if self.state == MotorState.FULL_CALIBRATION_SEQUENCE
            else "homing_timeout_seconds"
        )

    def body_satisfied(
        self, context: StepContext, values: list["ActuatorErrorState"]
    ) -> bool:
        cycle = context.current_state_cycle()
        return (
            cycle is not None
            and cycle.names == self.names
            and cycle.state == self.state
            and cycle.complete(context.body_axes())
        )


@dataclass(frozen=True)
class WaitPositionStep(WaitStepInterface):
    """Wait until measured positions settle at commanded targets."""

    names: tuple[str, ...]
    positions: tuple[float, ...]

    kind: ClassVar[str] = "wait_position"
    default_timeout_policy: ClassVar[str] = "position_move_timeout_seconds"

    def satisfied(self, context: StepContext, now: float) -> bool:
        position_tolerance, velocity_tolerance = context.position_tolerances()
        return (
            context.positions_at > context.script_position_at
            and now - context.positions_at <= context.body_timeout
            and at_position(
                context.position_axes(),
                self.names,
                self.positions,
                position_tolerance=position_tolerance,
                velocity_tolerance=velocity_tolerance,
            )
        )


@dataclass(frozen=True)
class WaitPreflightStep(WaitStepInterface):
    """Wait until the Orin heartbeat reports preflight passed."""

    kind: ClassVar[str] = "wait_preflight"
    default_timeout_policy: ClassVar[str] = "policy_startup_timeout_seconds"

    def satisfied(self, context: StepContext, now: float) -> bool:
        snapshot = context.link_health_snapshot(now)
        return snapshot.orin_fresh and snapshot.orin_preflight_passed


@dataclass(frozen=True)
class WaitPolicyReadyStep(WaitStepInterface):
    """Wait until the Orin policy is preflighted, ready, and verified."""

    kind: ClassVar[str] = "wait_policy_ready"
    default_timeout_policy: ClassVar[str] = "policy_startup_timeout_seconds"

    def satisfied(self, context: StepContext, now: float) -> bool:
        snapshot = context.link_health_snapshot(now)
        return (
            snapshot.orin_fresh
            and snapshot.orin_preflight_passed
            and snapshot.orin_policy_ready
            and snapshot.orin_policy_verified
            and len(snapshot.orin_bundle_id) == BUNDLE_ID_HEX_LENGTH
        )


@dataclass(frozen=True)
class WaitPolicyStoppedStep(WaitStepInterface):
    """Wait until the Orin heartbeat confirms the policy process is gone."""

    kind: ClassVar[str] = "wait_policy_stopped"
    default_timeout_policy: ClassVar[str] = "policy_stop_timeout_seconds"

    def satisfied(self, context: StepContext, now: float) -> bool:
        snapshot = context.link_health_snapshot(now)
        return snapshot.orin_fresh and not snapshot.orin_policy_present


@dataclass(frozen=True)
class WaitHealthStep(WaitStepInterface):
    """Wait until Pi health permits motor operation."""

    kind: ClassVar[str] = "wait_health"
    default_timeout_policy: ClassVar[str] = "health_wait_timeout_seconds"

    def satisfied(self, context: StepContext, now: float) -> bool:
        return not context.link_health_snapshot(now).health_reason


@dataclass(frozen=True)
class WaitLinkStep(WaitStepInterface):
    """Wait until ActionGate accepts the Orin action link as healthy."""

    kind: ClassVar[str] = "wait_link"
    default_timeout_policy: ClassVar[str] = "policy_startup_timeout_seconds"

    def satisfied(self, context: StepContext, now: float) -> bool:
        healthy = context.gate_check(True, now)
        context.script_link_required = healthy
        return healthy


@dataclass(frozen=True)
class OperatorStep(WaitStepInterface):
    """Wait for explicit operator confirmation of one prompt."""

    text: str

    kind: ClassVar[str] = "wait_operator"
    default_timeout_policy: ClassVar[str] = "operator_timeout_seconds"

    @property
    def operation(self) -> str:
        return self.text

    @property
    def prompt_text(self) -> str:
        return self.text

    def satisfied(self, context: StepContext, now: float) -> bool:
        return False


@dataclass(frozen=True)
class DelayStep(WaitStepInterface):
    """Wait for the step deadline without dispatching hardware effects."""

    kind: ClassVar[str] = "delay"
    complete_at_deadline: ClassVar[bool] = True
    default_timeout_policy: ClassVar[str] = "homing_delay_seconds"

    def satisfied(self, context: StepContext, now: float) -> bool:
        return False
