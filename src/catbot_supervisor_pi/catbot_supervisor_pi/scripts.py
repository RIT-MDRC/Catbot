"""Factory-built nonblocking scripts with strategy step classes.

ScriptFactory classes build lists of StepInterface strategies.
ScriptRunner sequences StepInterface strategies against a StepContext.
RpiSupervisor implements StepContext, so concrete step classes hold
their fields and dispatch/satisfaction logic without importing ROS
message or client types. Hardware effects stay in RpiSupervisor.
"""

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from importlib.metadata import entry_points
from typing import ClassVar, Protocol
from uuid import uuid4

from catbot_description.protocol import MotorState
from catbot_supervisor.script_errors import clear_timeout_reason

from catbot_supervisor_pi.homing import at_position
from catbot_supervisor_pi.rpi_configuration import OperationalSettings


class StepContext(Protocol):
    """Hardware and state access RpiSupervisor provides to step strategies."""

    actuator_names: tuple[str, ...]
    script_name: str
    script_link_required: bool
    positions_at: float
    script_position_at: float
    body_timeout: float

    @property
    def gate_reason(self) -> str: ...

    def before_dispatch(self, step: "StepInterface", now: float) -> None: ...

    def gate_check(self, require_action: bool, now: float) -> bool: ...

    def health_reason(self, now: float) -> str: ...

    def link_health_snapshot(self, now: float): ...

    def body_fresh(self, now: float) -> bool: ...

    def body_axes(self) -> dict: ...

    def position_axes(self) -> dict: ...

    def position_tolerances(self) -> tuple[float, float]: ...

    def motor_service_ready(self) -> bool: ...

    def job_service_ready(self) -> bool: ...

    def motor_command(self, names, operation, state, value, accel_value): ...

    def supervisor_job(self, name, start, operation): ...

    def publish_position(self, names, positions, armed, now): ...

    def begin_state_cycle(self, names, state) -> None: ...

    def current_state_cycle(self): ...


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

    kind: ClassVar[str] = ""
    is_wait: ClassVar[bool] = False
    complete_at_deadline: ClassVar[bool] = False
    default_timeout_policy: ClassVar[str] = "script_step_timeout_seconds"

    def __post_init__(self):
        if self.timeout_policy is None:
            object.__setattr__(self, "timeout_policy", self.timeout_policy_name())

    def timeout_policy_name(self) -> str:
        return self.default_timeout_policy

    @property
    def prompt_text(self) -> str | None:
        return None

    @property
    def timeout_label(self) -> str:
        return f"{self.kind} {getattr(self, 'operation', '')}"

    @abstractmethod
    def dispatch(self, context: StepContext, now: float):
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

    def dispatch(self, context: StepContext, now: float):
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

    def dispatch(self, context: StepContext, now: float):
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

    def dispatch(self, context: StepContext, now: float):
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

    def dispatch(self, context: StepContext, now: float):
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
    def body_satisfied(self, context: StepContext, values) -> bool:
        """Return whether fresh body axes satisfy this wait step."""


@dataclass(frozen=True)
class WaitStateStep(WaitBodyStepInterface):
    """Wait until selected axes report one controller state."""

    state: int = 0

    kind: ClassVar[str] = "wait_state"
    default_timeout_policy: ClassVar[str] = "state_transition_timeout_seconds"

    def body_satisfied(self, context: StepContext, values) -> bool:
        return all(
            axis.heartbeat_available and axis.axis_state == self.state
            for axis in values
        )


@dataclass(frozen=True)
class WaitClearStep(WaitBodyStepInterface):
    """Wait until selected axes report no axis errors."""

    kind: ClassVar[str] = "wait_clear"
    default_timeout_policy: ClassVar[str] = "clear_errors_timeout_seconds"

    def body_satisfied(self, context: StepContext, values) -> bool:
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

    def body_satisfied(self, context: StepContext, values) -> bool:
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

    def body_satisfied(self, context: StepContext, values) -> bool:
        return all(
            axis.heartbeat_available
            and (
                axis.axis_state == MotorState.IDLE
                or axis.axis_state == MotorState.CLOSED_LOOP_CONTROL
                and axis.ready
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

    def body_satisfied(self, context: StepContext, values) -> bool:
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
            and len(snapshot.orin_bundle_id) == 64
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


def maintenance(names, state=None):
    steps = [
        MotorStep("idle"),
        WaitStateStep(state=MotorState.IDLE),
        MotorStep("clear_errors"),
        WaitClearStep(),
    ]
    if state is not None:
        for name in names:
            steps += [
                MotorStep("state", (name,), state),
                WaitStateStep(names=(name,), state=state),
                WaitStateStep(
                    names=(name,),
                    state=MotorState.IDLE,
                    timeout=30.0,
                    timeout_policy="homing_timeout_seconds",
                ),
            ]
    return steps + arm_steps(names)


def arm_steps(names):
    """Request closed loop only, without configuration or target writes."""
    steps = []
    for name in names:
        steps += [
            MotorStep("state", (name,), MotorState.CLOSED_LOOP_CONTROL),
            WaitReadyStep(names=(name,)),
        ]
    return steps


class ScriptFactory(ABC):
    """Factory interface building one named script step list."""

    @abstractmethod
    def build(self, names) -> list[StepInterface]:
        """Build StepInterface strategies for the actuator roster."""


@dataclass(frozen=True)
class BuiltInScriptFactory(ScriptFactory):
    """Built-in ScriptFactory applying OperationalSettings timeout budgets."""

    settings: OperationalSettings

    def build(self, names) -> list[StepInterface]:
        return [self.settings.apply_timeout(step) for step in self.build_steps(names)]

    @abstractmethod
    def build_steps(self, names) -> list[StepInterface]:
        """Build built-in StepInterface strategies before timeout budgets."""


@dataclass(frozen=True)
class StartupScriptFactory(BuiltInScriptFactory):
    def build_steps(self, names):
        return [
            WaitHealthStep(timeout=5.0),
            WaitPolicyStoppedStep(timeout=8.0),
            WaitPreflightStep(timeout=120.0),
            *maintenance(names, MotorState.MOTOR_CALIBRATION),
            JobStep("policy", "start"),
            WaitPolicyReadyStep(timeout=120.0),
            WaitLinkStep(timeout=120.0),
        ]


@dataclass(frozen=True)
class ShutdownScriptFactory(BuiltInScriptFactory):
    def build_steps(self, names):
        return [
            MotorStep("idle"),
            WaitStateStep(state=MotorState.IDLE),
            JobStep("policy", "stop"),
            WaitPolicyStoppedStep(timeout=8.0),
        ]


@dataclass(frozen=True)
class RestartPolicyScriptFactory(BuiltInScriptFactory):
    def build_steps(self, names):
        return [
            WaitHealthStep(timeout=5.0),
            WaitPreflightStep(timeout=120.0),
            MotorStep("idle"),
            WaitStateStep(state=MotorState.IDLE),
            *maintenance(names),
            JobStep("policy", "restart", timeout=8.0),
            WaitPolicyReadyStep(timeout=120.0),
            WaitLinkStep(timeout=120.0),
        ]


@dataclass(frozen=True)
class EmergencyScriptFactory(BuiltInScriptFactory):
    def build_steps(self, names):
        return [
            MotorStep("emergency"),
            WaitStateStep(state=MotorState.IDLE),
        ]


@dataclass(frozen=True)
class HomeScriptFactory(BuiltInScriptFactory):
    def build_steps(self, names):
        return maintenance(names, MotorState.HOMING)


@dataclass(frozen=True)
class CalibrateScriptFactory(BuiltInScriptFactory):
    def build_steps(self, names):
        return calibrate_robot(
            names,
            front_flexion_degrees=self.settings.front_flexion_clearance_degrees,
            speed_cap_motor_turns_s=self.settings.calibration_speed_cap_motor_turns_s,
            accel_cap_motor_turns_s2=self.settings.calibration_accel_cap_motor_turns_s2,
        )


@dataclass(frozen=True)
class ClearErrorsScriptFactory(BuiltInScriptFactory):
    def build_steps(self, names):
        return [
            JobStep("policy", "stop"),
            WaitPolicyStoppedStep(timeout=8.0),
            *maintenance(names),
            JobStep("policy", "clear_errors"),
        ]


@dataclass(frozen=True)
class PromptedMaintenanceScriptFactory(BuiltInScriptFactory):
    state: int

    def build_steps(self, names):
        return prompted_maintenance(names, self.state)


@dataclass(frozen=True)
class HomeRobotScriptFactory(BuiltInScriptFactory):
    def build_steps(self, names):
        return home_robot(
            names,
            front_flexion_degrees=self.settings.front_flexion_clearance_degrees,
        )


@dataclass(frozen=True)
class ZeroAllScriptFactory(BuiltInScriptFactory):
    def build_steps(self, names):
        return zero_all(names)


@dataclass(frozen=True)
class ZeroAxisScriptFactory(BuiltInScriptFactory):
    axis: str

    def build_steps(self, names):
        return zero_position(names, (self.axis,))


def registry(settings: OperationalSettings | None = None):
    """Return script name to ScriptFactory, built-ins plus entry-point plugins.

    Entry-point plugins under ``catbot_supervisor.scripts`` load to a
    ScriptFactory instance. Plugin factory steps keep their constructed
    timeouts; OperationalSettings timeout budgets apply only to
    built-in factory steps.
    """
    configured = settings if settings is not None else OperationalSettings()
    scripts: dict[str, ScriptFactory] = {
        "startup": StartupScriptFactory(configured),
        "shutdown": ShutdownScriptFactory(configured),
        "restart_policy": RestartPolicyScriptFactory(configured),
        "emergency": EmergencyScriptFactory(configured),
        "home": HomeScriptFactory(configured),
        "calibrate": CalibrateScriptFactory(configured),
        "full_calibrate": CalibrateScriptFactory(configured),
        "clear_errors": ClearErrorsScriptFactory(configured),
        "sample_home": PromptedMaintenanceScriptFactory(configured, MotorState.HOMING),
        "sample_calibrate": PromptedMaintenanceScriptFactory(
            configured, MotorState.MOTOR_CALIBRATION
        ),
        "home_robot": HomeRobotScriptFactory(configured),
        "zero_all": ZeroAllScriptFactory(configured),
    }
    for leg in ("fl", "fr", "bl", "br"):
        for joint in ("a", "f", "k"):
            axis = leg + joint
            scripts[f"zero_{axis}"] = ZeroAxisScriptFactory(configured, axis)
    for plugin in entry_points(group="catbot_supervisor.scripts"):
        if plugin.name in scripts:
            raise ValueError(f"Script already registered: {plugin.name}")
        factory = plugin.load()
        if not isinstance(factory, ScriptFactory):
            raise TypeError(
                f"Script plugin must load to a ScriptFactory instance: {plugin.name}"
            )
        scripts[plugin.name] = factory
    return scripts


def zero_all(names):
    names = tuple(names)
    steps = zero_position(names, names)
    return [
        PositionStep(names=names, positions=steps[1].positions),
        WaitReadyStep(
            names=names,
            timeout=5.0,
            timeout_policy="zero_ready_timeout_seconds",
        ),
        steps[2],
    ]


def zero_position(names, selected):
    """Move selected already-ready axes to logical zero without arming them."""
    names, selected = tuple(names), tuple(selected)
    if (
        not names
        or len(set(names)) != len(names)
        or not selected
        or len(set(selected)) != len(selected)
        or not set(selected).issubset(names)
    ):
        raise ValueError("Zero position requires distinct configured actuator names")
    zero = (0.0,) * len(selected)
    return [
        WaitReadyStep(
            names=names,
            timeout=5.0,
            timeout_policy="zero_ready_timeout_seconds",
        ),
        PositionStep(names=selected, positions=zero, armed=True),
        WaitPositionStep(names=selected, positions=zero, timeout=15.0),
    ]


def calibrate_robot(
    names,
    *,
    front_flexion_degrees=30.0,
    speed_cap_motor_turns_s=10.0,
    accel_cap_motor_turns_s2=20.0,
):
    """Calibrate, hold abduction, home in order, then settle every joint at zero.

    All calibration motion runs with the trajectory speed capped at
    ``speed_cap_motor_turns_s`` and the trajectory acceleration capped at
    ``accel_cap_motor_turns_s2``. Restoring each drive's profile default
    speed/acceleration is a cleanup step: it runs on success, failure,
    timeout, and preemption, so calibration caps cannot persist into a
    policy run.
    """
    if (
        isinstance(speed_cap_motor_turns_s, bool)
        or not isinstance(speed_cap_motor_turns_s, (int, float))
        or not math.isfinite(speed_cap_motor_turns_s)
        or speed_cap_motor_turns_s <= 0
    ):
        raise ValueError("Calibration speed cap must be finite and positive")
    if (
        isinstance(accel_cap_motor_turns_s2, bool)
        or not isinstance(accel_cap_motor_turns_s2, (int, float))
        or not math.isfinite(accel_cap_motor_turns_s2)
        or accel_cap_motor_turns_s2 <= 0
    ):
        raise ValueError("Calibration acceleration cap must be finite and positive")
    groups = (
        ("flk", "frk", "blk", "brk", "flf", "frf", "blf", "brf"),
        ("bla", "bra"),
        ("fla", "fra"),
    )
    required = {name for group in groups for name in group}
    if len(names) != len(required) or set(names) != required:
        raise ValueError(
            "Robot calibration requires the complete standard 12-actuator roster"
        )
    steps = [
        # Push Foundation's trajectory config to every drive first, with the
        # speed and acceleration capped: CANSimple cannot read the drives'
        # saved trap_traj config back, so overwrite it before any motion.
        MotorStep(
            "trajectory_cap",
            tuple(names),
            value=float(speed_cap_motor_turns_s),
            accel_value=float(accel_cap_motor_turns_s2),
        ),
        MotorStep("idle"),
        WaitStateStep(state=MotorState.IDLE),
        MotorStep("clear_errors"),
        WaitClearStep(),
        MotorStep("state", tuple(names), MotorState.FULL_CALIBRATION_SEQUENCE),
        WaitCycleStep(
            names=tuple(names),
            state=MotorState.FULL_CALIBRATION_SEQUENCE,
            timeout=60.0,
        ),
        *arm_steps(("fla", "fra", "bla", "bra")),
    ]
    for group in groups:
        if group == ("fla", "fra"):
            front = ("flf", "frf")
            steps += [
                PositionStep(
                    names=front,
                    positions=(front_flexion_degrees, front_flexion_degrees),
                ),
                WaitPositionStep(
                    names=front,
                    positions=(front_flexion_degrees, front_flexion_degrees),
                    timeout=15.0,
                ),
            ]
        steps += [
            MotorStep("state", group, MotorState.HOMING),
            WaitCycleStep(names=group, state=MotorState.HOMING, timeout=30.0),
            *arm_steps(group),
        ]
    zero = (0.0,) * len(names)
    return steps + [
        PositionStep(names=tuple(names), positions=zero),
        WaitPositionStep(names=tuple(names), positions=zero, timeout=15.0),
        # Calibration is done and every joint is settled at zero: restore
        # each drive's profile default speed/acceleration for normal use.
        MotorStep("trajectory_default", tuple(names), cleanup=True),
    ]


def home_robot(names, *, front_flexion_degrees=30.0):
    """Home knees/flexion together, then approved abduction. Never clear faults."""
    groups = (
        ("flk", "frk", "blk", "brk", "flf", "frf", "blf", "brf"),
        ("fla", "fra", "bla", "bra"),
    )
    if set(names) != {name for group in groups for name in group}:
        raise ValueError("home_robot requires the complete standard 12-actuator roster")
    steps = [MotorStep("idle"), WaitStateStep(state=MotorState.IDLE)]
    for index, group in enumerate(groups):
        if index == 1:
            front = ("flf", "frf")
            steps += [
                PositionStep(
                    names=front,
                    positions=(front_flexion_degrees, front_flexion_degrees),
                ),
                WaitPositionStep(
                    names=front,
                    positions=(front_flexion_degrees, front_flexion_degrees),
                    timeout=15.0,
                ),
                DelayStep(timeout=15.0),
                OperatorStep(
                    "Confirm that the front legs are clear before "
                    "abduction/adduction homing. Confirming allows the motors to move.",
                    timeout=120.0,
                ),
                DelayStep(timeout=15.0),
            ]
        if index == 0:
            steps += [
                MotorStep("state", group, MotorState.HOMING),
                WaitCycleStep(names=group, state=MotorState.HOMING, timeout=30.0),
                *arm_steps(group),
            ]
        else:
            for name in group:
                steps += [
                    MotorStep("state", (name,), MotorState.HOMING),
                    WaitStateStep(names=(name,), state=MotorState.HOMING),
                    WaitStateStep(
                        names=(name,),
                        state=MotorState.IDLE,
                        timeout=30.0,
                        timeout_policy="homing_timeout_seconds",
                    ),
                    *arm_steps((name,)),
                ]
        steps.append(DelayStep(timeout=15.0))
    return steps


def enable_policy_steps(names=(), *, policy_present):
    """One-press RUN sequence: worker, then readiness.

    Speed/acceleration are deliberately not touched here: whatever the
    operator set through the tuning panel stays in effect for the policy
    run, so policy can run at non-default configurations. A policy already
    present is never started again. Opening the gate is deliberately not a
    step: the Pi node's completion handling opens it only after this
    sequence finishes, re-checking local health, link state and measured
    positions then.
    """
    steps = []
    if not policy_present:
        steps.append(JobStep("policy", "start"))
    return steps + [WaitPolicyReadyStep()]


def prompted_maintenance(names, state):
    """Example: confirm the setup, then approve each axis before it can move.

    State 11 is controller homing; state 4 is motor calibration, not joint-zero
    measurement. Adapt prompts and axis selection to the physical procedure.
    Existing maintenance finishes by requesting closed loop for each axis.
    """
    steps = []
    for step in maintenance(names, state):
        if (
            isinstance(step, MotorStep)
            and step.operation == "state"
            and step.state == state
        ):
            steps.append(
                OperatorStep(
                    f"Support the robot and check clearance for {step.names[0]}. "
                    f"Confirm to request controller state {state}; this can move the motor.",
                    timeout=120.0,
                )
            )
        steps.append(step)
    return steps


class ScriptRunner:
    """One step per tick; emergency replacement never waits for an old future.

    Steps marked ``cleanup`` behave like a finally block: they run after
    the main steps succeed, fail, or time out, and if another script
    preempts (emergency/shutdown) they are carried after that script.
    The original error is preserved and only surfaces once cleanup has
    run, so the node does not emergency-replace the runner mid-cleanup.
    """

    def __init__(self, context: StepContext):
        self.context = context
        self.steps = []
        self.index = 0
        self.deadline = None
        self.future = None
        self.error = ""
        self.prompt = None
        self._cleanup = []
        self._cleanup_started = False
        self._pending_error = ""

    @property
    def active(self):
        return self.index < len(self.steps) and not self.error

    def _carried_cleanup(self):
        if self._cleanup_started:
            return list(self.steps[self.index :])
        return list(self._cleanup)

    def start(self, steps):
        carried = self._carried_cleanup()
        steps = list(steps)
        main = [step for step in steps if not step.cleanup]
        cleanup = [step for step in steps if step.cleanup]
        # Carried cleanup from a preempted script runs after the new
        # script's main steps, before any cleanup of its own.
        self.steps = main + carried + cleanup
        self._cleanup = carried + cleanup
        self._cleanup_started = not main and bool(self._cleanup)
        self.index = 0
        self.deadline = self.future = None
        self.error = ""
        self._pending_error = ""
        self.prompt = None

    def respond(self, token, now):
        if not self.active or self.prompt is None or token != self.prompt["id"]:
            raise ValueError("No matching operator prompt")
        if self.deadline is None or now >= self.deadline:
            raise ValueError("Operator prompt expired")
        self.index += 1
        self.deadline = self.future = self.prompt = None
        self._finish_if_done()

    def _finish_if_done(self):
        if self.index >= len(self.steps) and self._pending_error:
            self.error, self._pending_error = self._pending_error, ""

    def _fail(self, message):
        self.prompt = None
        self.deadline = self.future = None
        if self._cleanup_started:
            # Cleanup itself failed; keep the original error primary.
            self.error = (
                f"{self._pending_error}; cleanup failed: {message}"
                if self._pending_error
                else message
            )
            self._pending_error = ""
            self.index = len(self.steps)
            return
        if self._cleanup:
            self._pending_error = message
            self._cleanup_started = True
            self.index = len(self.steps) - len(self._cleanup)
            return
        self.error = message

    def tick(self, now):
        if not self.active:
            return
        step = self.steps[self.index]
        if step.cleanup or self._cleanup_started:
            self._cleanup_started = True
        try:
            if self.deadline is None:
                self.deadline = now + step.timeout
            if step.complete_at_deadline:
                if now >= self.deadline:
                    self.index += 1
                    self.deadline = None
                    self._finish_if_done()
                return
            if now >= self.deadline:
                detail = step.describe_timeout(self.context, now)
                raise RuntimeError(
                    detail or f"Script step timed out: {step.timeout_label}"
                )
            if step.prompt_text is not None:
                if self.prompt is None:
                    self.prompt = {"id": uuid4().hex, "text": step.prompt_text}
                return
            if not step.is_wait and self.future is None:
                self.context.before_dispatch(step, now)
                self.future = step.dispatch(self.context, now)
            done = (
                step.satisfied(self.context, now)
                if step.is_wait
                else self.future is not None and self.future.done()
            )
            if not done:
                return
            if self.future is not None:
                result = self.future.result()
                if result is None or not result.success:
                    raise RuntimeError(getattr(result, "message", "service failed"))
            self.index += 1
            self.deadline = self.future = None
            self._finish_if_done()
        except (RuntimeError, ValueError, OSError, KeyError) as error:
            self._fail(str(error))
