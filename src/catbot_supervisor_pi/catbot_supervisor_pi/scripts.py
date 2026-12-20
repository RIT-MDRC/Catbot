"""Factory-built nonblocking scripts sequenced by ScriptRunner.

ScriptFactory classes build lists of StepInterface strategies from
catbot_supervisor_pi.step. ScriptRunner sequences those strategies
against a StepContext implemented by RpiSupervisor.
"""

import math
from abc import ABC, abstractmethod
from collections.abc import Collection
from dataclasses import dataclass
from importlib.metadata import entry_points
from typing import cast
from uuid import uuid4

from catbot_description.protocol import MotorState

from catbot_supervisor_pi.rpi_configuration import OperationalSettings
from catbot_supervisor_pi.step import (
    DelayStep,
    JobStep,
    MotorStep,
    OperatorStep,
    PositionStep,
    StepContext,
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


def maintenance(
    names: Collection[str], state: int | None = None
) -> list[StepInterface]:
    steps: list[StepInterface] = [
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


def arm_steps(names: Collection[str]) -> list[StepInterface]:
    """Request closed loop only, without configuration or target writes."""
    steps: list[StepInterface] = []
    for name in names:
        steps += [
            MotorStep("state", (name,), MotorState.CLOSED_LOOP_CONTROL),
            WaitReadyStep(names=(name,)),
        ]
    return steps


class ScriptFactory(ABC):
    """Factory interface building one named script step list."""

    @abstractmethod
    def build(self, names: Collection[str]) -> list[StepInterface]:
        """Build StepInterface strategies for the actuator roster."""


@dataclass(frozen=True)
class BuiltInScriptFactory(ScriptFactory):
    """Built-in ScriptFactory applying OperationalSettings timeout budgets."""

    settings: OperationalSettings

    def build(self, names: Collection[str]) -> list[StepInterface]:
        return [self.settings.apply_timeout(step) for step in self.build_steps(names)]

    @abstractmethod
    def build_steps(self, names: Collection[str]) -> list[StepInterface]:
        """Build built-in StepInterface strategies before timeout budgets."""


@dataclass(frozen=True)
class StartupScriptFactory(BuiltInScriptFactory):
    def build_steps(self, names: Collection[str]) -> list[StepInterface]:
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
    def build_steps(self, names: Collection[str]) -> list[StepInterface]:
        return [
            MotorStep("idle"),
            WaitStateStep(state=MotorState.IDLE),
            JobStep("policy", "stop"),
            WaitPolicyStoppedStep(timeout=8.0),
        ]


@dataclass(frozen=True)
class RestartPolicyScriptFactory(BuiltInScriptFactory):
    def build_steps(self, names: Collection[str]) -> list[StepInterface]:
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
    def build_steps(self, names: Collection[str]) -> list[StepInterface]:
        return [
            MotorStep("emergency"),
            WaitStateStep(state=MotorState.IDLE),
        ]


@dataclass(frozen=True)
class HomeScriptFactory(BuiltInScriptFactory):
    def build_steps(self, names: Collection[str]) -> list[StepInterface]:
        return maintenance(names, MotorState.HOMING)


@dataclass(frozen=True)
class CalibrateScriptFactory(BuiltInScriptFactory):
    def build_steps(self, names: Collection[str]) -> list[StepInterface]:
        return calibrate_robot(
            names,
            front_flexion_degrees=self.settings.front_flexion_clearance_degrees,
            speed_cap_motor_turns_s=self.settings.calibration_speed_cap_motor_turns_s,
            accel_cap_motor_turns_s2=self.settings.calibration_accel_cap_motor_turns_s2,
        )


@dataclass(frozen=True)
class ClearErrorsScriptFactory(BuiltInScriptFactory):
    def build_steps(self, names: Collection[str]) -> list[StepInterface]:
        return [
            JobStep("policy", "stop"),
            WaitPolicyStoppedStep(timeout=8.0),
            *maintenance(names),
            JobStep("policy", "clear_errors"),
        ]


@dataclass(frozen=True)
class PromptedMaintenanceScriptFactory(BuiltInScriptFactory):
    state: int

    def build_steps(self, names: Collection[str]) -> list[StepInterface]:
        return prompted_maintenance(names, self.state)


@dataclass(frozen=True)
class HomeRobotScriptFactory(BuiltInScriptFactory):
    def build_steps(self, names: Collection[str]) -> list[StepInterface]:
        return home_robot(
            names,
            front_flexion_degrees=self.settings.front_flexion_clearance_degrees,
        )


@dataclass(frozen=True)
class ZeroAllScriptFactory(BuiltInScriptFactory):
    def build_steps(self, names: Collection[str]) -> list[StepInterface]:
        return zero_all(names)


@dataclass(frozen=True)
class ZeroAxisScriptFactory(BuiltInScriptFactory):
    axis: str

    def build_steps(self, names: Collection[str]) -> list[StepInterface]:
        return zero_position(names, (self.axis,))


def registry(settings: OperationalSettings | None = None) -> dict[str, ScriptFactory]:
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


def zero_all(names: Collection[str]) -> list[StepInterface]:
    names = tuple(names)
    steps = zero_position(names, names)
    return [
        # zero_position builds [WaitReadyStep, PositionStep, WaitPositionStep].
        PositionStep(names=names, positions=cast("PositionStep", steps[1]).positions),
        WaitReadyStep(
            names=names,
            timeout=5.0,
            timeout_policy="zero_ready_timeout_seconds",
        ),
        steps[2],
    ]


def zero_position(
    names: Collection[str], selected: Collection[str]
) -> list[StepInterface]:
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
    names: Collection[str],
    *,
    front_flexion_degrees: float = 30.0,
    speed_cap_motor_turns_s: float = 10.0,
    accel_cap_motor_turns_s2: float = 20.0,
) -> list[StepInterface]:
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
    steps: list[StepInterface] = [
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
    return [
        *steps,
        PositionStep(names=tuple(names), positions=zero),
        WaitPositionStep(names=tuple(names), positions=zero, timeout=15.0),
        # Calibration is done and every joint is settled at zero: restore
        # each drive's profile default speed/acceleration for normal use.
        MotorStep("trajectory_default", tuple(names), cleanup=True),
    ]


def home_robot(
    names: Collection[str], *, front_flexion_degrees: float = 30.0
) -> list[StepInterface]:
    """Home knees/flexion together, then approved abduction. Never clear faults."""
    groups = (
        ("flk", "frk", "blk", "brk", "flf", "frf", "blf", "brf"),
        ("fla", "fra", "bla", "bra"),
    )
    if set(names) != {name for group in groups for name in group}:
        raise ValueError("home_robot requires the complete standard 12-actuator roster")
    steps: list[StepInterface] = [
        MotorStep("idle"),
        WaitStateStep(state=MotorState.IDLE),
    ]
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


def enable_policy_steps(
    names: Collection[str] = (), *, policy_present: bool
) -> list[StepInterface]:
    """One-press RUN sequence: worker, then readiness.

    Speed/acceleration are deliberately not touched here: whatever the
    operator set through the tuning panel stays in effect for the policy
    run, so policy can run at non-default configurations. A policy already
    present is never started again. Opening the gate is deliberately not a
    step: the Pi node's completion handling opens it only after this
    sequence finishes, re-checking local health, link state and measured
    positions then.
    """
    steps: list[StepInterface] = []
    if not policy_present:
        steps.append(JobStep("policy", "start"))
    return [*steps, WaitPolicyReadyStep()]


def prompted_maintenance(names: Collection[str], state: int) -> list[StepInterface]:
    """Example: confirm the setup, then approve each axis before it can move.

    State 11 is controller homing; state 4 is motor calibration, not joint-zero
    measurement. Adapt prompts and axis selection to the physical procedure.
    Existing maintenance finishes by requesting closed loop for each axis.
    """
    steps: list[StepInterface] = []
    for step in maintenance(names, state):
        if (
            isinstance(step, MotorStep)
            and step.operation == "state"
            and step.state == state
        ):
            steps.append(
                OperatorStep(
                    f"Support the robot and check clearance for {step.names[0]}. "
                    f"Confirm to request controller state {state}; this can move the "
                    f"motor.",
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

    def __init__(self, context: StepContext) -> None:
        self.context = context
        self.steps: list[StepInterface] = []
        self.index = 0
        self.deadline: float | None = None
        self.future: StepFuture | None = None
        self.error = ""
        self.prompt: dict[str, str] | None = None
        self._cleanup: list[StepInterface] = []
        self._cleanup_started = False
        self._pending_error = ""

    @property
    def active(self) -> bool:
        return self.index < len(self.steps) and not self.error

    def _carried_cleanup(self) -> list[StepInterface]:
        if self._cleanup_started:
            return list(self.steps[self.index :])
        return list(self._cleanup)

    def start(self, steps: Collection[StepInterface]) -> None:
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

    def respond(self, token: str, now: float) -> None:
        if not self.active or self.prompt is None or token != self.prompt["id"]:
            raise ValueError("No matching operator prompt")
        if self.deadline is None or now >= self.deadline:
            raise ValueError("Operator prompt expired")
        self.index += 1
        self.deadline = self.future = self.prompt = None
        self._finish_if_done()

    def _finish_if_done(self) -> None:
        if self.index >= len(self.steps) and self._pending_error:
            self.error, self._pending_error = self._pending_error, ""

    def _fail(self, message: str) -> None:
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

    def _tick_checked(self, step: StepInterface, now: float) -> None:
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
            raise RuntimeError(detail or f"Script step timed out: {step.timeout_label}")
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

    def tick(self, now: float) -> None:
        if not self.active:
            return
        step = self.steps[self.index]
        if step.cleanup or self._cleanup_started:
            self._cleanup_started = True
        try:
            self._tick_checked(step, now)
        except (RuntimeError, ValueError, OSError, KeyError) as error:
            self._fail(str(error))
