"""Extensible nonblocking scripts; hardware effects go through Foundation I/O."""

import math
from dataclasses import dataclass
from importlib.metadata import entry_points
from uuid import uuid4

from foundation.protocol import MotorState

from catbot_supervisor.rpi_configuration import OperationalSettings


@dataclass(frozen=True)
class Step:
    kind: str
    operation: str = ""
    names: tuple[str, ...] = ()
    state: int = 0
    timeout: float = 3.0
    positions: tuple[float, ...] = ()
    value: float = 0.0
    accel_value: float = 0.0
    # Cleanup steps run after the script succeeds, fails, times out, or is
    # preempted (carried after the preempting script), like a finally block.
    cleanup: bool = False


def maintenance(names, state=None):
    steps = [
        Step("motor", "idle"),
        Step("wait_state", state=MotorState.IDLE),
        Step("motor", "clear_errors"),
        Step("wait_clear"),
    ]
    if state is not None:
        for name in names:
            steps += [
                Step("motor", "state", (name,), state),
                Step("wait_state", names=(name,), state=state),
                Step("wait_state", names=(name,), state=MotorState.IDLE, timeout=30.0),
            ]
    return steps + arm_steps(names)


def arm_steps(names):
    """Request closed loop only, without configuration or target writes."""
    steps = []
    for name in names:
        steps += [
            Step("motor", "state", (name,), MotorState.CLOSED_LOOP_CONTROL),
            Step("wait_ready", names=(name,)),
        ]
    return steps


def registry(settings: OperationalSettings | None = None):
    configured = settings if settings is not None else OperationalSettings()
    scripts = {
        "startup": lambda names: (
            [
                Step("wait_health", timeout=5.0),
                Step("wait_policy_stopped", timeout=8.0),
                Step("wait_preflight", timeout=120.0),
                *maintenance(names, MotorState.MOTOR_CALIBRATION),
                Step("motor", "trajectory_default", tuple(names)),
                Step("job_start", "policy"),
                Step("wait_policy_ready", timeout=120.0),
                Step("wait_link", timeout=120.0),
            ]
        ),
        "shutdown": lambda names: [
            Step("motor", "idle"),
            Step("wait_state", state=MotorState.IDLE),
            Step("job_stop", "policy"),
            Step("wait_policy_stopped", timeout=8.0),
        ],
        "restart_policy": lambda names: [
            Step("wait_health", timeout=5.0),
            Step("wait_preflight", timeout=120.0),
            Step("motor", "idle"),
            Step("wait_state", state=MotorState.IDLE),
            *maintenance(names),
            Step("motor", "trajectory_default", tuple(names)),
            Step("job_restart", "policy", timeout=8.0),
            Step("wait_policy_ready", timeout=120.0),
            Step("wait_link", timeout=120.0),
        ],
        "emergency": lambda names: [
            Step("motor", "emergency"),
            Step("wait_state", state=MotorState.IDLE),
        ],
        "home": lambda names: maintenance(names, MotorState.HOMING),
        "calibrate": lambda names: calibrate_robot(
            names,
            front_flexion_degrees=configured.front_flexion_clearance_degrees,
            speed_cap_motor_turns_s=configured.calibration_speed_cap_motor_turns_s,
            accel_cap_motor_turns_s2=configured.calibration_accel_cap_motor_turns_s2,
        ),
        "full_calibrate": lambda names: calibrate_robot(
            names,
            front_flexion_degrees=configured.front_flexion_clearance_degrees,
            speed_cap_motor_turns_s=configured.calibration_speed_cap_motor_turns_s,
            accel_cap_motor_turns_s2=configured.calibration_accel_cap_motor_turns_s2,
        ),
        "clear_errors": lambda names: [
            Step("job_stop", "policy"),
            Step("wait_policy_stopped", timeout=8.0),
            *maintenance(names),
            Step("job_clear_errors", "policy"),
        ],
        "sample_home": lambda names: prompted_maintenance(names, MotorState.HOMING),
        "sample_calibrate": lambda names: prompted_maintenance(
            names, MotorState.MOTOR_CALIBRATION
        ),
        "home_robot": lambda names: home_robot(
            names, front_flexion_degrees=configured.front_flexion_clearance_degrees
        ),
        "zero_all": zero_all,
    }
    for leg in ("fl", "fr", "bl", "br"):
        for joint in ("a", "f", "k"):
            axis = leg + joint
            scripts[f"zero_{axis}"] = lambda names, selected=axis: zero_position(
                names, (selected,)
            )
    scripts = {
        name: (
            lambda names, factory=factory: [
                configured.step(step) for step in factory(names)
            ]
        )
        for name, factory in scripts.items()
    }
    for plugin in entry_points(group="catbot_supervisor.scripts"):
        if plugin.name in scripts:
            raise ValueError(f"Script already registered: {plugin.name}")
        scripts[plugin.name] = plugin.load()
    return scripts


def zero_all(names):
    names = tuple(names)
    steps = zero_position(names, names)
    return [
        Step("position", names=names, positions=steps[1].positions),
        Step("wait_ready", names=names, timeout=5.0),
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
        Step("wait_ready", names=names, timeout=5.0),
        Step("position_armed", names=selected, positions=zero),
        Step("wait_position", names=selected, positions=zero, timeout=15.0),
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
    policy run. Policy enable also re-asserts the defaults as a backstop.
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
        Step(
            "motor",
            "trajectory_cap",
            tuple(names),
            value=float(speed_cap_motor_turns_s),
            accel_value=float(accel_cap_motor_turns_s2),
        ),
        Step("motor", "idle"),
        Step("wait_state", state=MotorState.IDLE),
        Step("motor", "clear_errors"),
        Step("wait_clear"),
        Step("motor", "state", tuple(names), MotorState.FULL_CALIBRATION_SEQUENCE),
        Step(
            "wait_cycle",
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
                Step(
                    "position",
                    names=front,
                    positions=(front_flexion_degrees, front_flexion_degrees),
                ),
                Step(
                    "wait_position",
                    names=front,
                    positions=(front_flexion_degrees, front_flexion_degrees),
                    timeout=15.0,
                ),
            ]
        steps += [
            Step("motor", "state", group, MotorState.HOMING),
            Step("wait_cycle", names=group, state=MotorState.HOMING, timeout=30.0),
            *arm_steps(group),
        ]
    zero = (0.0,) * len(names)
    return steps + [
        Step("position", names=tuple(names), positions=zero),
        Step("wait_position", names=tuple(names), positions=zero, timeout=15.0),
        # Calibration is done and every joint is settled at zero: restore
        # each drive's profile default speed/acceleration for normal use.
        Step("motor", "trajectory_default", tuple(names), cleanup=True),
    ]


def home_robot(names, *, front_flexion_degrees=30.0):
    """Home knees/flexion together, then approved abduction. Never clear faults."""
    groups = (
        ("flk", "frk", "blk", "brk", "flf", "frf", "blf", "brf"),
        ("fla", "fra", "bla", "bra"),
    )
    if set(names) != {name for group in groups for name in group}:
        raise ValueError("home_robot requires the complete standard 12-actuator roster")
    steps = [Step("motor", "idle"), Step("wait_state", state=MotorState.IDLE)]
    for index, group in enumerate(groups):
        if index == 1:
            front = ("flf", "frf")
            steps += [
                Step(
                    "position",
                    names=front,
                    positions=(front_flexion_degrees, front_flexion_degrees),
                ),
                Step(
                    "wait_position",
                    names=front,
                    positions=(front_flexion_degrees, front_flexion_degrees),
                    timeout=15.0,
                ),
                Step("delay", timeout=15.0),
                Step(
                    "wait_operator",
                    "Confirm that the front legs are clear before "
                    "abduction/adduction homing. Confirming allows the motors to move.",
                    timeout=120.0,
                ),
                Step("delay", timeout=15.0),
            ]
        if index == 0:
            steps += [
                Step("motor", "state", group, MotorState.HOMING),
                Step("wait_cycle", names=group, state=MotorState.HOMING, timeout=30.0),
                *arm_steps(group),
            ]
        else:
            for name in group:
                steps += [
                    Step("motor", "state", (name,), MotorState.HOMING),
                    Step("wait_state", names=(name,), state=MotorState.HOMING),
                    Step(
                        "wait_state", names=(name,), state=MotorState.IDLE, timeout=30.0
                    ),
                    *arm_steps((name,)),
                ]
        steps.append(Step("delay", timeout=15.0))
    return steps


def enable_policy_steps(names=(), *, policy_present):
    """One-press RUN sequence: limits, worker, then readiness.

    Profile trap-traj limits are pushed to every drive first, before the
    policy worker is started; a policy already present is never started
    again. Opening the gate is deliberately not a step: the Pi node's
    completion handling opens it only after this sequence finishes,
    re-checking local health, link state and measured positions then.
    """
    steps = [Step("motor", "trajectory_default", tuple(names))]
    if not policy_present:
        steps.append(Step("job_start", "policy"))
    return steps + [Step("wait_policy_ready")]


def prompted_maintenance(names, state):
    """Example: confirm the setup, then approve each axis before it can move.

    State 11 is controller homing; state 4 is motor calibration, not joint-zero
    measurement. Adapt prompts and axis selection to the physical procedure.
    Existing maintenance finishes by requesting closed loop for each axis.
    """
    steps = []
    for step in maintenance(names, state):
        if step.kind == "motor" and step.operation == "state" and step.state == state:
            steps.append(
                Step(
                    "wait_operator",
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

    def __init__(self, dispatch, satisfied, describe_timeout=None):
        self.dispatch, self.satisfied = dispatch, satisfied
        self.describe_timeout = describe_timeout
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
            if step.kind == "delay":
                if now >= self.deadline:
                    self.index += 1
                    self.deadline = None
                    self._finish_if_done()
                return
            if now >= self.deadline:
                detail = self.describe_timeout(step) if self.describe_timeout else None
                raise RuntimeError(
                    detail or f"Script step timed out: {step.kind} {step.operation}"
                )
            if step.kind == "wait_operator":
                if self.prompt is None:
                    self.prompt = {"id": uuid4().hex, "text": step.operation}
                return
            if not step.kind.startswith("wait_") and self.future is None:
                self.future = self.dispatch(step)
            done = (
                self.satisfied(step)
                if step.kind.startswith("wait_")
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
