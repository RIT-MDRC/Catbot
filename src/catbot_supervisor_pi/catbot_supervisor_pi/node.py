"""RPi Supervisor: sole policy-to-Foundation gateway and robot sequencer."""

import json
import math
import signal
import time
from collections.abc import Collection
from concurrent.futures import Future
from functools import partial
from types import SimpleNamespace
from typing import TYPE_CHECKING, Protocol, TypedDict, TypeVar

import rclpy
from catbot_description.protocol import COMMAND_BITS, MotorState
from catbot_supervisor.core import (
    ActionGate,
    Limits,
    Mode,
    is_freshness_reason,
    status_bool,
    status_float,
    status_sequence,
    status_string,
    status_uint32,
)
from catbot_supervisor.health import PiHealth, compute_warning
from catbot_supervisor.heartbeat_recovery import HeartbeatRecovery
from catbot_supervisor.manual import ManualControl
from catbot_supervisor.script_errors import ERROR_FIELDS
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future as RosFuture
from std_msgs.msg import String, UInt64
from std_srvs.srv import Trigger

from catbot_interfaces.msg import (
    ActuatorPositionCommand,
    BodyErrorState,
    BodyKinematicState,
    ClockProbe,
    ClockReply,
    OrinHeartbeat,
    PolicyAction,
    PolicyActionAck,
    SupervisorHealth,
    SupervisorOperatorPrompt,
    SupervisorStatus,
)
from catbot_interfaces.srv import (
    ManualPosition,
    MotorCommand,
    RebootControllers,
    RunScript,
    SupervisorJob,
)
from catbot_supervisor_pi.homing import (
    StateCycle,
    fault_reason,
    readiness_reason,
)
from catbot_supervisor_pi.link_health import AcceptedHeartbeat, LinkHealthStatus
from catbot_supervisor_pi.recovery import recovery_axes
from catbot_supervisor_pi.rpi_configuration import (
    OPERATIONAL_DEFAULTS,
    OperationalSettings,
)
from catbot_supervisor_pi.scripts import ScriptRunner, registry
from catbot_supervisor_pi.step import MotorStep, WaitFaultStopStep, WaitStateStep

if TYPE_CHECKING:
    from rclpy.parameter import Parameter

    from catbot_interfaces.msg import ActuatorErrorState, ActuatorKinematicState
    from catbot_supervisor_pi.link_health import LinkHealthSnapshot
    from catbot_supervisor_pi.step import StepInterface

_T = TypeVar("_T")


class _ParamGetter(Protocol):
    """declare_parameter wrapper returning the declared default's type."""

    def __call__(self, name: str, default: _T) -> _T: ...


class _PolicyEnablePending(TypedDict, total=False):
    """In-progress policy enable state; result is set on completion."""

    previous_session: str
    deadline: float
    done: "RosFuture[None]"
    accepted: bool
    stage: str
    detail: str
    job: "RosFuture[SupervisorJob.Response] | None"
    stage_deadline: float
    result: tuple[bool, str]


MAX_HEADROOM_PERCENT = 100
BOUNDS_PAIR_LENGTH = 2
MAX_MANUAL_CLIENT_ID_LENGTH = 128


class RpiSupervisor(Node):
    def _create_interfaces(self) -> None:
        self.create_service(
            RebootControllers,
            "/rpi/supervisor/reboot_controllers",
            self.reboot_controllers,
            callback_group=ReentrantCallbackGroup(),
        )
        self.jobs = self.create_client(SupervisorJob, "/orin/supervisor/job")
        self.output = self.create_publisher(
            ActuatorPositionCommand, "/body/control/position", 1
        )
        self.moves = self.create_publisher(
            ActuatorPositionCommand, "/body/control/move/position", 1
        )
        self.acks = self.create_publisher(
            PolicyActionAck, "/rpi/supervisor/action_ack", 1
        )
        self.clock_replies = self.create_publisher(
            ClockReply, "/rpi/supervisor/clock_reply", 1
        )
        self.create_subscription(
            ClockProbe, "/orin/supervisor/clock_probe", self.clock_probe, 1
        )
        self.probes = self.create_publisher(UInt64, "/orin/supervisor/probe", 1)
        self.status = self.create_publisher(
            SupervisorStatus,
            "/rpi/supervisor/status",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.runner = ScriptRunner(self)
        self.create_subscription(PolicyAction, "/orin/policy/action", self.action, 1)
        self.create_subscription(
            OrinHeartbeat, "/orin/supervisor/heartbeat", self.heartbeat, 1
        )
        self.create_subscription(
            BodyErrorState,
            "/body/state/error",
            self.body_state,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(
            String, "/body/state/limits", self.manual_limits_update, 1
        )
        self.create_service(
            ManualPosition, "/rpi/supervisor/manual_position", self.manual_position
        )
        self.create_service(RunScript, "/rpi/supervisor/script", self.run_script)
        self.create_subscription(
            BodyKinematicState,
            "/body/state/position",
            self.position_state,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.create_service(RunScript, "/rpi/supervisor/respond", self.respond)
        for name, callback in (
            ("run", self.run),
            ("idle", self.idle),
            ("emergency", self.emergency),
            ("recover", self.recover),
            ("policy_stop", self.policy_stop),
        ):
            self.create_service(
                Trigger,
                "/rpi/supervisor/" + name,
                callback,
                callback_group=ReentrantCallbackGroup() if name == "run" else None,
            )
        self.create_timer(self.settings.tick_period_seconds, self.tick)
        self.probe_timer = self.create_timer(
            self.settings.probe_period_seconds, self.probe
        )
        self.create_timer(self.settings.health_period_seconds, self.sample_health)
        # Boot only disarms. Startup/calibration requires an explicit script request.
        self.script_name = "boot"
        self.runner.start([
            self.settings.apply_timeout(step)
            for step in [
                MotorStep("idle"),
                WaitStateStep(state=MotorState.IDLE),
            ]
        ])

    def _init_state(self, param: _ParamGetter) -> None:
        self.health = PiHealth(
            str(param("network_interface", "eth0")), int(param("foundation_pid", 0))
        )
        self.link_health = LinkHealthStatus(
            heartbeat_age_seconds=self.gate.limits.heartbeat_age,
            health_period_seconds=getattr(self.settings, "health_period_seconds", 1.0),
            min_headroom_percent=self.min_headroom,
            max_temperature_c=self.max_temperature,
        )
        self.body, self.body_at = {}, float("-inf")
        self.positions, self.positions_at = {}, float("-inf")
        self.script_position_at = float("inf")
        self.state_cycle = None
        self.scripts = registry(self.settings)
        self.script_name = ""
        self.script_link_required = False
        self.policy_enable = None
        self.policy_startup_error = ""
        self.remote_stop_at = float("-inf")
        self.emergency_attempt = float("-inf")
        self.hold_healthy = False
        self.recovery_generation = 0
        self.recovery_deadline = None
        self.recovery_clear_at = None
        self.recovery_automatic = False
        self.heartbeat_recovery = HeartbeatRecovery(
            float(param("heartbeat_recovery_seconds", 1.0))
        )
        self.motor = self.create_client(MotorCommand, "/body/control/motor")
        reconnect_timeout = param("controller_reconnect_timeout", 10.0)
        if (
            not isinstance(reconnect_timeout, (int, float))
            or not math.isfinite(reconnect_timeout)
            or reconnect_timeout <= 0
        ):
            raise ValueError("controller_reconnect_timeout must be positive and finite")
        self.reboot_wait = None
        self.reboot_since = {}
        self.reboot_client = self.create_client(
            RebootControllers, "/body/control/reboot_controllers"
        )

    def __init__(self) -> None:
        super().__init__("rpi_supervisor")

        def param(name: str, default: _T) -> _T:
            return self.declare_parameter(
                name,
                default,
                ParameterDescriptor(read_only=name != "manual_drag_timeout"),
            ).value

        self.settings = OperationalSettings(**{
            name: param(name, default) for name, default in OPERATIONAL_DEFAULTS.items()
        })
        self.gate = ActionGate(
            Limits(**{
                name: float(param(name, value))
                for name, value in vars(Limits()).items()
            }),
            blend_steps=round(
                self.settings.policy_enable_blend_seconds
                / self.settings.tick_period_seconds
            ),
            freshness_window=float(param("freshness_latch_seconds", 1.0)),
        )
        self.gate.probe_sequence = time.monotonic_ns()
        self.body_timeout = float(param("body_timeout", 0.5))
        self.manual = ManualControl(
            drag_timeout=float(param("manual_drag_timeout", 0.5)),
            move_timeout=self.settings.manual_move_timeout_seconds,
            position_tolerance=self.settings.position_tolerance_degrees,
            velocity_tolerance=self.settings.velocity_tolerance_degrees_s,
        )
        self.add_on_set_parameters_callback(self.validate_manual_parameters)
        self.manual_seen = {}
        self.manual_limits, self.manual_limits_at = {}, float("-inf")
        self.min_headroom = float(param("min_cpu_headroom_percent", 10.0))
        self.max_temperature = float(param("max_temperature_c", 80.0))
        if (
            not all(
                math.isfinite(v) and v > 0
                for v in (self.body_timeout, self.min_headroom, self.max_temperature)
            )
            or self.min_headroom > MAX_HEADROOM_PERCENT
        ):
            raise ValueError("Invalid Pi health/body limits")
        self.names = tuple(param("actuator_names", [""]))
        if (
            not self.names
            or any(not n for n in self.names)
            or len(set(self.names)) != len(self.names)
        ):
            raise ValueError("Configure the complete unique actuator_names roster")
        self.axis_ids = tuple(param("actuator_axis_ids", list(range(len(self.names)))))
        if (
            len(self.axis_ids) != len(self.names)
            or len(set(self.axis_ids)) != len(self.axis_ids)
            or any(
                type(axis) is not int or not 0 <= axis < (1 << (11 - COMMAND_BITS))
                for axis in self.axis_ids
            )
        ):
            raise ValueError(
                "actuator_axis_ids must be unique CAN axis IDs matching the roster"
            )
        board_axes = tuple(
            param("controller_reboot_axes", [axis & ~1 for axis in self.axis_ids])
        )
        if len(board_axes) != len(self.axis_ids) or any(
            axis not in self.axis_ids for axis in board_axes
        ):
            raise ValueError(
                "controller_reboot_axes must name configured board representatives"
            )
        self.controller_boards = dict(zip(self.axis_ids, board_axes, strict=True))
        self._init_state(param)
        self._create_interfaces()

    def validate_manual_parameters(
        self, parameters: list["Parameter"]
    ) -> SetParametersResult:
        for parameter in parameters:
            if parameter.name == "manual_drag_timeout":
                value = parameter.value
                if (
                    not isinstance(value, (int, float))
                    or not math.isfinite(value)
                    or value <= 0
                ):
                    return SetParametersResult(
                        successful=False,
                        reason="manual_drag_timeout must be positive and finite",
                    )
        return SetParametersResult(successful=True)

    def _apply_manual_limits(self, message: String) -> None:
        limits = json.loads(message.data)
        if set(limits) != set(self.names):
            raise ValueError("actuator limits roster mismatch")
        parsed = {}
        for name, pair in limits.items():
            if not isinstance(pair, list) or len(pair) != BOUNDS_PAIR_LENGTH:
                raise ValueError("invalid actuator bounds")
            lo, hi = map(float, pair)
            if not (math.isfinite(lo) and math.isfinite(hi) and lo < hi):
                raise ValueError("invalid actuator bounds")
            parsed[name] = (lo, hi)
        self.manual_limits, self.manual_limits_at = parsed, time.monotonic()

    def manual_limits_update(self, message: String) -> None:
        try:
            self._apply_manual_limits(message)
        except (ValueError, TypeError, AttributeError):
            self.manual_limits, self.manual_limits_at = {}, float("-inf")

    def _manual_position_checked(
        self, request: ManualPosition.Request, response: ManualPosition.Response
    ) -> None:
        now = time.monotonic()
        if (
            not request.client_id
            or len(request.client_id) > MAX_MANUAL_CLIENT_ID_LENGTH
            or not request.actuator_name
            or request.sequence < 1
        ):
            raise ValueError("Invalid manual command identity")
        key = (request.client_id, request.actuator_name)
        if request.sequence <= self.manual_seen.get(key, 0):
            raise ValueError("Manual command out of order")
        self.manual_seen[key] = request.sequence
        if (
            self.gate.mode not in (Mode.IDLE, Mode.HOLDING, Mode.READY)
            or self.runner.active
        ):
            raise ValueError("manual control unavailable during policy or script")
        reason = self.system_reason(now)
        if reason:
            raise ValueError(reason)
        axis = request.actuator_name
        if (
            axis not in self.names
            or axis not in self.body
            or axis not in self.positions
        ):
            raise ValueError("actuator feedback unavailable")
        reason = fault_reason({axis: self.body[axis]}, (axis,))
        if reason:
            raise ValueError(reason)
        sample = self.positions[axis]
        if now - self.positions_at > self.body_timeout or not sample.valid:
            raise ValueError("actuator feedback stale")
        if self.body[axis].axis_state not in (
            MotorState.IDLE,
            MotorState.CLOSED_LOOP_CONTROL,
        ):
            raise ValueError("actuator busy")
        if (
            now - self.manual_limits_at > self.settings.manual_limits_timeout_seconds
            or axis not in self.manual_limits
        ):
            raise ValueError("actuator limits unavailable")
        if not self.moves.get_subscription_count():
            raise ValueError("Foundation move interface unavailable")
        lo, hi = self.manual_limits[axis]
        self.manual.accept(
            client=request.client_id,
            sequence=request.sequence,
            axis=axis,
            position=request.position_degrees,
            minimum=lo,
            maximum=hi,
            now=now,
            streaming=request.streaming,
        )
        self.moves.publish(
            ActuatorPositionCommand(
                actuator_names=[axis], positions_degrees=[request.position_degrees]
            )
        )
        response.success, response.message = True, "accepted by supervisor"

    def manual_position(
        self, request: ManualPosition.Request, response: ManualPosition.Response
    ) -> ManualPosition.Response:
        try:
            self._manual_position_checked(request, response)
        except (ValueError, TypeError, KeyError) as error:
            response.success, response.message = False, str(error)
        return response

    def body_state(self, message: BodyErrorState) -> None:
        names = [a.actuator_name for a in message.actuators]
        if len(names) != len(set(names)) or set(names) != set(self.names):
            self.enter_emergency("Foundation actuator roster mismatch")
            return
        self.body = {a.actuator_name: a for a in message.actuators}
        self.body_at = time.monotonic()
        if self.state_cycle is not None:
            self.state_cycle.observe(self.body)

    def body_fresh(self, now: float | None = None) -> bool:
        if now is None:
            now = time.monotonic()
        return bool(self.body) and now - self.body_at <= self.body_timeout

    def position_state(self, message: BodyKinematicState) -> None:
        names = [a.actuator_name for a in message.actuators]
        if len(names) != len(set(names)) or set(names) != set(self.names):
            self.positions, self.positions_at = {}, float("-inf")
            return
        self.positions = {a.actuator_name: a for a in message.actuators}
        self.positions_at = time.monotonic()

    def measured_positions(self, now: float | None = None) -> dict[str, float]:
        """Freshest measured joint positions, or raise if unusable."""
        if now is None:
            now = time.monotonic()
        if (
            not self.positions
            or now - self.positions_at > self.body_timeout
            or any(
                name not in self.positions
                or not self.positions[name].valid
                or not math.isfinite(self.positions[name].position_degrees)
                for name in self.names
            )
        ):
            raise ValueError("Measured positions unavailable for enable blend")
        return {name: self.positions[name].position_degrees for name in self.names}

    def homing_fault(self, now: float | None = None) -> str:
        if now is None:
            now = time.monotonic()
        reason = self.link_health.snapshot(now).health_reason
        if reason:
            return reason
        if not self.body_fresh(now):
            return "Homing requires fresh Foundation state"
        return fault_reason(self.body, self.names)

    def local_script(self) -> bool:
        return self.script_name not in (
            "",
            "boot",
            "emergency",
            "shutdown",
            "startup",
            "restart_policy",
        )

    @property
    def actuator_names(self) -> tuple[str, ...]:
        return self.names

    @property
    def gate_reason(self) -> str:
        return self.gate.reason

    def before_dispatch(self, step: "StepInterface", now: float) -> None:
        if self.script_name in ("home_robot", "zero_all") or (
            self.script_name in ("calibrate", "full_calibrate")
            and self.state_cycle is not None
        ):
            reason = self.homing_fault(now)
            if reason:
                raise RuntimeError(reason)

    def gate_check(self, require_action: bool, now: float) -> bool:
        return self.gate.check(now, require_action=require_action)

    def health_reason(self, now: float) -> str:
        return self.link_health.snapshot(now).health_reason

    def link_health_snapshot(self, now: float) -> "LinkHealthSnapshot":
        return self.link_health.snapshot(now)

    def body_axes(self) -> dict[str, "ActuatorErrorState"]:
        return self.body

    def position_axes(self) -> dict[str, "ActuatorKinematicState"]:
        return self.positions

    def position_tolerances(self) -> tuple[float, float]:
        return (
            self.settings.position_tolerance_degrees,
            self.settings.velocity_tolerance_degrees_s,
        )

    def motor_service_ready(self) -> bool:
        return self.motor.service_is_ready()

    def job_service_ready(self) -> bool:
        return self.jobs.service_is_ready()

    def motor_command(
        self,
        names: Collection[str],
        operation: str,
        state: int,
        value: float,
        accel_value: float,
    ) -> "RosFuture[MotorCommand.Response]":
        return self.motor.call_async(
            MotorCommand.Request(
                actuator_names=list(names),
                operation=operation,
                state=state,
                value=value,
                accel_value=accel_value,
            )
        )

    def supervisor_job(
        self, name: str, start: bool, operation: str
    ) -> "RosFuture[SupervisorJob.Response]":
        return self.jobs.call_async(
            SupervisorJob.Request(
                name=name,
                start=start,
                operation=operation,
            )
        )

    def publish_position(
        self,
        names: Collection[str],
        positions: Collection[float],
        armed: bool,
        now: float,
    ) -> Future[SimpleNamespace] | None:
        publisher = self.output if armed else self.moves
        if not publisher.get_subscription_count():
            return None
        self.script_position_at = now
        publisher.publish(
            ActuatorPositionCommand(
                actuator_names=list(names),
                positions_degrees=list(positions),
            )
        )
        future = Future()
        future.set_result(SimpleNamespace(success=True))
        return future

    def begin_state_cycle(self, names: Collection[str], state: int) -> None:
        self.state_cycle = StateCycle(names, state)

    def current_state_cycle(self) -> StateCycle | None:
        return self.state_cycle

    def clock_probe(self, message: ClockProbe) -> None:
        received = self.get_clock().now().to_msg()
        self.clock_replies.publish(
            ClockReply(
                id=message.id,
                origin_stamp=message.stamp,
                received_stamp=received,
                reply_stamp=self.get_clock().now().to_msg(),
            )
        )

    def probe(self) -> None:
        self.probes.publish(UInt64(data=self.gate.probe(time.monotonic())))

    def heartbeat(self, message: OrinHeartbeat) -> None:
        now = time.monotonic()
        if (
            self.script_link_required
            and self.gate.session
            and message.session != self.gate.session
        ):
            self.enter_emergency("Orin session changed during script", now=now)
        self.gate.heartbeat(
            message.session,
            message.sequence,
            message.degraded,
            message.probe_id,
            now,
            reason=message.reason,
        )
        if self.gate.heartbeat_at == now and self.gate.session == message.session:
            self.link_health.record_accepted_heartbeat(
                now,
                AcceptedHeartbeat(
                    action_sequence=status_sequence(message.action_sequence),
                    policy_active=message.policy_active,
                    policy_present=message.policy_present,
                    preflight_passed=message.preflight_passed,
                    policy_ready=message.policy_ready,
                    policy_verified=message.policy_verified,
                    bundle_id=message.bundle_id,
                    load_error=message.load_error,
                ),
            )
        if self.gate.mode == Mode.DEGRADED:
            self.enter_emergency(self.gate.reason, now=now)

    def action(self, message: PolicyAction) -> None:
        forwarded = self.forward_action(message)
        self.acks.publish(
            PolicyActionAck(
                session=message.session,
                sequence=message.sequence,
                forwarded=bool(forwarded),
            )
        )

    def _activate_from_startup_hold(
        self, command: ActuatorPositionCommand, message: PolicyAction, now: float
    ) -> bool:
        for name, target in zip(
            command.actuator_names, command.positions_degrees, strict=False
        ):
            if (
                abs(target - self.positions[name].position_degrees)
                > self.settings.position_tolerance_degrees
            ):
                self.fail_policy_enable(
                    f"Startup hold differs from measured angle: {name}", now
                )
                return False
        if self.gate.action_sequence != message.sequence or self.gate.action_at != now:
            return False
        self.gate.mode = Mode.READY
        try:
            self.gate.start(now)
        except ValueError as error:
            self.fail_policy_enable(str(error), now)
            return False
        return True

    def forward_action(self, message: PolicyAction) -> bool | None:
        now = time.monotonic()
        command = message.command
        enabling = self.policy_enable
        if enabling is not None and now >= enabling["stage_deadline"]:
            self.fail_policy_enable(self._enable_timeout_reason(enabling), now)
            return False
        link_health_snapshot = self.link_health.snapshot(now)
        activate = bool(
            enabling is not None
            and enabling["accepted"]
            and message.session != enabling["previous_session"]
            and message.session == self.gate.session
            and message.startup_hold
            and link_health_snapshot.last_accepted_orin_policy_ready
            and link_health_snapshot.last_accepted_orin_policy_verified
        )
        if set(command.actuator_names) != set(self.names):
            if self.gate.mode in (Mode.READY, Mode.RUNNING):
                self.enter_emergency("Policy actuator roster mismatch", now=now)
            return None
        accepted = self.gate.action(
            message.session,
            message.sequence,
            message.stamp.sec + message.stamp.nanosec * 1e-9,
            self.get_clock().now().nanoseconds * 1e-9,
            now,
            list(command.actuator_names),
            list(command.positions_degrees),
        )
        if self.gate.mode == Mode.DEGRADED:
            self.enter_emergency(self.gate.reason, now=now)
        elif accepted or activate:
            # Check local health/body again at the final publication boundary.
            reason = self.local_reason(now)
            if reason:
                self.enter_local_emergency(reason, now)
            else:
                if activate and not self._activate_from_startup_hold(
                    command, message, now
                ):
                    return False
                self.output.publish(command)
                if activate:
                    self.finish_policy_enable(
                        True, "running from measured hardware pose"
                    )
                return True
        return False

    def system_reason(self, now: float | None = None) -> str:
        if now is None:
            now = time.monotonic()
        reason = self.link_health.snapshot(now).health_reason
        if reason:
            return reason
        if not self.body_fresh(now):
            return "Foundation state stream stale"
        return ""

    def local_reason(self, now: float | None = None) -> str:
        if now is None:
            now = time.monotonic()
        reason = self.system_reason(now)
        if reason:
            return reason
        reason = fault_reason(self.body, self.names)
        if reason:
            return reason
        reason = readiness_reason(self.body)
        if reason:
            return reason
        if now - self.positions_at > self.body_timeout:
            return "Measured actuator angle stream stale"
        for name in self.names:
            position = self.positions.get(name)
            if (
                position is None
                or not position.valid
                or not math.isfinite(position.position_degrees)
            ):
                return f"Invalid measured actuator angle: {name}"
        return ""

    def enter_local_emergency(self, reason: str, now: float | None = None) -> None:
        if now is None:
            now = time.monotonic()
        self.enter_emergency(reason, hold_healthy=not self.system_reason(now), now=now)

    def emergency_steps(self) -> list["StepInterface"]:
        if self.hold_healthy:
            return [
                self.settings.apply_timeout(step)
                for step in [MotorStep("fault_stop"), WaitFaultStopStep()]
            ]
        return self.scripts["emergency"].build(self.names)

    def emergency_stopped(self, now: float | None = None) -> bool:
        if now is None:
            now = time.monotonic()
        step = (
            WaitFaultStopStep()
            if self.hold_healthy
            else WaitStateStep(state=MotorState.IDLE)
        )
        return step.satisfied(self, now)

    def _auto_recover_heartbeat(self, now: float) -> None:
        if self.heartbeat_recovery.kind is None:
            return
        faulted = any(
            getattr(axis, field)
            for axis in self.body.values()
            for field in ERROR_FIELDS
        )
        healthy = (
            self.gate.mode == Mode.EMERGENCY
            and not self.runner.active
            and self.recovery_deadline is None
            and not self.system_reason(now)
            and not fault_reason(self.body, self.names)
            and 0 <= now - self.positions_at <= self.body_timeout
            and set(self.positions) == set(self.names)
            and all(position.valid for position in self.positions.values())
            and self.emergency_stopped(now)
            and self.reboot_wait is None
            and self.motor.service_is_ready()
        )
        if self.heartbeat_recovery.kind == "orin":
            healthy = healthy and self.gate.check(now, require_action=False)
        if self.heartbeat_recovery.ready(now, healthy, faulted):
            self.recovery_automatic = True
            self.recovery_generation += 1
            self.recovery_deadline = now + self.settings.recovery_timeout_seconds
            self.get_logger().info(
                "Heartbeat stable; automatically recovering to idle. Policy motion "
                "remains disabled."
            )
            self._recover_foundation(self.recovery_generation, now)

    def sample_health(self) -> None:
        now = time.monotonic()
        health_sample = self.health.sample(now)
        self.link_health.record_health_sample(health_sample)
        warning = compute_warning(health_sample, self.min_headroom)
        if warning and (
            not getattr(self, "last_compute_warning", "")
            or now - getattr(self, "compute_warning_at", float("-inf"))
            >= self.settings.compute_warning_interval_seconds
        ):
            self.get_logger().warning(warning)
            self.compute_warning_at = now
        self.last_compute_warning = warning

    def enter_emergency(
        self, reason: str, *, hold_healthy: bool = False, now: float | None = None
    ) -> None:
        if now is None:
            now = time.monotonic()
        if reason in (
            "waiting for first Orin heartbeat",
            "waiting for first Orin probe echo",
        ):
            # The gate produces these while a peer stream has never
            # been seen (indefinitely in BOOT/IDLE, bounded by the boot
            # grace elsewhere). Forwarding is blocked; no previously
            # observed stream was lost.
            return
        if is_freshness_reason(reason) and not self.gate.freshness_latch.due(
            reason, now
        ):
            # Gate checks already block forwarding. All paths into emergency,
            # including timer/script checks, must honor the configured window.
            return
        if self.policy_enable is not None:
            self.finish_policy_enable(False, reason)
        self.manual.targets.clear()
        self.recovery_generation += 1
        self.recovery_deadline = None
        self.recovery_clear_at = None
        self.recovery_automatic = False
        self.heartbeat_recovery.start(reason)
        # Record degraded verdict before the immediate transition to emergency.
        self.get_logger().error(f"Emergency: {reason}")
        # A subsequent actuator fault cannot weaken an all-axis e-stop.
        self.hold_healthy = hold_healthy and (
            self.gate.mode != Mode.EMERGENCY or self.hold_healthy
        )
        self.gate.emergency(reason)
        self.script_link_required = False
        self.script_name = "emergency"
        self.runner.start(self.emergency_steps())
        self.emergency_attempt = now
        # Remote failure cannot delay local IDLE. Both requests are asynchronous.
        self.stop_policy(now)

    def stop_policy(self, now: float | None = None) -> None:
        if now is None:
            now = time.monotonic()
        if self.jobs.service_is_ready():
            self.remote_stop_at = now
            self.jobs.call_async(SupervisorJob.Request(name="policy", start=False))

    def missing_controller_axes(self, now: float | None = None) -> list[int]:
        if now is None:
            now = time.monotonic()
        online = (
            {
                axis.axis_id
                for axis in self.body.values()
                if axis.heartbeat_available
                and axis.heartbeat_monotonic_seconds
                > self.reboot_since.get(axis.axis_id, -1)
            }
            if self.body_fresh(now)
            else set()
        )
        return sorted(set(self.axis_ids) - online)

    async def reboot_controllers(
        self,
        request: RebootControllers.Request,
        response: RebootControllers.Response,
    ) -> RebootControllers.Response:
        now = time.monotonic()
        names = set(request.actuator_names)
        if bool(names) == request.all_controllers or not names.issubset(self.names):
            response.message = "Select known actuator names or all_controllers"
            return response
        operator_stop = (
            self.gate.mode == Mode.EMERGENCY
            and self.gate.reason == "operator emergency"
        )
        disarmed = (
            self.gate.mode == Mode.IDLE
            and not self.runner.active
            and self.emergency_stopped(now)
        )
        if (
            not (operator_stop or disarmed)
            or self.reboot_wait
            or self.recovery_deadline is not None
        ):
            response.message = (
                "Requires disarmed or operator emergency with no "
                "recovery or reboot in progress"
            )
            return response
        timeout = self.get_parameter("controller_reconnect_timeout").value
        if (
            not math.isfinite(timeout)
            or timeout <= 0
            or not self.reboot_client.service_is_ready()
        ):
            response.message = "Invalid reconnect timeout or Foundation unavailable"
            return response
        if disarmed:
            self.enter_emergency("operator emergency", now=now)
        done = RosFuture()
        try:
            future = self.reboot_client.call_async(request)
            self.reboot_wait = (now + timeout, future, done, response)
            await done
        finally:
            self.reboot_wait = None
        return response

    def update_reboot(self, now: float) -> None:
        if self.reboot_wait is None:
            return
        deadline, future, done, response = self.reboot_wait
        if done.done():
            return
        if future.done():
            if future.exception() is not None:
                response.message = str(future.exception())
                done.set_result(None)
                return
            result = future.result()
            if result is None:
                response.message = "Foundation reboot returned no result"
                done.set_result(None)
                return
            if not response.sent_boards:
                response.sent_boards = list(result.sent_boards)
                for board in response.sent_boards:
                    self.reboot_since.update({
                        axis: now
                        for axis, representative in self.controller_boards.items()
                        if representative == board
                    })
            missing = set(self.missing_controller_axes(now))
            response.reconnected_boards = [
                board
                for board in response.sent_boards
                if not {
                    axis
                    for axis, representative in self.controller_boards.items()
                    if representative == board
                }
                & missing
            ]
            if len(response.reconnected_boards) == len(response.sent_boards):
                response.success = result.success
                response.message = result.message + "; heartbeat monitoring complete"
                done.set_result(None)
                return
        if now >= deadline:
            response.message = (
                "Timed out waiting for Foundation or controller heartbeats"
            )
            done.set_result(None)

    def _publish_status(self, now: float) -> None:
        self._auto_recover_heartbeat(now)
        prompt = self.runner.prompt
        link_health_snapshot = self.link_health.snapshot(now)
        health = link_health_snapshot.health_sample
        orin_fresh = link_health_snapshot.orin_fresh
        health_errors = health.get("errors", []) if health is not None else []
        if not isinstance(health_errors, (list, tuple)):
            health_errors = []

        health_message = SupervisorHealth(
            available=status_bool(health is not None),
            # Retain the last sample time even once stale, so consumers
            # can see how old the unavailable health verdict is.
            sample_monotonic_seconds=status_float(
                link_health_snapshot.health_sample_monotonic_seconds
            ),
            cpu_count=status_uint32(
                health.get("cpu_count", 0) if health is not None else 0
            ),
            interface=status_string(
                health.get("interface", "") if health is not None else ""
            ),
            interface_state=status_string(
                health.get("interface_state", "") if health is not None else ""
            ),
            temperature_available=status_bool(
                health is not None and health.get("temperature_c") is not None
            ),
            temperature_c=status_float(health.get("temperature_c", 0.0))
            if health is not None and health.get("temperature_c") is not None
            else 0.0,
            system_cpu_headroom_available=status_bool(
                health is not None
                and health.get("system_cpu_headroom_percent") is not None
            ),
            system_cpu_headroom_percent=status_float(
                health.get("system_cpu_headroom_percent", 0.0)
            )
            if health is not None
            and health.get("system_cpu_headroom_percent") is not None
            else 0.0,
            foundation_cpu_available=status_bool(
                health is not None
                and health.get("foundation_cpu_percent_one_core") is not None
            ),
            foundation_cpu_percent_one_core=status_float(
                health.get("foundation_cpu_percent_one_core", 0.0)
            )
            if health is not None
            and health.get("foundation_cpu_percent_one_core") is not None
            else 0.0,
            policy_only_baseline_percent_one_core=status_float(
                health.get("policy_only_baseline_percent_one_core", 0.0)
            )
            if health is not None
            else 0.0,
            baseline_source=status_string(
                health.get("baseline_source", "") if health is not None else ""
            ),
            foundation_pid=status_uint32(
                health.get("foundation_pid", 0) if health is not None else 0
            ),
            errors=[status_string(error) for error in health_errors],
        )
        hardware_reason = self.local_reason(now)
        self.status.publish(
            SupervisorStatus(
                stamp=self.get_clock().now().to_msg(),
                mode=status_string(self.gate.mode.value),
                reason=status_string(self.gate.reason),
                stop_behavior=status_string(
                    "hold_healthy" if self.hold_healthy else "idle_all"
                ),
                script=status_string(self.script_name),
                script_step=status_uint32(self.runner.index),
                script_error=status_string(self.runner.error),
                actuator_positions=list(self.positions.values()),
                hardware_ready=not bool(hardware_reason),
                hardware_readiness_reason=hardware_reason,
                policy_startup_error=status_string(self.policy_startup_error),
                operator_prompt=SupervisorOperatorPrompt(
                    id=status_string("" if prompt is None else prompt.get("id", "")),
                    text=status_string(
                        "" if prompt is None else prompt.get("text", "")
                    ),
                ),
                available_scripts=[
                    status_string(name)
                    for name in sorted(
                        name for name in self.scripts if name != "emergency"
                    )
                ],
                session=status_string(self.gate.session),
                action_sequence=status_sequence(self.gate.action_sequence),
                heartbeat_sequence=status_sequence(self.gate.heartbeat_sequence),
                # Mask last-known Orin state once the heartbeat ages
                # out; stored values stay for recovery diagnostics.
                orin_action_sequence=status_sequence(
                    link_health_snapshot.orin_action_sequence
                ),
                orin_policy_active=status_bool(link_health_snapshot.orin_policy_active),
                orin_preflight_passed=status_bool(
                    link_health_snapshot.orin_preflight_passed
                ),
                orin_policy_ready=status_bool(link_health_snapshot.orin_policy_ready),
                orin_policy_verified=status_bool(
                    link_health_snapshot.orin_policy_verified
                ),
                orin_bundle_id=status_string(link_health_snapshot.orin_bundle_id),
                rtt_available=status_bool(orin_fresh and self.gate.rtt is not None),
                rtt_ms=status_float(
                    0.0 if self.gate.rtt is None else self.gate.rtt * 1000
                ),
                jitter_ms=status_float(self.gate.jitter * 1000),
                missing_controller_heartbeat_axes=self.missing_controller_axes(now),
                health=health_message,
            )
        )

    def _finish_script(self, now: float) -> None:
        name, self.script_name = self.script_name, ""
        if name == "boot":
            self.gate.mode = Mode.IDLE
        elif name == "shutdown":
            self.gate.mode = Mode.SHUTDOWN
            self.gate.reason = "shutdown complete"
        elif (
            name not in ("startup", "restart_policy", "emergency")
            and not self.script_link_required
        ):
            reason = self.local_reason(now)
            if reason:
                self.enter_local_emergency(reason, now)
            else:
                self.gate.mode = Mode.HOLDING
                self.gate.reason = (
                    f"{name} complete; local hold, policy forwarding disabled"
                )
        elif name != "emergency":
            reason = self.local_reason(now)
            if reason:
                self.enter_local_emergency(reason, now)
            elif not self.gate.check(now):
                self.enter_emergency(self.gate.reason, now=now)
            else:
                self.gate.mode = Mode.READY

    def _tick_runner(self, now: float) -> None:
        self.runner.tick(now)
        if self.runner.error:
            if self.gate.mode != Mode.EMERGENCY:
                if not self.system_reason(now) and fault_reason(self.body, self.names):
                    self.enter_local_emergency(self.runner.error, now)
                else:
                    self.enter_emergency(self.runner.error, now=now)
            elif now - self.emergency_attempt >= self.settings.emergency_retry_seconds:
                self.emergency_attempt = now
                self.runner.start(self.emergency_steps())
        elif not self.runner.active and self.script_name:
            self._finish_script(now)

    def _tick_manual_and_homing(self, now: float) -> None:
        self.manual.drag_timeout = float(
            self.get_parameter("manual_drag_timeout").value
        )
        manual_feedback = {
            name: (
                p.valid and now - self.positions_at <= self.body_timeout,
                p.position_degrees,
                p.velocity_degrees_per_second,
            )
            for name, p in self.positions.items()
        }
        for name in self.manual.tick(now, manual_feedback):
            self.get_logger().warning(f"Manual move timed out: {name}")
        self.update_policy_enable(now)
        self.update_reboot(now)
        self._advance_recovery(now)
        if self.recovery_deadline is not None and now >= self.recovery_deadline:
            self.enter_emergency(
                "Foundation recovery timed out",
                hold_healthy=self.hold_healthy,
                now=now,
            )
        if self.gate.mode == Mode.EMERGENCY and self.hold_healthy:
            reason = self.system_reason(now)
            if reason:
                self.enter_emergency(reason, now=now)
        if (
            self.runner.active
            and (
                self.script_name in ("home_robot", "zero_all")
                or (
                    self.script_name in ("calibrate", "full_calibrate")
                    and self.state_cycle is not None
                )
            )
        ) or self.gate.mode == Mode.HOLDING:
            reason = self.homing_fault(now)
            if not reason and self.gate.mode == Mode.HOLDING:
                reason = self.local_reason(now)
            if reason:
                self.enter_local_emergency(reason, now)

    def _tick_gate_safety(self, now: float) -> None:
        if self.gate.mode in (Mode.READY, Mode.RUNNING):
            reason = self.local_reason(now)
            if reason:
                self.enter_local_emergency(reason, now)
            elif not self.gate.check(now):
                self.enter_emergency(self.gate.reason, now=now)
        elif self.runner.active and self.script_link_required:
            link_ok = self.gate.check(now, require_action=False)
            waiting = self.gate.last_rejection.startswith("waiting for first")
            if (not link_ok and not waiting) or not self.body_fresh(now):
                self.enter_emergency(
                    "Link or Foundation lost during script: " + self.gate.reason,
                    now=now,
                )
        elif (
            self.gate.mode == Mode.EMERGENCY
            and not self.runner.active
            and now - self.emergency_attempt >= self.settings.emergency_retry_seconds
        ) and not self.emergency_stopped(now):
            self.emergency_attempt = now
            self.script_name = "emergency"
            self.runner.start(self.emergency_steps())

    def tick(self) -> None:
        now = time.monotonic()
        self._tick_manual_and_homing(now)
        if self.runner.active and self.local_script():
            reason = self.link_health.snapshot(now).health_reason
            if reason or not self.body_fresh(now):
                self.enter_emergency(reason or "Foundation state stream stale", now=now)
        if (
            self.gate.mode == Mode.EMERGENCY
            and now - self.remote_stop_at >= self.settings.remote_stop_retry_seconds
        ):
            self.stop_policy(now)
        if self.runner.active and self.script_link_required:
            reason = self.link_health.snapshot(now).health_reason
            if reason:
                self.enter_emergency(reason, now=now)
        self._tick_gate_safety(now)
        self._tick_runner(now)
        self._publish_status(now)

    def respond(
        self, request: RunScript.Request, response: RunScript.Response
    ) -> RunScript.Response:
        try:
            self.runner.respond(request.name, time.monotonic())
            response.success, response.message = True, "operator confirmation accepted"
        except ValueError as error:
            response.success, response.message = False, str(error)
        return response

    def _validate_script_request(self, request: RunScript.Request) -> None:
        if self.policy_enable is not None:
            raise ValueError("Policy enable is in progress")
        if self.manual.active() and request.name != "shutdown":
            raise ValueError("Manual movement active; wait until settled")
        if request.name not in self.scripts or request.name == "emergency":
            raise ValueError("Unknown script; emergency uses its dedicated service")
        if request.name == "startup" and self.gate.mode != Mode.IDLE:
            raise ValueError("Startup requires idle mode")

    def _run_script_checked(
        self, request: RunScript.Request, response: RunScript.Response, now: float
    ) -> None:
        self._validate_script_request(request)
        steps = self.scripts[request.name].build(self.names)
        if request.name in ("home_robot", "zero_all"):
            reason = self.homing_fault(now)
            if reason:
                raise ValueError(reason)
        if request.name in {f"zero_{axis}" for axis in self.names}:
            reason = self.local_reason(now)
            if reason:
                raise ValueError(reason)
            if not all(
                self.body[name].axis_state == MotorState.CLOSED_LOOP_CONTROL
                for name in self.names
            ):
                raise ValueError("Zero position requires all axes in closed loop")
        if request.name == "shutdown":
            self.gate.mode = Mode.SHUTDOWN
            self.gate.reason = "shutdown requested"
        else:
            if self.runner.active or self.gate.mode not in (
                Mode.IDLE,
                Mode.READY,
                Mode.HOLDING,
            ):
                raise ValueError(
                    "Scripts require idle, ready or holding mode and no active script"
                )
            self.gate.mode = Mode.BOOT
        self.state_cycle = None
        self.runner.start(steps)
        self.script_link_required = False
        self.script_name = request.name
        response.success, response.message = (
            True,
            "accepted; inspect /rpi/supervisor/status for completion",
        )

    def run_script(
        self, request: RunScript.Request, response: RunScript.Response
    ) -> RunScript.Response:
        now = time.monotonic()
        try:
            self._run_script_checked(request, response, now)
        except (ValueError, KeyError) as error:
            response.success, response.message = False, str(error)
        return response

    def finish_policy_enable(self, success: bool, reason: str) -> None:
        pending, self.policy_enable = self.policy_enable, None
        self.policy_startup_error = "" if success else reason
        if not success:
            self.get_logger().error("Policy enable failed: " + reason)
            if self.gate.mode not in (Mode.EMERGENCY, Mode.SHUTDOWN):
                self.gate.mode = Mode.HOLDING
                self.gate.reason = (
                    "policy enable failed; forwarding closed, holding locally"
                )
        if pending is not None:
            pending["result"] = (success, reason)
            pending["done"].set_result(None)

    def fail_policy_enable(self, reason: str, now: float | None = None) -> None:
        if now is None:
            now = time.monotonic()
        self.finish_policy_enable(False, reason)
        self.stop_policy(now)

    # Local freshness reasons that a cold start can legitimately still
    # be converging through. During the link stage these
    # are waited out inside the stage budget instead of failing the
    # enable on one stale sample; hard faults (axis faults, disarmed
    # axes, health limits) still fail immediately in every stage.
    _TRANSIENT_LOCAL_REASONS = (
        "Pi health not sampled",
        "Pi health sample stale",
        "Foundation state stream stale",
        "Foundation requires the complete actuator state roster",
        "Foundation actuator heartbeat unavailable:",
        "Measured actuator angle stream stale",
        "waiting for fresh valid encoder/position feedback",
    )

    def _transient_local_reason(self, reason: str) -> bool:
        return any(marker in reason for marker in self._TRANSIENT_LOCAL_REASONS)

    def _enable_stage_budget(self, stage: str) -> float:
        return {
            "link": self.settings.policy_link_timeout_seconds,
            "job": self.settings.policy_job_timeout_seconds,
        }.get(stage, self.settings.policy_startup_timeout_seconds)

    def _advance_enable_stage(
        self, pending: _PolicyEnablePending, now: float, stage: str
    ) -> None:
        pending["stage"] = stage
        pending["detail"] = ""
        pending["stage_deadline"] = min(
            pending["deadline"], now + self._enable_stage_budget(stage)
        )

    def _link_wait_reason(self, now: float) -> str:
        """Why the Orin link has not converged yet, or "" when it has.

        Mirrors the startup script's wait_preflight (fresh heartbeat
        plus preflight passed), extended with the gate's full link
        check and service readiness so a cold boot waits bounded
        instead of failing the first enable.
        """
        if not self.gate.check(now, require_action=False):
            return self.gate.last_rejection or self.gate.reason
        if not self.link_health.snapshot(now).orin_preflight_passed:
            detail = self.gate.orin_degraded_reason
            return "waiting for Orin preflight to pass" + (
                f": {detail}" if detail else ""
            )
        if not self.jobs.service_is_ready():
            return "waiting for Orin job service"
        return ""

    def _enable_timeout_reason(self, pending: _PolicyEnablePending) -> str:
        stage = pending["stage"]
        detail = pending.get("detail") or self.gate.last_rejection
        waiting = {
            "link": "waiting for Orin link convergence",
            "job": "waiting for Orin policy restart to be accepted",
            "hold": "waiting for fresh measured-pose action",
        }[stage]
        return f"Policy enable timed out in {stage} stage {waiting}: {detail}"

    def update_policy_enable(self, now: float) -> None:
        pending = self.policy_enable
        if pending is None:
            return
        try:
            self._update_policy_enable(pending, now)
        except Exception as error:
            # No enable-path failure may escape the tick timer and
            # strand the pending enable: every dispatch/result error
            # resolves the enable with the reason surfaced in status.
            # KeyboardInterrupt/SystemExit are BaseException and still
            # propagate.
            if self.policy_enable is pending:
                self.fail_policy_enable(f"{type(error).__name__}: {error}", now)

    def _advance_enable_stages(self, pending: _PolicyEnablePending, now: float) -> bool:
        for _ in range(4):
            if self.policy_enable is not pending:
                return False
            stage = pending["stage"]
            if stage == "link":
                detail = self._link_wait_reason(now)
                if detail:
                    pending["detail"] = detail
                    break
                self._advance_enable_stage(pending, now, "job")
                pending["job"] = self.jobs.call_async(
                    SupervisorJob.Request(name="policy", operation="restart")
                )
                continue
            if stage == "job":
                job = pending.get("job")
                if pending["accepted"] or job is None or not job.done():
                    break
                result = job.result()
                if result is None or not result.success:
                    self.fail_policy_enable(
                        getattr(result, "message", "Orin policy start failed"), now
                    )
                    return False
                pending["accepted"] = True
                self._advance_enable_stage(pending, now, "hold")
                continue
            break  # hold: forward_action finishes the enable
        return True

    def _update_policy_enable(self, pending: _PolicyEnablePending, now: float) -> None:
        reason = self.local_reason(now)
        if reason and not (
            pending["stage"] == "link" and self._transient_local_reason(reason)
        ):
            self.fail_policy_enable(reason, now)
            return
        if reason:
            # Wait out the transient freshness reason inside the
            # current stage budget; do not advance stages on stale
            # local state.
            pending["detail"] = reason
            if now >= pending["stage_deadline"]:
                self.fail_policy_enable(self._enable_timeout_reason(pending), now)
            return
        link_health_snapshot = self.link_health.snapshot(now)
        if (
            self.gate.session != pending["previous_session"]
            and link_health_snapshot.orin_fresh
            and not link_health_snapshot.orin_policy_ready
            and link_health_snapshot.orin_load_error
            and link_health_snapshot.orin_load_error
            not in ("loading", "waiting for provider contract")
        ):
            self.fail_policy_enable(link_health_snapshot.orin_load_error, now)
            return
        # Expired work cannot acquire a fresh budget by advancing stages.
        if now >= pending["stage_deadline"]:
            self.fail_policy_enable(self._enable_timeout_reason(pending), now)
            return
        if not self._advance_enable_stages(pending, now):
            return
        if self.policy_enable is pending and now >= pending["stage_deadline"]:
            self.fail_policy_enable(self._enable_timeout_reason(pending), now)

    def _validate_policy_enable(self, now: float) -> str:
        if self.manual.active() or self.runner.active:
            raise ValueError("Manual movement or script active; wait until complete")
        if self.gate.mode not in (Mode.IDLE, Mode.READY, Mode.HOLDING):
            raise ValueError("Policy enable requires idle, ready or holding mode")
        reason = self.local_reason(now)
        if reason and not self._transient_local_reason(reason):
            raise ValueError(reason)
        return reason

    def _begin_policy_enable(self, now: float) -> _PolicyEnablePending:
        reason = self._validate_policy_enable(now)
        # Service readiness and link convergence are waited out in
        # the bounded link stage, not rejected here: on a cold boot
        # the Orin chain legitimately lags the Pi supervisor.
        pending: _PolicyEnablePending = {
            "previous_session": self.gate.session,
            "deadline": now + self.settings.policy_startup_timeout_seconds,
            "done": RosFuture(),
            "accepted": False,
            "stage": "link",
            "detail": reason,
            "job": None,
        }
        pending["stage_deadline"] = min(
            pending["deadline"],
            now + self._enable_stage_budget("link"),
        )
        # BOOT is a closed gate which explicitly permits session replacement.
        self.gate.mode = Mode.BOOT
        self.script_link_required = False
        self.gate.reason = "preparing policy enable; forwarding disabled"
        # Startup order: roll the policy worker, then the gate opens
        # on the measured-pose hold. The link stage waits bounded for
        # Orin convergence before that; the worker restart is
        # dispatched from update_policy_enable once the link has
        # converged. Speed/acceleration are not touched here, so
        # operator tuning stays in effect for the policy run.
        self.policy_startup_error = ""
        self.policy_enable = pending
        return pending

    async def run(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        if self.policy_enable is not None:
            response.success, response.message = (
                False,
                "Policy enable is already in progress",
            )
            return response
        now = time.monotonic()
        was_boot = self.gate.mode is Mode.BOOT
        try:
            pending = self._begin_policy_enable(now)
        except Exception as error:
            message = (
                str(error)
                if isinstance(error, ValueError)
                else f"{type(error).__name__}: {error}"
            )
            self.policy_startup_error = message
            self.get_logger().error("Policy enable rejected: " + message)
            if (
                not was_boot
                and self.gate.mode is Mode.BOOT
                and self.policy_enable is None
            ):
                self.gate.mode = Mode.HOLDING
                self.gate.reason = (
                    "policy enable failed; forwarding closed, holding locally"
                )
            response.success, response.message = False, message
            return response
        await pending["done"]
        response.success, response.message = pending["result"]
        return response

    def policy_stop(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        if self.policy_enable is not None:
            self.finish_policy_enable(False, "Policy enable cancelled by operator stop")
        # Close forwarding before the asynchronous stop request. Keep local hold.
        if self.gate.mode in (Mode.READY, Mode.RUNNING):
            self.gate.mode = Mode.HOLDING
            self.gate.reason = "policy stop requested; holding locally"
        if not self.jobs.service_is_ready():
            response.success, response.message = (
                False,
                "Orin job service unavailable; forwarding closed",
            )
        else:
            self.stop_policy()
            response.success, response.message = (
                True,
                "policy stop requested; inspect Orin status",
            )
        return response

    def idle(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        if self.policy_enable is not None:
            self.fail_policy_enable("Policy enable cancelled by operator idle")
            response.success, response.message = (
                True,
                "pending policy enable cancelled; holding",
            )
            return response
        if self.gate.mode != Mode.RUNNING:
            response.success, response.message = (
                False,
                "Idle requires running; emergency or shutdown disarms",
            )
        else:
            self.gate.mode = Mode.READY
            response.success, response.message = True, "ready; holding last target"
        return response

    def emergency(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        self.enter_emergency("operator emergency")
        response.success, response.message = True, "emergency latched"
        return response

    def _advance_recovery(self, now: float | None = None) -> None:
        if now is None:
            now = time.monotonic()
        if self.recovery_clear_at is None:
            return
        if (
            self.body_fresh(now)
            and self.body_at > self.recovery_clear_at
            and (not self.hold_healthy or not fault_reason(self.body, self.names))
        ):
            self.recovery_clear_at = None
            self._recover_foundation(self.recovery_generation, now)

    def _complete_recovery_checked(
        self,
        generation: int,
        completed_at: float,
        result_future: "RosFuture[MotorCommand.Response]",
    ) -> None:
        result = result_future.result()
        if result is None or not result.success:
            raise RuntimeError(getattr(result, "message", "Foundation recovery failed"))
        if (
            self.gate.mode != Mode.EMERGENCY
            or self.runner.active
            or self.reboot_wait is not None
            or not self.emergency_stopped(completed_at)
            or (
                (self.hold_healthy or self.recovery_automatic)
                and bool(fault_reason(self.body, self.names))
            )
        ):
            raise RuntimeError("Recovery lost stopped, fault-free feedback")
        self.recovery_deadline = None
        self.gate.recover()
        self.recovery_automatic = False
        self.hold_healthy = False

    def _on_recovery_complete(
        self, generation: int, result_future: "RosFuture[MotorCommand.Response]"
    ) -> None:
        completed_at = time.monotonic()
        if generation != self.recovery_generation:
            return
        try:
            self._complete_recovery_checked(generation, completed_at, result_future)
        except (OSError, RuntimeError, ValueError) as error:
            self.enter_emergency(
                str(error), hold_healthy=self.hold_healthy, now=completed_at
            )

    def _recover_foundation(self, generation: int, now: float | None = None) -> None:
        if now is None:
            now = time.monotonic()
        if generation != self.recovery_generation:
            return
        if not self.emergency_stopped(now):
            self.enter_emergency("Recovery lost confirmed stopped axes", now=now)
            return
        future = self.motor.call_async(MotorCommand.Request(operation="recover"))
        future.add_done_callback(partial(self._on_recovery_complete, generation))

    def _clear_recovery_checked(
        self, generation: int, result_future: "RosFuture[MotorCommand.Response]"
    ) -> None:
        result = result_future.result()
        if result is None or not result.success:
            raise RuntimeError(getattr(result, "message", "Motor fault clear failed"))
        self.recovery_clear_at = time.monotonic()

    def _on_recovery_cleared(
        self, generation: int, result_future: "RosFuture[MotorCommand.Response]"
    ) -> None:
        if generation != self.recovery_generation:
            return
        try:
            self._clear_recovery_checked(generation, result_future)
        except (OSError, RuntimeError, ValueError) as error:
            self.enter_emergency(str(error), hold_healthy=self.hold_healthy)

    def _recover_checked(
        self, request: Trigger.Request, response: Trigger.Response, now: float
    ) -> None:
        if (
            self.gate.mode != Mode.EMERGENCY
            or self.runner.active
            or self.reboot_wait is not None
            or self.recovery_deadline is not None
            or not self.emergency_stopped(now)
        ):
            raise ValueError(
                "Recovery requires confirmed stopped axes and no pending recovery"
            )
        self.recovery_automatic = False
        selected = recovery_axes(self.body, self.names)
        if not self.motor.service_is_ready():
            raise ValueError("Foundation motor service unavailable")
        self.recovery_generation += 1
        generation = self.recovery_generation
        self.recovery_deadline = now + self.settings.recovery_timeout_seconds
        if selected:
            future = self.motor.call_async(
                MotorCommand.Request(
                    operation="clear_errors", actuator_names=list(selected)
                )
            )

            future.add_done_callback(partial(self._on_recovery_cleared, generation))
        else:
            self._recover_foundation(generation, now)
        response.success, response.message = (
            True,
            "recovery requested; clearing all motor errors; wait for idle status",
        )

    def recover(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        now = time.monotonic()
        try:
            self._recover_checked(request, response, now)
        except (OSError, RuntimeError, ValueError) as error:
            response.success, response.message = False, str(error)
        return response


def _shutdown_node(node: RpiSupervisor) -> None:
    try:
        if rclpy.ok():
            node.enter_emergency("RPi Supervisor exiting")
            deadline = time.monotonic() + node.settings.shutdown_timeout_seconds
            while rclpy.ok() and node.runner.active and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=node.settings.tick_period_seconds)
    except ExternalShutdownException:
        pass
    finally:
        node.destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    handlers = {
        sig: signal.signal(sig, signal.default_int_handler)
        for sig in (signal.SIGINT, signal.SIGTERM)
    }
    node = None
    try:
        node = RpiSupervisor()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for sig in handlers:
            signal.signal(sig, signal.SIG_IGN)
        try:
            if node is not None:
                _shutdown_node(node)
        finally:
            try:
                rclpy.try_shutdown()
            finally:
                for sig, handler in handlers.items():
                    signal.signal(sig, handler)
