"""RPi Supervisor: sole policy-to-Foundation gateway and robot sequencer."""

import json
import math
import signal
import time
from concurrent.futures import Future
from types import SimpleNamespace

import rclpy
from foundation.protocol import COMMAND_BITS, MotorState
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
from catbot_supervisor.health import PiHealth, compute_warning, health_reason
from catbot_supervisor.heartbeat_recovery import HeartbeatRecovery
from catbot_supervisor.homing import (
    ERROR_FIELDS,
    StateCycle,
    at_position,
    fault_reason,
    readiness_reason,
)
from catbot_supervisor.manual import ManualControl
from catbot_supervisor.recovery import recovery_axes
from catbot_supervisor.rpi_configuration import (
    OPERATIONAL_DEFAULTS,
    OperationalSettings,
)
from catbot_supervisor.script_errors import clear_timeout_reason
from catbot_supervisor.scripts import (
    ScriptRunner,
    Step,
    registry,
)


class RpiSupervisor(Node):
    def __init__(self):
        super().__init__("rpi_supervisor")

        def param(name, default):
            return self.declare_parameter(
                name,
                default,
                ParameterDescriptor(read_only=name != "manual_drag_timeout"),
            ).value

        self.settings = OperationalSettings(
            **{
                name: param(name, default)
                for name, default in OPERATIONAL_DEFAULTS.items()
            }
        )
        self.gate = ActionGate(
            Limits(
                **{
                    name: float(param(name, value))
                    for name, value in vars(Limits()).items()
                }
            ),
            # Actions arrive at the same 50 Hz cadence as the supervisor
            # tick, so the blend window is a count of forwarded actions.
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
            or self.min_headroom > 100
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
        self.controller_boards = dict(zip(self.axis_ids, board_axes))
        self.health = PiHealth(
            str(param("network_interface", "eth0")), int(param("foundation_pid", 0))
        )
        self.health_sample = None
        self.body, self.body_at = {}, float("-inf")
        self.positions, self.positions_at = {}, float("-inf")
        self.script_position_at = float("inf")
        self.state_cycle = None
        self.scripts = registry(self.settings)
        self.script_name = ""
        self.script_link_required = False
        self.orin_action_sequence = 0
        self.orin_policy_active = False
        self.orin_policy_present = False
        self.orin_preflight_passed = False
        self.orin_policy_ready = False
        self.orin_policy_verified = False
        self.orin_load_error = ""
        self.orin_bundle_id = ""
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
        self.runner = ScriptRunner(
            self.dispatch, self.satisfied, self.describe_script_timeout
        )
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
        self.runner.start(
            [
                self.settings.step(step)
                for step in [
                    Step("motor", "idle"),
                    Step("wait_state", state=MotorState.IDLE),
                ]
            ]
        )

    def validate_manual_parameters(self, parameters):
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

    def manual_limits_update(self, message):
        try:
            limits = json.loads(message.data)
            if set(limits) != set(self.names):
                raise ValueError("actuator limits roster mismatch")
            parsed = {}
            for name, pair in limits.items():
                if not isinstance(pair, list) or len(pair) != 2:
                    raise ValueError("invalid actuator bounds")
                lo, hi = map(float, pair)
                if not (math.isfinite(lo) and math.isfinite(hi) and lo < hi):
                    raise ValueError("invalid actuator bounds")
                parsed[name] = (lo, hi)
            self.manual_limits, self.manual_limits_at = parsed, time.monotonic()
        except (ValueError, TypeError, AttributeError):
            self.manual_limits, self.manual_limits_at = {}, float("-inf")

    def manual_position(self, request, response):
        try:
            now = time.monotonic()
            if (
                not request.client_id
                or len(request.client_id) > 128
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
            reason = self.system_reason()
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
                now - self.manual_limits_at
                > self.settings.manual_limits_timeout_seconds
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
        except (ValueError, TypeError, KeyError) as error:
            response.success, response.message = False, str(error)
        return response

    def body_state(self, message):
        names = [a.actuator_name for a in message.actuators]
        if len(names) != len(set(names)) or set(names) != set(self.names):
            self.enter_emergency("Foundation actuator roster mismatch")
            return
        self.body = {a.actuator_name: a for a in message.actuators}
        self.body_at = time.monotonic()
        if self.state_cycle is not None:
            self.state_cycle.observe(self.body)

    def body_fresh(self):
        return bool(self.body) and time.monotonic() - self.body_at <= self.body_timeout

    def position_state(self, message):
        names = [a.actuator_name for a in message.actuators]
        if len(names) != len(set(names)) or set(names) != set(self.names):
            self.positions, self.positions_at = {}, float("-inf")
            return
        self.positions = {a.actuator_name: a for a in message.actuators}
        self.positions_at = time.monotonic()

    def measured_positions(self):
        """Freshest measured joint positions, or raise if unusable."""
        if (
            not self.positions
            or time.monotonic() - self.positions_at > self.body_timeout
            or any(
                name not in self.positions
                or not self.positions[name].valid
                or not math.isfinite(self.positions[name].position_degrees)
                for name in self.names
            )
        ):
            raise ValueError("Measured positions unavailable for enable blend")
        return {name: self.positions[name].position_degrees for name in self.names}

    def homing_fault(self):
        if self.health_sample is None:
            return "Pi health not sampled"
        reason = health_reason(
            self.health_sample, self.min_headroom, self.max_temperature
        )
        if reason:
            return reason
        if not self.body_fresh():
            return "Homing requires fresh Foundation state"
        return fault_reason(self.body, self.names)

    def local_script(self):
        return self.script_name not in (
            "",
            "boot",
            "emergency",
            "shutdown",
            "startup",
            "restart_policy",
        )

    def dispatch(self, step):
        if self.script_name in ("home_robot", "zero_all") or (
            self.script_name in ("calibrate", "full_calibrate")
            and self.state_cycle is not None
        ):
            reason = self.homing_fault()
            if reason:
                raise RuntimeError(reason)
        if step.kind in ("position", "position_armed"):
            if self.script_link_required and not self.gate.check(
                time.monotonic(), require_action=False
            ):
                raise RuntimeError(self.gate.reason)
            reason = (
                health_reason(
                    self.health_sample, self.min_headroom, self.max_temperature
                )
                if self.health_sample is not None
                else "Pi health not sampled"
            )
            if reason:
                raise RuntimeError(reason)
            if not self.body_fresh() or not all(
                self.body[n].heartbeat_available
                and not self.body[n].axis_error_flags
                and self.body[n].axis_state
                in (MotorState.IDLE, MotorState.CLOSED_LOOP_CONTROL)
                for n in step.names
            ):
                raise RuntimeError(
                    "Position move requires fresh idle or closed-loop axes"
                )
            if step.kind == "position_armed":
                if not all(
                    self.body[n].ready
                    and self.body[n].axis_state == MotorState.CLOSED_LOOP_CONTROL
                    for n in step.names
                ):
                    raise RuntimeError(
                        "Zero position requires selected axes in closed loop"
                    )
                publisher = self.output
            else:
                publisher = self.moves
            if not publisher.get_subscription_count():
                return None
            self.script_position_at = time.monotonic()
            publisher.publish(
                ActuatorPositionCommand(
                    actuator_names=list(step.names),
                    positions_degrees=list(step.positions),
                )
            )
            future = Future()
            future.set_result(SimpleNamespace(success=True))
            return future
        if step.kind == "motor":
            if step.operation not in ("idle", "emergency", "clear_errors"):
                if self.script_link_required and not self.gate.check(
                    time.monotonic(), require_action=False
                ):
                    raise RuntimeError(self.gate.reason)
                if self.health_sample is None or health_reason(
                    self.health_sample, self.min_headroom, self.max_temperature
                ):
                    raise RuntimeError("Pi health prevents motor operation")
            if not self.motor.service_is_ready():
                return None
            if (
                step.operation == "state"
                and step.state == MotorState.CLOSED_LOOP_CONTROL
                and self.script_name in ("home_robot", "calibrate", "full_calibrate")
                and (
                    not self.body_fresh()
                    or any(
                        a.axis_state == MotorState.HOMING for a in self.body.values()
                    )
                )
            ):
                raise RuntimeError(
                    "Cannot arm while an actuator is homing or feedback is stale"
                )
            if step.operation == "state" and step.state in (
                MotorState.FULL_CALIBRATION_SEQUENCE,
                MotorState.HOMING,
            ):
                self.state_cycle = StateCycle(step.names or self.names, step.state)
            return self.motor.call_async(
                MotorCommand.Request(
                    actuator_names=list(step.names),
                    operation=step.operation,
                    state=step.state,
                    value=step.value,
                    accel_value=step.accel_value,
                )
            )
        if step.kind in ("job_start", "job_stop", "job_restart", "job_clear_errors"):
            if not self.jobs.service_is_ready():
                return None
            return self.jobs.call_async(
                SupervisorJob.Request(
                    name=step.operation,
                    start=step.kind == "job_start",
                    operation=step.kind.removeprefix("job_"),
                )
            )
        raise ValueError(f"Unknown script step: {step.kind}")

    def describe_script_timeout(self, step):
        if step.kind == "wait_clear":
            return clear_timeout_reason(
                self.body, step.names or self.names, step.timeout, self.body_fresh()
            )
        return None

    def satisfied(self, step):
        if step.kind == "wait_position":
            return (
                self.positions_at > self.script_position_at
                and time.monotonic() - self.positions_at <= self.body_timeout
                and at_position(
                    self.positions,
                    step.names,
                    step.positions,
                    position_tolerance=self.settings.position_tolerance_degrees,
                    velocity_tolerance=self.settings.velocity_tolerance_degrees_s,
                )
            )
        if step.kind in ("wait_preflight", "wait_policy_ready"):
            fresh = (
                self.gate.heartbeat_at is not None
                and time.monotonic() - self.gate.heartbeat_at
                <= self.gate.limits.heartbeat_age
            )
            return (
                fresh
                and self.orin_preflight_passed
                and (
                    step.kind == "wait_preflight"
                    or self.orin_policy_ready
                    and self.orin_policy_verified
                    and len(self.orin_bundle_id) == 64
                )
            )

        if step.kind == "wait_policy_stopped":
            # policy_active now means ready with a live action stream, so
            # it drops long before the process is gone. The stop wait must
            # use policy_present: only a fully stopped, reaped policy (and
            # no pending restart) clears it.
            return (
                self.gate.heartbeat_at is not None
                and time.monotonic() - self.gate.heartbeat_at
                <= self.gate.limits.heartbeat_age
                and not self.orin_policy_present
            )
        if step.kind == "wait_health":
            return self.health_sample is not None and not health_reason(
                self.health_sample, self.min_headroom, self.max_temperature
            )
        if step.kind == "wait_link":
            healthy = self.gate.check(time.monotonic(), require_action=True)
            self.script_link_required = healthy
            return healthy
        if not self.body_fresh():
            return False
        values = [self.body[n] for n in step.names or self.names]
        if step.kind == "wait_fault_stop":
            return all(
                a.heartbeat_available
                and (
                    a.axis_state == MotorState.IDLE
                    or a.axis_state == MotorState.CLOSED_LOOP_CONTROL
                    and a.ready
                )
                for a in values
            )
        if step.kind == "wait_cycle":
            return (
                self.state_cycle is not None
                and self.state_cycle.names == step.names
                and self.state_cycle.state == step.state
                and self.state_cycle.complete(self.body)
            )
        if step.kind == "wait_state":
            return all(
                a.heartbeat_available and a.axis_state == step.state for a in values
            )
        if step.kind == "wait_clear":
            return all(a.heartbeat_available and not a.axis_error_flags for a in values)
        if step.kind == "wait_ready":
            return all(
                a.ready
                and a.axis_state == MotorState.CLOSED_LOOP_CONTROL
                and a.heartbeat_available
                and not a.axis_error_flags
                for a in values
            )
        raise ValueError(f"Unknown wait step: {step.kind}")

    def clock_probe(self, message):
        received = self.get_clock().now().to_msg()
        self.clock_replies.publish(
            ClockReply(
                id=message.id,
                origin_stamp=message.stamp,
                received_stamp=received,
                reply_stamp=self.get_clock().now().to_msg(),
            )
        )

    def probe(self):
        self.probes.publish(UInt64(data=self.gate.probe(time.monotonic())))

    def heartbeat(self, message):
        if (
            self.script_link_required
            and self.gate.session
            and message.session != self.gate.session
        ):
            self.enter_emergency("Orin session changed during script")
        self.orin_action_sequence = status_sequence(message.action_sequence)
        self.orin_policy_active = message.policy_active
        self.orin_policy_present = message.policy_present
        now = time.monotonic()
        self.gate.heartbeat(
            message.session,
            message.sequence,
            message.degraded,
            message.probe_id,
            now,
            reason=message.reason,
        )
        if self.gate.heartbeat_at == now and self.gate.session == message.session:
            self.orin_preflight_passed = message.preflight_passed
            self.orin_policy_ready = message.policy_ready
            self.orin_policy_verified = message.policy_verified
            self.orin_bundle_id = message.bundle_id
            self.orin_load_error = message.load_error
        if self.gate.mode == Mode.DEGRADED:
            self.enter_emergency(self.gate.reason)

    def action(self, message):
        forwarded = self.forward_action(message)
        self.acks.publish(
            PolicyActionAck(
                session=message.session,
                sequence=message.sequence,
                forwarded=bool(forwarded),
            )
        )

    def forward_action(self, message):
        now = time.monotonic()
        command = message.command
        enabling = self.policy_enable
        if enabling is not None and now >= enabling["stage_deadline"]:
            self.fail_policy_enable(self._enable_timeout_reason(enabling))
            return False
        activate = bool(
            enabling is not None
            and enabling["accepted"]
            and message.session != enabling["previous_session"]
            and message.session == self.gate.session
            and message.startup_hold
            and self.orin_policy_ready
            and self.orin_policy_verified
        )
        if set(command.actuator_names) != set(self.names):
            if self.gate.mode in (Mode.READY, Mode.RUNNING):
                self.enter_emergency("Policy actuator roster mismatch")
            return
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
            self.enter_emergency(self.gate.reason)
        elif accepted or activate:
            # Check local health/body again at the final publication boundary.
            reason = self.local_reason()
            if reason:
                self.enter_local_emergency(reason)
            else:
                if activate:
                    for name, target in zip(
                        command.actuator_names, command.positions_degrees
                    ):
                        if (
                            abs(target - self.positions[name].position_degrees)
                            > self.settings.position_tolerance_degrees
                        ):
                            self.fail_policy_enable(
                                f"Startup hold differs from measured angle: {name}"
                            )
                            return False
                    # action() validated the held target while forwarding was closed.
                    # Only a fresh, accepted action can open this new session.
                    if (
                        self.gate.action_sequence != message.sequence
                        or self.gate.action_at != now
                    ):
                        return False
                    self.gate.mode = Mode.READY
                    try:
                        self.gate.start(now)
                    except ValueError as error:
                        self.fail_policy_enable(str(error))
                        return False
                self.output.publish(command)
                if activate:
                    self.finish_policy_enable(
                        True, "running from measured hardware pose"
                    )
                return True
        return False

    def system_reason(self):
        if self.health_sample is None:
            return "Pi health not sampled"
        reason = health_reason(
            self.health_sample, self.min_headroom, self.max_temperature
        )
        if reason:
            return reason
        if not self.body_fresh():
            return "Foundation state stream stale"
        return ""

    def local_reason(self):
        reason = self.system_reason()
        if reason:
            return reason
        reason = fault_reason(self.body, self.names)
        if reason:
            return reason
        reason = readiness_reason(self.body)
        if reason:
            return reason
        if time.monotonic() - self.positions_at > self.body_timeout:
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

    def enter_local_emergency(self, reason):
        self.enter_emergency(reason, hold_healthy=not self.system_reason())

    def emergency_steps(self):
        if self.hold_healthy:
            return [
                self.settings.step(step)
                for step in [Step("motor", "fault_stop"), Step("wait_fault_stop")]
            ]
        return self.scripts["emergency"](self.names)

    def emergency_stopped(self):
        return self.satisfied(
            Step("wait_fault_stop")
            if self.hold_healthy
            else Step("wait_state", state=MotorState.IDLE)
        )

    def _auto_recover_heartbeat(self, now):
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
            and not self.system_reason()
            and not fault_reason(self.body, self.names)
            and 0 <= now - self.positions_at <= self.body_timeout
            and set(self.positions) == set(self.names)
            and all(position.valid for position in self.positions.values())
            and self.emergency_stopped()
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
                "Heartbeat stable; automatically recovering to idle. Policy motion remains disabled."
            )
            self._recover_foundation(self.recovery_generation)

    def sample_health(self):
        now = time.monotonic()
        self.health_sample = self.health.sample(now)
        warning = compute_warning(self.health_sample, self.min_headroom)
        if warning and (
            not getattr(self, "last_compute_warning", "")
            or now - getattr(self, "compute_warning_at", float("-inf"))
            >= self.settings.compute_warning_interval_seconds
        ):
            self.get_logger().warning(warning)
            self.compute_warning_at = now
        self.last_compute_warning = warning

    def enter_emergency(self, reason, *, hold_healthy=False):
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
            reason, time.monotonic()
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
        self.emergency_attempt = time.monotonic()
        # Remote failure cannot delay local IDLE. Both requests are asynchronous.
        self.stop_policy()

    def stop_policy(self):
        if self.jobs.service_is_ready():
            self.remote_stop_at = time.monotonic()
            self.jobs.call_async(SupervisorJob.Request(name="policy", start=False))

    def missing_controller_axes(self):
        online = (
            {
                axis.axis_id
                for axis in self.body.values()
                if axis.heartbeat_available
                and axis.heartbeat_monotonic_seconds
                > self.reboot_since.get(axis.axis_id, -1)
            }
            if self.body_fresh()
            else set()
        )
        return sorted(set(self.axis_ids) - online)

    async def reboot_controllers(self, request, response):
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
            and self.emergency_stopped()
        )
        if (
            not (operator_stop or disarmed)
            or self.reboot_wait
            or self.recovery_deadline is not None
        ):
            response.message = "Requires disarmed or operator emergency with no recovery or reboot in progress"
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
            self.enter_emergency("operator emergency")
        done = RosFuture()
        try:
            future = self.reboot_client.call_async(request)
            self.reboot_wait = (time.monotonic() + timeout, future, done, response)
            await done
        finally:
            self.reboot_wait = None
        return response

    def update_reboot(self, now):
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
            if not response.sent_boards:
                response.sent_boards = list(result.sent_boards)
                for board in response.sent_boards:
                    self.reboot_since.update(
                        {
                            axis: now
                            for axis, representative in self.controller_boards.items()
                            if representative == board
                        }
                    )
            missing = set(self.missing_controller_axes())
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

    def tick(self):
        now = time.monotonic()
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
        self._advance_recovery()
        if self.recovery_deadline is not None and now >= self.recovery_deadline:
            self.enter_emergency(
                "Foundation recovery timed out", hold_healthy=self.hold_healthy
            )
        if self.gate.mode == Mode.EMERGENCY and self.hold_healthy:
            reason = self.system_reason()
            if reason:
                self.enter_emergency(reason)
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
            reason = self.homing_fault()
            if not reason and self.gate.mode == Mode.HOLDING:
                reason = self.local_reason()
            if reason:
                self.enter_local_emergency(reason)
        if self.runner.active and self.local_script():
            reason = (
                health_reason(
                    self.health_sample, self.min_headroom, self.max_temperature
                )
                if self.health_sample is not None
                else "Pi health not sampled"
            )
            if reason or not self.body_fresh():
                self.enter_emergency(reason or "Foundation state stream stale")
        if (
            self.gate.mode == Mode.EMERGENCY
            and now - self.remote_stop_at >= self.settings.remote_stop_retry_seconds
        ):
            self.stop_policy()
        if (
            self.runner.active
            and self.script_link_required
            and self.health_sample is not None
        ):
            reason = health_reason(
                self.health_sample, self.min_headroom, self.max_temperature
            )
            if reason:
                self.enter_emergency(reason)
        if self.gate.mode in (Mode.READY, Mode.RUNNING):
            reason = self.local_reason()
            if reason:
                self.enter_local_emergency(reason)
            elif not self.gate.check(now):
                self.enter_emergency(self.gate.reason)
        elif self.runner.active and self.script_link_required:
            link_ok = self.gate.check(now, require_action=False)
            waiting = self.gate.last_rejection.startswith("waiting for first")
            if (not link_ok and not waiting) or not self.body_fresh():
                # A never-seen peer is waiting, not lost; the script
                # step's own timeout bounds the wait.
                self.enter_emergency(
                    "Link or Foundation lost during script: " + self.gate.reason
                )
        elif (
            self.gate.mode == Mode.EMERGENCY
            and not self.runner.active
            and now - self.emergency_attempt >= self.settings.emergency_retry_seconds
        ) and not self.emergency_stopped():
            self.emergency_attempt = now
            self.script_name = "emergency"
            self.runner.start(self.emergency_steps())
        self.runner.tick(now)
        if self.runner.error:
            if self.gate.mode != Mode.EMERGENCY:
                if not self.system_reason() and fault_reason(self.body, self.names):
                    self.enter_local_emergency(self.runner.error)
                else:
                    self.enter_emergency(self.runner.error)
            elif now - self.emergency_attempt >= self.settings.emergency_retry_seconds:
                self.emergency_attempt = now
                self.runner.start(self.emergency_steps())
        elif not self.runner.active and self.script_name:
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
                reason = self.local_reason()
                if reason:
                    self.enter_local_emergency(reason)
                else:
                    self.gate.mode = Mode.HOLDING
                    self.gate.reason = (
                        f"{name} complete; local hold, policy forwarding disabled"
                    )
            elif name != "emergency":
                reason = self.local_reason()
                if reason:
                    self.enter_local_emergency(reason)
                elif not self.gate.check(now):
                    self.enter_emergency(self.gate.reason)
                else:
                    self.gate.mode = Mode.READY
        self._auto_recover_heartbeat(now)
        prompt = self.runner.prompt
        health = self.health_sample

        health_message = SupervisorHealth(
            available=status_bool(health is not None),
            sample_monotonic_seconds=status_float(
                health.get("sample_monotonic_seconds", 0.0)
                if health is not None
                else 0.0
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
            errors=[
                status_string(error)
                for error in (health.get("errors", []) if health is not None else [])
            ],
        )
        hardware_reason = self.local_reason()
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
                orin_action_sequence=status_sequence(self.orin_action_sequence),
                orin_policy_active=status_bool(self.orin_policy_active),
                orin_preflight_passed=status_bool(self.orin_preflight_passed),
                orin_policy_ready=status_bool(self.orin_policy_ready),
                orin_policy_verified=status_bool(self.orin_policy_verified),
                orin_bundle_id=status_string(self.orin_bundle_id),
                rtt_available=status_bool(self.gate.rtt is not None),
                rtt_ms=status_float(
                    0.0 if self.gate.rtt is None else self.gate.rtt * 1000
                ),
                jitter_ms=status_float(self.gate.jitter * 1000),
                missing_controller_heartbeat_axes=self.missing_controller_axes(),
                health=health_message,
            )
        )

    def respond(self, request, response):
        try:
            self.runner.respond(request.name, time.monotonic())
            response.success, response.message = True, "operator confirmation accepted"
        except ValueError as error:
            response.success, response.message = False, str(error)
        return response

    def run_script(self, request, response):
        try:
            if self.policy_enable is not None:
                raise ValueError("Policy enable is in progress")
            if self.manual.active() and request.name != "shutdown":
                raise ValueError("Manual movement active; wait until settled")
            if request.name not in self.scripts or request.name == "emergency":
                raise ValueError("Unknown script; emergency uses its dedicated service")
            if request.name == "startup" and self.gate.mode != Mode.IDLE:
                raise ValueError("Startup requires idle mode")
            steps = self.scripts[request.name](self.names)
            if request.name == "home_robot":
                reason = self.homing_fault()
                if reason:
                    raise ValueError(reason)
            if request.name == "zero_all":
                reason = self.homing_fault()
                if reason:
                    raise ValueError(reason)
            if request.name in {f"zero_{axis}" for axis in self.names}:
                reason = self.local_reason()
                if reason:
                    raise ValueError(reason)
                if not all(
                    self.body[name].axis_state == MotorState.CLOSED_LOOP_CONTROL
                    for name in self.names
                ):
                    raise ValueError("Zero position requires all axes in closed loop")
            if request.name == "shutdown":
                # Shutdown preempts every script and closes the gate immediately.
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
            # Scripts opt into the Orin watchdog explicitly with wait_link.
            self.script_link_required = False
            self.script_name = request.name
            response.success, response.message = (
                True,
                "accepted; inspect /rpi/supervisor/status for completion",
            )
        except (ValueError, KeyError) as error:
            response.success, response.message = False, str(error)
        return response

    def finish_policy_enable(self, success, reason):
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

    def fail_policy_enable(self, reason):
        self.finish_policy_enable(False, reason)
        self.stop_policy()

    # Local freshness reasons that a cold start can legitimately still
    # be converging through. During the link/trajectory stages these
    # are waited out inside the stage budget instead of failing the
    # enable on one stale sample; hard faults (axis faults, disarmed
    # axes, health limits) still fail immediately in every stage.
    _TRANSIENT_LOCAL_REASONS = (
        "Pi health not sampled",
        "Foundation state stream stale",
        "Foundation requires the complete actuator state roster",
        "Foundation actuator heartbeat unavailable:",
        "Measured actuator angle stream stale",
        "waiting for fresh valid encoder/position feedback",
    )

    def _transient_local_reason(self, reason):
        return any(marker in reason for marker in self._TRANSIENT_LOCAL_REASONS)

    def _enable_stage_budget(self, stage):
        return {
            "link": self.settings.policy_link_timeout_seconds,
            "trajectory": self.settings.policy_trajectory_timeout_seconds,
            "job": self.settings.policy_job_timeout_seconds,
        }.get(stage, self.settings.policy_startup_timeout_seconds)

    def _advance_enable_stage(self, pending, now, stage):
        pending["stage"] = stage
        pending["detail"] = ""
        pending["stage_deadline"] = min(
            pending["deadline"], now + self._enable_stage_budget(stage)
        )

    def _link_wait_reason(self, now):
        """Why the Orin link has not converged yet, or "" when it has.

        Mirrors the startup script's wait_preflight (fresh heartbeat
        plus preflight passed), extended with the gate's full link
        check and service readiness so a cold boot waits bounded
        instead of failing the first enable.
        """
        if not self.gate.check(now, require_action=False):
            return self.gate.last_rejection or self.gate.reason
        if not self.orin_preflight_passed:
            detail = self.gate.orin_degraded_reason
            return "waiting for Orin preflight to pass" + (
                f": {detail}" if detail else ""
            )
        if not self.jobs.service_is_ready():
            return "waiting for Orin job service"
        if not self.motor.service_is_ready():
            return (
                "waiting for Foundation motor service; "
                "profile trap-traj limits cannot be asserted"
            )
        return ""

    def _dispatch_trajectory(self, pending):
        pending["trajectory"] = self.motor.call_async(
            MotorCommand.Request(
                actuator_names=list(self.names),
                operation="trajectory_default",
            )
        )

    def _enable_timeout_reason(self, pending):
        stage = pending["stage"]
        detail = pending.get("detail") or self.gate.last_rejection
        waiting = {
            "link": "waiting for Orin link convergence",
            "trajectory": "waiting for profile trap-traj limits to be verified",
            "job": "waiting for Orin policy restart to be accepted",
            "hold": "waiting for fresh measured-pose action",
        }[stage]
        return f"Policy enable timed out in {stage} stage {waiting}: {detail}"

    def update_policy_enable(self, now):
        pending = self.policy_enable
        if pending is None:
            return
        try:
            self._update_policy_enable(pending, now)
        except Exception as error:  # noqa: BLE001 - deliberate: see below
            # No enable-path failure may escape the tick timer and
            # strand the pending enable: every dispatch/result error
            # resolves the enable with the reason surfaced in status.
            # KeyboardInterrupt/SystemExit are BaseException and still
            # propagate.
            if self.policy_enable is pending:
                self.fail_policy_enable(f"{type(error).__name__}: {error}")

    def _update_policy_enable(self, pending, now):
        reason = self.local_reason()
        if reason and not (
            pending["stage"] in ("link", "trajectory")
            and self._transient_local_reason(reason)
        ):
            self.fail_policy_enable(reason)
            return
        if reason:
            # Wait out the transient freshness reason inside the
            # current stage budget; do not advance stages on stale
            # local state.
            pending["detail"] = reason
            if now >= pending["stage_deadline"]:
                self.fail_policy_enable(self._enable_timeout_reason(pending))
            return
        if (
            self.gate.session != pending["previous_session"]
            and not self.orin_policy_ready
            and self.orin_load_error
            and self.orin_load_error not in ("loading", "waiting for provider contract")
        ):
            self.fail_policy_enable(self.orin_load_error)
            return
        # Expired work cannot acquire a fresh budget by advancing stages.
        if now >= pending["stage_deadline"]:
            self.fail_policy_enable(self._enable_timeout_reason(pending))
            return
        # Advance through as many stages as complete this tick; each
        # stage either progresses, waits, or fails the enable.
        for _ in range(4):
            if self.policy_enable is not pending:
                return
            stage = pending["stage"]
            if stage == "link":
                detail = self._link_wait_reason(now)
                if detail:
                    pending["detail"] = detail
                    break
                self._advance_enable_stage(pending, now, "trajectory")
                self._dispatch_trajectory(pending)
                continue
            if stage == "trajectory":
                if pending["trajectory"] is None:
                    if now < pending["retry_at"]:
                        break
                    self._dispatch_trajectory(pending)
                if not pending["trajectory"].done():
                    break
                result = pending["trajectory"].result()
                if result is not None and result.success:
                    pending["trajectory"] = None
                    self._advance_enable_stage(pending, now, "job")
                    pending["job"] = self.jobs.call_async(
                        SupervisorJob.Request(name="policy", operation="restart")
                    )
                    continue
                message = getattr(result, "message", "Foundation motor service failed")
                if message.startswith(
                    ("No fresh heartbeat for ", "No fresh encoder for ")
                ):
                    # One stale CAN sample must not fail the enable:
                    # retry the assertion inside the trajectory budget.
                    pending["trajectory"] = None
                    pending["retry_at"] = now + 0.25
                    pending["detail"] = message
                    break
                self.fail_policy_enable(
                    "Profile trap-traj limits not verified: " + message
                )
                return
            if stage == "job":
                if pending["accepted"] or not pending["job"].done():
                    break
                result = pending["job"].result()
                if result is None or not result.success:
                    self.fail_policy_enable(
                        getattr(result, "message", "Orin policy start failed")
                    )
                    return
                pending["accepted"] = True
                self._advance_enable_stage(pending, now, "hold")
                continue
            break  # hold: forward_action finishes the enable
        if self.policy_enable is pending and now >= pending["stage_deadline"]:
            self.fail_policy_enable(self._enable_timeout_reason(pending))

    async def run(self, request, response):
        if self.policy_enable is not None:
            response.success, response.message = (
                False,
                "Policy enable is already in progress",
            )
            return response
        preparing = False
        try:
            if self.manual.active() or self.runner.active:
                raise ValueError(
                    "Manual movement or script active; wait until complete"
                )
            if self.gate.mode not in (Mode.IDLE, Mode.READY, Mode.HOLDING):
                raise ValueError("Policy enable requires idle, ready or holding mode")
            reason = self.local_reason()
            if reason and not self._transient_local_reason(reason):
                raise ValueError(reason)
            # Service readiness and link convergence are waited out in
            # the bounded link stage, not rejected here: on a cold boot
            # the Orin chain legitimately lags the Pi supervisor.
            now = time.monotonic()
            pending = {
                "previous_session": self.gate.session,
                "deadline": now + self.settings.policy_startup_timeout_seconds,
                "done": RosFuture(),
                "accepted": False,
                "stage": "link",
                "detail": reason,
                "trajectory": None,
                "job": None,
                "retry_at": 0.0,
            }
            pending["stage_deadline"] = min(
                pending["deadline"],
                now + self._enable_stage_budget("link"),
            )
            # BOOT is a closed gate which explicitly permits session replacement.
            self.gate.mode = Mode.BOOT
            preparing = True
            self.script_link_required = False
            self.gate.reason = "preparing policy enable; forwarding disabled"
            # Hiro's startup order: profile trap-traj speed/acceleration
            # limits on every drive first, then roll the policy worker,
            # then the gate opens on the measured-pose hold. The link
            # stage waits bounded for Orin convergence before that;
            # the worker restart is dispatched from
            # update_policy_enable only after Foundation verifies the
            # limit sends.
            self.policy_startup_error = ""
            self.policy_enable = pending
        except Exception as error:  # noqa: BLE001 - enable must resolve, not raise
            message = (
                str(error)
                if isinstance(error, ValueError)
                else f"{type(error).__name__}: {error}"
            )
            self.policy_startup_error = message
            self.get_logger().error("Policy enable rejected: " + message)
            if preparing and self.policy_enable is None:
                self.gate.mode = Mode.HOLDING
                self.gate.reason = (
                    "policy enable failed; forwarding closed, holding locally"
                )
            response.success, response.message = False, message
            return response
        await pending["done"]
        response.success, response.message = pending["result"]
        return response

    def policy_stop(self, request, response):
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

    def idle(self, request, response):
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

    def emergency(self, request, response):
        self.enter_emergency("operator emergency")
        response.success, response.message = True, "emergency latched"
        return response

    def _advance_recovery(self):
        if self.recovery_clear_at is None:
            return
        if (
            self.body_fresh()
            and self.body_at > self.recovery_clear_at
            and (not self.hold_healthy or not fault_reason(self.body, self.names))
        ):
            self.recovery_clear_at = None
            self._recover_foundation(self.recovery_generation)

    def _recover_foundation(self, generation):
        if generation != self.recovery_generation:
            return
        if not self.emergency_stopped():
            self.enter_emergency("Recovery lost confirmed stopped axes")
            return
        future = self.motor.call_async(MotorCommand.Request(operation="recover"))

        def complete(result_future):
            if generation != self.recovery_generation:
                return
            try:
                result = result_future.result()
                if result is None or not result.success:
                    raise RuntimeError(
                        getattr(result, "message", "Foundation recovery failed")
                    )
                if (
                    self.gate.mode != Mode.EMERGENCY
                    or self.runner.active
                    or self.reboot_wait is not None
                    or not self.emergency_stopped()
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
            except (OSError, RuntimeError, ValueError) as error:
                self.enter_emergency(str(error), hold_healthy=self.hold_healthy)

        future.add_done_callback(complete)

    def recover(self, request, response):
        try:
            if (
                self.gate.mode != Mode.EMERGENCY
                or self.runner.active
                or self.reboot_wait is not None
                or self.recovery_deadline is not None
                or not self.emergency_stopped()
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
            self.recovery_deadline = (
                time.monotonic() + self.settings.recovery_timeout_seconds
            )
            if selected:
                future = self.motor.call_async(
                    MotorCommand.Request(
                        operation="clear_errors", actuator_names=list(selected)
                    )
                )

                def cleared(result_future):
                    if generation != self.recovery_generation:
                        return
                    try:
                        result = result_future.result()
                        if result is None or not result.success:
                            raise RuntimeError(
                                getattr(result, "message", "Motor fault clear failed")
                            )
                        # CAN send success is not controller acknowledgement.
                        self.recovery_clear_at = time.monotonic()
                    except (OSError, RuntimeError, ValueError) as error:
                        self.enter_emergency(str(error), hold_healthy=self.hold_healthy)

                future.add_done_callback(cleared)
            else:
                self._recover_foundation(generation)
            response.success, response.message = (
                True,
                "recovery requested; clearing all motor errors; wait for idle status",
            )
        except (OSError, RuntimeError, ValueError) as error:
            response.success, response.message = False, str(error)
        return response


def main(args=None):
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
                try:
                    # No ROS calls if another owner already shut down the context.
                    if rclpy.ok():
                        node.enter_emergency("RPi Supervisor exiting")
                        deadline = (
                            time.monotonic() + node.settings.shutdown_timeout_seconds
                        )
                        while (
                            rclpy.ok()
                            and node.runner.active
                            and time.monotonic() < deadline
                        ):
                            rclpy.spin_once(
                                node, timeout_sec=node.settings.tick_period_seconds
                            )
                except ExternalShutdownException:
                    pass
                finally:
                    node.destroy_node()
        finally:
            try:
                rclpy.try_shutdown()
            finally:
                for sig, handler in handlers.items():
                    signal.signal(sig, handler)
