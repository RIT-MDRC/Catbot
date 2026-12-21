"""Catbot ROS node for sparse, position-controlled body actuation."""

import json
import math
import signal
import time
from collections.abc import Callable, Iterable, Mapping
from pathlib import Path
from typing import TYPE_CHECKING

import rclpy
from body_control import (
    actuator_names_by_axis_id,
    prepare_position_targets,
    validate_motor_command,
    validate_trajectory_caps,
)
from body_state import (
    encoder_available,
    flag_messages,
    heartbeat_available,
    kinematic_values,
)
from component.actuator import actuator_actions
from component.can import can_actions
from component.motor import motor_actions

if TYPE_CHECKING:
    from component.motor.odrive_motor import ODriveMotorState
from component.motor.odrive_enums import (
    AxisError,
    ControllerError,
    EncoderError,
    MotorError,
    MotorState,
    SensorlessError,
)
from heartbeat_diagnostics import HeartbeatDiagnostics
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from state_management import configure_device
from state_management._device import JsonValue
from std_msgs.msg import String
from tuning_reconciler import (
    RestoreTrajectoryDefault,
    SetTrajectoryAcceleration,
    SetTrajectorySpeed,
    TuningCommand,
    TuningReconciler,
)

from catbot_description import foundation_config, profile_hash, resolve_profile
from catbot_interfaces.msg import (
    ActuatorErrorState,
    ActuatorKinematicState,
    ActuatorPositionCommand,
    BodyErrorState,
    BodyKinematicState,
)
from catbot_interfaces.srv import MotorCommand, RebootControllers
from foundation.configuration import FOUNDATION_DEFAULTS

JOINT_GROUPS = {
    "abduction": ("fla", "fra", "bla", "bra"),
    "flexion": ("flf", "frf", "blf", "brf"),
    "knee": ("flk", "frk", "blk", "brk"),
}


def _json_value(value: object, name: str) -> JsonValue:
    if isinstance(value, dict):
        result: dict[str, JsonValue] = {}
        for key, item in value.items():
            if not isinstance(key, str):
                raise TypeError(f"{name} keys must be strings")
            result[key] = _json_value(item, name)
        return result
    if isinstance(value, list):
        return [_json_value(item, name) for item in value]
    if isinstance(value, (str, int, float, bool)) or value is None:
        return value
    raise TypeError(f"{name} must contain JSON values")


def _device_configs(
    hardware: Mapping[str, object],
) -> dict[str, dict[str, JsonValue]]:
    configs: dict[str, dict[str, JsonValue]] = {}
    for name, config in hardware.items():
        value = _json_value(config, name)
        if not isinstance(value, dict):
            raise TypeError(f"{name} must be an object")
        configs[name] = value
    return configs


class BodyControlNode(Node):
    """Validate and perform immediate body I/O; the Pi owns all sequencing."""

    encoder_log_period_seconds: float
    heartbeat_timeout_seconds: float
    encoder_timeout_seconds: float
    motor_arm_timeout_seconds: float
    position_state_period_seconds: float
    state_check_period_seconds: float
    error_request_period_seconds: float
    limits_publish_period_seconds: float

    def __init__(self) -> None:
        super().__init__("foundation_node")
        config_path = self.declare_parameter(
            "hardware_config_file",
            "",
            ParameterDescriptor(read_only=True),
        ).value
        description = self.declare_parameter(
            "robot_description", "", ParameterDescriptor(read_only=True)
        ).value
        self.configure_hardware(config_path, description)

        self.actuator_names = actuator_actions.get_names()
        self.motion_inhibited = False
        self.emergency_disarm = False
        self.ordered_motor_names = actuator_names_by_axis_id(self.actuator_names)
        self.configure_operational_limits()
        self.last_error_request_times = {}
        self.invalid_kinematics = set()
        self.tuning_reconciler = TuningReconciler(
            self.actuator_names,
            JOINT_GROUPS,
            {
                name: (
                    actuator_actions.get_trajectory_velocity_motor_turns(name),
                    actuator_actions.get_trajectory_acceleration_motor_turns(name),
                )
                for name in self.actuator_names
            },
            ordered_names=self.ordered_motor_names,
        )
        self.tuning_reconciler.adopt_declared_parameters({
            name: self.declare_parameter(name, float(value)).value
            for name, value in self.tuning_reconciler.tuning.items()
        })
        self._syncing_tuning_parameters = False
        self.add_on_set_parameters_callback(self.tune)
        position_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(
            ActuatorPositionCommand,
            "/body/control/position",
            self.position_callback,
            position_qos,
        )
        self.create_subscription(
            ActuatorPositionCommand,
            "/body/control/move/position",
            self._move_position_callback,
            position_qos,
        )
        position_state_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        error_state_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.position_state_publisher = self.create_publisher(
            BodyKinematicState,
            "/body/state/position",
            position_state_qos,
        )
        self.error_state_publisher = self.create_publisher(
            BodyErrorState,
            "/body/state/error",
            error_state_qos,
        )
        self.create_service(
            RebootControllers,
            "/body/control/reboot_controllers",
            self.reboot_controllers,
        )
        self.create_service(MotorCommand, "/body/control/motor", self.motor_command)
        self.limits_publisher = self.create_publisher(String, "/body/state/limits", 1)
        self.create_timer(self.limits_publish_period_seconds, self.publish_limits)
        self.create_timer(
            self.position_state_period_seconds, self.publish_position_state
        )
        log_path = str(
            self.declare_parameter(
                "heartbeat_diagnostic_log",
                "~/.local/state/catbot/heartbeat/heartbeat.jsonl",
            ).value
        )
        self.heartbeat_diagnostics = (
            HeartbeatDiagnostics(
                log_path,
                lambda: {
                    name: can_actions.get_receive_health(name)
                    for name in can_actions.get_names()
                },
            )
            if log_path
            else None
        )
        self.heartbeat_diagnostic_error_reported = False
        self.get_logger().info(
            "Heartbeat diagnostic log: "
            + (str(Path(log_path).expanduser()) if log_path else "disabled")
        )
        self.create_timer(self.state_check_period_seconds, self.update_error_state)

    def configure_hardware(self, config_path: str, description: str) -> None:
        if description:
            profile = resolve_profile(resolved=description)
            base = {}
            if config_path:
                with Path(config_path).expanduser().open() as source:
                    base = json.load(source)
            hardware = _device_configs(foundation_config(base, profile))
            configure_device(file_kv_generator=lambda _: hardware.items())
            self.description_pub = self.create_publisher(
                String,
                "/body/description",
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
            self.description_pub.publish(String(data=profile_hash(profile)))
        else:
            configure_device(
                str(Path(config_path).expanduser())
                if config_path
                else str(Path(__file__).parent / "pinconfig.json")
            )

    def configure_operational_limits(self) -> None:
        defaults = FOUNDATION_DEFAULTS
        values = {}
        for name, default in defaults.items():
            value = self.declare_parameter(
                name, default, ParameterDescriptor(read_only=True)
            ).value
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or value <= 0
            ):
                raise ValueError(f"{name} must be positive and finite")
            values[name] = value
        for name, value in values.items():
            setattr(self, name, value)
        for name in self.ordered_motor_names:
            motor_actions.set_feedback_timeouts(
                name,
                self.heartbeat_timeout_seconds,
                self.encoder_timeout_seconds,
                self.motor_arm_timeout_seconds,
            )
            motor_actions.set_encoder_log_period(name, self.encoder_log_period_seconds)

    def ready_motor_names(self, *, allow_idle: bool = False) -> set[str]:
        ready = set()
        for name in self.ordered_motor_names:
            motor = motor_actions.get_state_snapshot(name)
            # CAN updates run on another thread. Read the clock after capturing
            # state so a newly received estimate cannot appear to be in the future.
            now = time.monotonic()
            if self.motor_ready(name, motor, now, allow_idle=allow_idle):
                ready.add(name)
        return ready

    def motor_ready(
        self,
        name: str,
        motor: "ODriveMotorState",
        now: float,
        *,
        allow_idle: bool = False,
    ) -> bool:
        return (
            heartbeat_available(motor, now, self.heartbeat_timeout_seconds)
            and motor.current_state
            in (
                (MotorState.IDLE, MotorState.CLOSED_LOOP_CONTROL)
                if allow_idle
                else (MotorState.CLOSED_LOOP_CONTROL,)
            )
            and not motor_actions.has_fault(motor)
            and encoder_available(motor, now, self.encoder_timeout_seconds)
            and kinematic_values(
                name, now, self.encoder_timeout_seconds, motor_state=motor
            )[0]
        )

    def tune(self, parameters: list[Parameter]) -> SetParametersResult:
        reconciler = self.tuning_reconciler
        updates = {p.name: p.value for p in parameters if p.name in reconciler.tuning}
        if getattr(self, "_syncing_tuning_parameters", False):
            reconciler.record_synced_parameters(updates)
            return SetParametersResult(successful=True)
        try:
            return BodyControlNode._apply_tuning(self, reconciler, updates)
        except (ValueError, TypeError) as error:
            return SetParametersResult(successful=False, reason=str(error))

    def _apply_tuning(
        self, reconciler: TuningReconciler, updates: dict[str, float]
    ) -> SetParametersResult:
        decision = reconciler.operator_update(updates)
        failed_parameter = BodyControlNode.execute_operator_commands(decision.commands)
        if failed_parameter is not None:
            reason = reconciler.report_operator_result(decision, failed_parameter)
            return SetParametersResult(successful=False, reason=reason)
        reconciler.report_operator_result(decision)
        self.get_logger().info("Runtime tuning: " + json.dumps(updates))
        return SetParametersResult(successful=True)

    @staticmethod
    def execute_operator_commands(commands: Iterable[TuningCommand]) -> str | None:
        """Execute operator writes; return first rejected parameter, if any."""
        for command in commands:
            if isinstance(command, SetTrajectorySpeed):
                sent = actuator_actions.set_trajectory_speed(
                    command.axis, command.value, "motor_turns_per_second"
                )
                parameter = f"{command.axis}.speed_motor_turns_s"
            elif isinstance(command, SetTrajectoryAcceleration):
                sent = actuator_actions.set_trajectory_acceleration(
                    command.axis, command.value
                )
                parameter = f"{command.axis}.accel_motor_turns_s2"
            else:
                raise TypeError(f"Unexpected tuning command: {command!r}")
            if not sent:
                return parameter
        return None

    def sync_tuning_parameters(self) -> None:
        """Sync ROS tuning parameters to retained limits under no-bounce guard."""
        reconciler = getattr(self, "tuning_reconciler", None)
        set_parameters = getattr(self, "set_parameters", None)
        if reconciler is None or set_parameters is None:
            return
        changed = reconciler.sync_decision(self.retained_limits()).parameter_sync
        if changed:
            self.apply_parameter_sync(reconciler, set_parameters, changed)

    def retained_limits(self) -> dict[str, tuple[float, float]]:
        return {
            axis: (
                actuator_actions.get_trajectory_velocity_motor_turns(axis),
                actuator_actions.get_trajectory_acceleration_motor_turns(axis),
            )
            for axis in self.actuator_names
        }

    def apply_parameter_sync(
        self,
        reconciler: TuningReconciler,
        set_parameters: Callable[[list[Parameter]], Iterable[SetParametersResult]],
        changed: dict[str, float],
    ) -> None:
        self._syncing_tuning_parameters = True
        try:
            results = set_parameters([
                Parameter(name, value=value) for name, value in changed.items()
            ])
        except Exception as error:
            self.get_logger().error(
                f"Tuning parameter sync failed: {type(error).__name__}: {error}"
            )
            return
        finally:
            self._syncing_tuning_parameters = False
        failed = [
            name
            for name, result in zip(changed, results, strict=True)
            if not getattr(result, "successful", False)
        ]
        if failed:
            self.get_logger().error(
                "Tuning parameter sync rejected for: " + ", ".join(failed)
            )
        else:
            reconciler.record_synced_parameters(changed)

    def reboot_controllers(
        self,
        request: "RebootControllers.Request",
        response: "RebootControllers.Response",
    ) -> "RebootControllers.Response":
        names = set(request.actuator_names)
        axes = {
            name: motor_actions.get_state_snapshot(name)
            for name in self.ordered_motor_names
        }
        by_id = {axis.axis_id: name for name, axis in axes.items()}
        board_axes = {
            name: int(representative)
            if (representative := getattr(axis, "controller_reboot_axis", None))
            is not None
            else axis.axis_id & ~1
            for name, axis in axes.items()
        }
        if len(by_id) != len(axes) or any(
            board not in by_id for board in board_axes.values()
        ):
            response.message = (
                "Controller reboot requires unique axis IDs and "
                "configured board representatives"
            )
            return response
        if bool(names) == request.all_controllers or not names.issubset(axes):
            response.message = "Select known actuators or all_controllers"
            return response
        now = time.monotonic()
        if not self.emergency_disarm and not all(
            heartbeat_available(axis, now, self.heartbeat_timeout_seconds)
            and axis.current_state == MotorState.IDLE
            for axis in axes.values()
        ):
            response.message = (
                "Reboot requires disarmed axes or an all-axis emergency stop"
            )
            return response
        self.motion_inhibited = self.emergency_disarm = True
        boards = sorted({board_axes[name] for name in (names or axes)})
        for board in boards:
            if motor_actions.reboot(by_id[board]):
                response.sent_boards.append(board)
        response.success = len(response.sent_boards) == len(boards)
        response.message = (
            "Commands sent" if response.success else "Some CAN sends failed"
        )
        return response

    def _validate_motor_batch(
        self, names: list[str], request: "MotorCommand.Request"
    ) -> None:
        for name in names:
            motor = motor_actions.get_state_snapshot(name)
            if request.operation not in ("idle", "emergency", "clear_errors"):
                if not heartbeat_available(
                    motor, time.monotonic(), self.heartbeat_timeout_seconds
                ):
                    raise ValueError(f"No fresh heartbeat for {name}")
                if motor_actions.has_fault(motor):
                    raise ValueError(f"Axis fault on {name}")
                needs_encoder = request.operation in (
                    "hold",
                    "trajectory",
                    "trajectory_cap",
                    "trajectory_default",
                ) or (
                    request.operation == "state"
                    and request.state == int(MotorState.CLOSED_LOOP_CONTROL)
                )
                if needs_encoder and not encoder_available(
                    motor, time.monotonic(), self.encoder_timeout_seconds
                ):
                    raise ValueError(f"No fresh encoder for {name}")

    def _fault_stop(
        self, names: list[str], response: "MotorCommand.Response"
    ) -> "MotorCommand.Response":
        self.motion_inhibited = True
        keep = set() if self.emergency_disarm else self.ready_motor_names()
        failed = []
        for name in names:
            sent = (
                motor_actions.hold_after_fault(name)
                if name in keep
                else motor_actions.set_axis_state(name, MotorState.IDLE)
            )
            if not sent:
                motor_actions.set_axis_state(name, MotorState.IDLE)
                failed.append(name)
        response.success = not failed
        response.message = (
            "motion inhibited; healthy closed-loop axes retained"
            if not failed
            else "Send failed: " + ", ".join(failed)
        )
        return response

    def _recover_command(
        self, names: list[str], response: "MotorCommand.Response"
    ) -> "MotorCommand.Response":
        allow_hold = not self.emergency_disarm
        ready = self.ready_motor_names() if allow_hold else set()
        if any(
            not heartbeat_available(
                motor_actions.get_state_snapshot(name),
                time.monotonic(),
                self.heartbeat_timeout_seconds,
            )
            or (
                motor_actions.get_state_snapshot(name).current_state != MotorState.IDLE
                and name not in ready
            )
            or (
                allow_hold
                and motor_actions.has_fault(motor_actions.get_state_snapshot(name))
            )
            for name in names
        ):
            raise ValueError(
                "Recovery requires fresh IDLE axes after emergency or healthy "
                "closed-loop axes after fault stop; clear actuator faults first"
            )
        self.motion_inhibited = False
        self.emergency_disarm = False
        response.success, response.message = (
            True,
            "motion latch cleared; axis states and targets unchanged",
        )
        return response

    def _dispatch_motor_command(
        self, names: list[str], request: "MotorCommand.Request"
    ) -> list[str]:
        failed = []
        for name in names:
            if request.operation in ("idle", "emergency"):
                sent = motor_actions.set_axis_state(name, MotorState.IDLE)
            elif request.operation == "clear_errors":
                sent = motor_actions.clear_error_message(name)
            elif request.operation == "trajectory":
                sent = actuator_actions.configure_trajectory(name)
            elif request.operation == "trajectory_cap":
                self.tuning_reconciler.mark_calibration_capped(name)
                sent = actuator_actions.configure_trajectory_capped(
                    name,
                    request.value,
                    getattr(request, "accel_value", 0.0),
                )
            elif request.operation == "trajectory_default":
                sent = actuator_actions.configure_trajectory_default(name)
                if sent:
                    self.tuning_reconciler.discard_calibration_capped(name)
            elif request.operation == "hold":
                sent = motor_actions.hold_current_position(name)
            else:
                sent = motor_actions.set_axis_state(name, MotorState(request.state))
            if not sent:
                failed.append(name)
        return failed

    def _motor_command_checked(
        self,
        names: list[str],
        request: "MotorCommand.Request",
        response: "MotorCommand.Response",
    ) -> "MotorCommand.Response":
        validate_motor_command(
            names, self.actuator_names, request.operation, request.state
        )
        validate_trajectory_caps(
            request.operation,
            getattr(request, "value", 0.0),
            getattr(request, "accel_value", 0.0),
        )
        if request.operation in ("emergency", "fault_stop", "recover") and set(
            names
        ) != set(self.actuator_names):
            raise ValueError("Stop/recovery requires the complete actuator roster")
        if request.operation == "emergency":
            self.motion_inhibited = True
            self.emergency_disarm = True
        if request.operation == "fault_stop":
            return BodyControlNode._fault_stop(self, names, response)
        if request.operation == "recover":
            return BodyControlNode._recover_command(self, names, response)
        if self.motion_inhibited and (
            request.operation == "hold"
            or (request.operation == "state" and request.state != int(MotorState.IDLE))
        ):
            raise ValueError("Motion inhibited by emergency; recover first")
        BodyControlNode._validate_motor_batch(self, names, request)
        failed = BodyControlNode._dispatch_motor_command(self, names, request)
        response.success = not failed
        response.message = "sent" if not failed else "Send failed: " + ", ".join(failed)
        return response

    def motor_command(
        self, request: "MotorCommand.Request", response: "MotorCommand.Response"
    ) -> "MotorCommand.Response":
        names = list(request.actuator_names) or self.ordered_motor_names
        try:
            return BodyControlNode._motor_command_checked(
                self, names, request, response
            )
        except ValueError as error:
            response.success = False
            response.message = str(error)
        finally:
            if request.operation in ("idle", "emergency", "fault_stop", "recover"):
                failed_restore = self.restore_calibration_limits()
                if failed_restore:
                    response.success = False
                    response.message = "Profile limit restore failed: " + ", ".join(
                        failed_restore
                    )
            if request.operation.startswith("trajectory") or request.operation in (
                "idle",
                "emergency",
                "fault_stop",
                "recover",
            ):
                BodyControlNode.sync_tuning_parameters(self)
        return response

    def restore_calibration_limits(self) -> list[str]:
        """Restore every capped axis, including after partial calibration or abort."""
        reconciler = self.tuning_reconciler
        results = self.execute_restore_commands(
            reconciler.calibration_restore_decision().commands, catch_errors=True
        )
        return reconciler.report_calibration_restore_result(results)

    @staticmethod
    def execute_restore_commands(
        commands: Iterable[TuningCommand], *, catch_errors: bool
    ) -> dict[str, bool]:
        results = {}
        for command in commands:
            if not isinstance(command, RestoreTrajectoryDefault):
                raise TypeError("restore commands must be RestoreTrajectoryDefault")
            try:
                results[command.axis] = actuator_actions.configure_trajectory_default(
                    command.axis
                )
            except (ValueError, RuntimeError, OSError):
                if not catch_errors:
                    raise
                results[command.axis] = False
        return results

    def publish_limits(self) -> None:
        """Publish limits; 1 Hz sync catches non-parameter limit changes."""
        BodyControlNode.sync_tuning_parameters(self)
        limits = {
            name: list(actuator_actions.get_logical_position_limits(name))
            for name in self.actuator_names
        }
        self.limits_publisher.publish(String(data=json.dumps(limits, allow_nan=False)))

    def publish_position_state(self) -> None:
        message = BodyKinematicState()
        message.stamp = self.get_clock().now().to_msg()
        invalid_kinematics = set()
        for name in self.ordered_motor_names:
            motor = motor_actions.get_state_snapshot(name)
            now = time.monotonic()
            valid, position, velocity = kinematic_values(
                name, now, self.encoder_timeout_seconds, motor_state=motor
            )
            if not valid and encoder_available(
                motor, now, self.encoder_timeout_seconds
            ):
                invalid_kinematics.add(name)
                if name not in self.invalid_kinematics:
                    self.get_logger().error(
                        f'Actuator "{name}" encoder feedback cannot be converted '
                        f"to logical coordinates: position={motor.current_position} "
                        f"motor turns, velocity={motor.current_velocity} turns/s; "
                        "publishing invalid feedback. Check encoder zero and motion "
                        "profile."
                    )
            actuator = ActuatorKinematicState()
            actuator.actuator_name = name
            actuator.axis_id = motor.axis_id
            actuator.valid = valid
            actuator.position_degrees = position
            actuator.velocity_degrees_per_second = velocity
            message.actuators.append(actuator)
        self.invalid_kinematics = invalid_kinematics
        self.position_state_publisher.publish(message)

    def push_trajectory_defaults_once(
        self, snapshots: Mapping[str, "ODriveMotorState"], now: float
    ) -> None:
        """Push profile limits once all axes are ready; reconciler owns retry."""
        reconciler = self.tuning_reconciler
        decision = reconciler.startup_push_decision(
            self.startup_readiness(snapshots, now), now
        )
        if not decision.commands:
            return
        results = self.execute_restore_commands(decision.commands, catch_errors=False)
        BodyControlNode.sync_tuning_parameters(self)
        outcome = reconciler.report_startup_push_result(results)
        if outcome.error:
            if outcome.error_changed:
                self.get_logger().error(outcome.error)
            return
        self.get_logger().info(
            "Profile trap-traj speed/acceleration limits pushed to every drive"
        )

    def startup_readiness(
        self, snapshots: Mapping[str, "ODriveMotorState"], now: float
    ) -> dict[str, bool]:
        return {
            name: (
                motor.current_state in (MotorState.IDLE, MotorState.CLOSED_LOOP_CONTROL)
                and not motor_actions.has_fault(motor)
                and heartbeat_available(motor, now, self.heartbeat_timeout_seconds)
                and encoder_available(motor, now, self.encoder_timeout_seconds)
            )
            for name, motor in snapshots.items()
        }

    def update_error_state(self) -> None:
        diagnostic_motors = {}
        message = BodyErrorState()
        message.stamp = self.get_clock().now().to_msg()
        for name in self.ordered_motor_names:
            motor = motor_actions.get_state_snapshot(name)
            diagnostic_motors[name] = motor
            now = time.monotonic()
            heartbeat_ok = heartbeat_available(
                motor, now, self.heartbeat_timeout_seconds
            )
            ready = self.motor_ready(name, motor, now)
            axis_messages = flag_messages(motor.axis_error, AxisError)
            motor_messages = flag_messages(motor.motor_error, MotorError)
            encoder_messages = flag_messages(motor.encoder_error, EncoderError)
            sensorless_messages = flag_messages(motor.sensorless_error, SensorlessError)
            controller_messages = flag_messages(motor.controller_error, ControllerError)

            actuator = ActuatorErrorState()
            actuator.actuator_name = name
            actuator.axis_id = motor.axis_id
            actuator.heartbeat_monotonic_seconds = motor.last_heartbeat_time or 0.0
            actuator.heartbeat_available = heartbeat_ok
            actuator.ready = ready
            actuator.axis_state = int(motor.current_state)
            actuator.axis_error_flags = motor.axis_error
            actuator.axis_error_messages = axis_messages
            actuator.motor_error_flags = motor.motor_error
            actuator.motor_error_messages = motor_messages
            actuator.encoder_error_flags = motor.encoder_error
            actuator.encoder_error_messages = encoder_messages
            actuator.sensorless_error_flags = motor.sensorless_error
            actuator.sensorless_error_messages = sensorless_messages
            actuator.controller_error_flags = motor.controller_error
            actuator.controller_error_messages = controller_messages
            message.actuators.append(actuator)

            has_detailed_error = any((
                motor.motor_error_flag,
                motor.encoder_error_flag,
                motor.sensorless_error_flag,
                motor.controller_error_flag,
            ))
            last_request = self.last_error_request_times.get(name, float("-inf"))
            if (
                has_detailed_error
                and now - last_request >= self.error_request_period_seconds
            ):
                if not motor_actions.request_error_details(name):
                    self.get_logger().error(
                        f"Failed to request detailed errors from {name}"
                    )
                self.last_error_request_times[name] = now

        self.error_state_publisher.publish(message)
        BodyControlNode.push_trajectory_defaults_once(
            self, diagnostic_motors, time.monotonic()
        )
        diagnostics = getattr(self, "heartbeat_diagnostics", None)
        if diagnostics is not None:
            diagnostics.observe(message, diagnostic_motors)
            if diagnostics.error and not self.heartbeat_diagnostic_error_reported:
                self.heartbeat_diagnostic_error_reported = True
                self.get_logger().warning(
                    "Heartbeat diagnostic log unavailable: " + diagnostics.error
                )

    def _move_position_callback(self, message: ActuatorPositionCommand) -> None:
        self.position_callback(message, auto_arm=True)

    def _checked_position_targets(
        self, message: ActuatorPositionCommand, auto_arm: bool
    ) -> list[tuple[str, float]]:
        if self.motion_inhibited:
            raise ValueError("Motion inhibited by emergency; recover first")
        targets = prepare_position_targets(
            list(message.actuator_names),
            list(message.positions_degrees),
            self.actuator_names,
            self.ready_motor_names(allow_idle=auto_arm),
        )
        for name, _ in targets:
            motor = motor_actions.get_state_snapshot(name)
            if motor.current_state not in (
                (MotorState.IDLE, MotorState.CLOSED_LOOP_CONTROL)
                if auto_arm
                else (MotorState.CLOSED_LOOP_CONTROL,)
            ):
                raise ValueError(
                    f'Actuator "{name}" is no longer in closed-loop control'
                )
        return targets

    def position_callback(
        self, message: ActuatorPositionCommand, *, auto_arm: bool = False
    ) -> None:
        try:
            targets = BodyControlNode._checked_position_targets(self, message, auto_arm)
        except ValueError as error:
            self.get_logger().error(f"Rejected position command: {error}")
            return

        failed = []
        for name, target_degrees in targets:
            if not actuator_actions.set_target_position(
                name, target_degrees, auto_arm=auto_arm
            ):
                failed.append(name)
                break
        if failed:
            for name, _ in targets:
                motor_actions.set_axis_state(name, MotorState.IDLE)
            self.get_logger().error(
                "Failed to send position targets to: " + ", ".join(failed)
            )

    def shutdown_hardware(self) -> None:
        """Disarm motors and close CAN resources during every normal shutdown."""
        for name in self.ordered_motor_names:
            motor_actions.set_axis_state(name, MotorState.IDLE)
        failed = self.restore_calibration_limits()
        if failed:
            self.get_logger().error(
                "Profile limit restore failed: " + ", ".join(failed)
            )

        def close_can_bus(bus_name: str) -> None:
            try:
                can_actions.close(bus_name)
            except (OSError, ValueError) as error:
                self.get_logger().error(
                    "Unable to close CAN bus %s: %s", bus_name, error
                )

        for bus_name in can_actions.get_names():
            close_can_bus(bus_name)
        diagnostics = getattr(self, "heartbeat_diagnostics", None)
        if diagnostics is not None:
            diagnostics.close()


def main(args: list[str] | None = None) -> None:
    """Run the Catbot body-control node."""
    # Keep ROS usable until hardware cleanup finishes, including on launch SIGTERM.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    handlers = {
        sig: signal.signal(sig, signal.default_int_handler)
        for sig in (signal.SIGINT, signal.SIGTERM)
    }
    node = None
    try:
        node = BodyControlNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for sig in handlers:
            signal.signal(sig, signal.SIG_IGN)
        try:
            if node is not None:
                try:
                    node.shutdown_hardware()
                finally:
                    node.destroy_node()
        finally:
            try:
                rclpy.try_shutdown()
            finally:
                for sig, handler in handlers.items():
                    signal.signal(sig, handler)


if __name__ == "__main__":
    main()
