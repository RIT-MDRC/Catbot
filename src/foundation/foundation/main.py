"""Catbot ROS node for sparse, position-controlled body actuation."""

import json
import math
import os
import signal
import time

import rclpy
from body_control import (
    actuator_names_by_axis_id,
    prepare_position_targets,
    validate_motor_command,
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
from std_msgs.msg import String
from tuning import validate_tuning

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


class BodyControlNode(Node):
    """Validate and perform immediate body I/O; the Pi owns all sequencing."""

    encoder_log_period_seconds: float
    heartbeat_timeout_seconds: float
    encoder_timeout_seconds: float
    motor_arm_timeout_seconds: float
    position_state_period_seconds: float
    state_check_period_seconds: float
    error_request_period_seconds: float
    gain_update_period_seconds: float
    gain_scale_step: float
    limits_publish_period_seconds: float

    def __init__(self):
        super().__init__("foundation_node")
        config_path = self.declare_parameter(
            "hardware_config_file",
            "",
            ParameterDescriptor(read_only=True),
        ).value
        description = self.declare_parameter(
            "robot_description", "", ParameterDescriptor(read_only=True)
        ).value
        self._configure_hardware(config_path, description)

        self.actuator_names = actuator_actions.get_names()
        self.motion_inhibited = False
        self.emergency_disarm = False
        self.ordered_motor_names = actuator_names_by_axis_id(self.actuator_names)
        self._configure_operational_limits()
        self.last_error_request_times = {}
        self.invalid_kinematics = set()
        self.calibration_capped = set()
        self.trajectory_defaults_pushed = False
        self.trajectory_defaults_attempt_at = float("-inf")
        self.trajectory_defaults_error = ""

        # Neutral by default: configuring per-axis gain baselines later must
        # not silently apply baseline x 0.1 (Hiro, 2026-12-10).
        self.tuning = {"policy_gain_scale": 1.0}
        for name in self.actuator_names:
            self.tuning.update(
                {
                    f"{name}.speed_motor_turns_s": actuator_actions.get_trajectory_velocity_motor_turns(
                        name
                    ),
                    f"{name}.accel_motor_turns_s2": actuator_actions.get_trajectory_acceleration_motor_turns(
                        name
                    ),
                    f"{name}.position_gain": -1.0,
                    f"{name}.velocity_gain": -1.0,
                    f"{name}.integrator_gain": -1.0,
                }
            )
        for group, axes in JOINT_GROUPS.items():
            for field in ("speed_motor_turns_s", "accel_motor_turns_s2"):
                values = [
                    self.tuning[f"{axis}.{field}"]
                    for axis in axes
                    if axis in self.actuator_names
                ]
                self.tuning[f"{group}.{field}"] = (
                    values[0]
                    if values and all(v == values[0] for v in values)
                    else -1.0
                )
            self.tuning[f"{group}.gain_scale"] = 1.0
            for gain in ("position", "velocity", "integrator"):
                self.tuning[f"{group}.{gain}_gain"] = -1.0
        self.tuning = {
            name: self.declare_parameter(name, float(value)).value
            for name, value in self.tuning.items()
        }
        validate_tuning(
            {name: value for name, value in self.tuning.items() if value != -1.0}
        )
        self._syncing_tuning_parameters = False
        self.applied_gain_scale = self.tuning["policy_gain_scale"]
        self.applied_group_scales = {group: 1.0 for group in JOINT_GROUPS}
        self.gains_dirty = True
        self.add_on_set_parameters_callback(self._tune)
        self.create_timer(self.gain_update_period_seconds, self._apply_gains)
        position_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(
            ActuatorPositionCommand,
            "/body/control/position",
            self._position_callback,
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
            self._reboot_controllers,
        )
        self.create_service(MotorCommand, "/body/control/motor", self._motor_command)
        self.limits_publisher = self.create_publisher(String, "/body/state/limits", 1)
        self.create_timer(self.limits_publish_period_seconds, self._publish_limits)
        self.create_timer(
            self.position_state_period_seconds, self._publish_position_state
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
            + (os.path.expanduser(log_path) if log_path else "disabled")
        )
        self.create_timer(self.state_check_period_seconds, self._update_error_state)

    def _configure_hardware(self, config_path, description):
        if description:
            profile = resolve_profile(resolved=description)
            base = {}
            if config_path:
                with open(os.path.expanduser(config_path)) as source:
                    base = json.load(source)
            hardware = foundation_config(base, profile)
            configure_device(file_kv_generator=lambda _: hardware.items())
            self.description_pub = self.create_publisher(
                String,
                "/body/description",
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
            self.description_pub.publish(String(data=profile_hash(profile)))
        else:
            configure_device(
                os.path.expanduser(config_path)
                if config_path
                else os.path.join(os.path.dirname(__file__), "pinconfig.json")
            )

    def _configure_operational_limits(self):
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

    def _ready_motor_names(self, *, allow_idle=False) -> set[str]:
        ready = set()
        for name in self.ordered_motor_names:
            motor = motor_actions.get_state_snapshot(name)
            # CAN updates run on another thread. Read the clock after capturing
            # state so a newly received estimate cannot appear to be in the future.
            now = time.monotonic()
            if self._motor_ready(name, motor, now, allow_idle=allow_idle):
                ready.add(name)
        return ready

    def _motor_ready(self, name, motor, now, *, allow_idle=False) -> bool:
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

    def _tune(self, parameters):
        updates = {p.name: p.value for p in parameters if p.name in self.tuning}
        if getattr(self, "_syncing_tuning_parameters", False):
            # Authoritative sync from retained/applied limits (see
            # _sync_tuning_parameters): record only, never write CAN again,
            # so an external reset cannot bounce back as a tuning request.
            # Group aggregates may be the -1 "mixed" sentinel here.
            self.tuning.update(updates)
            return SetParametersResult(successful=True)
        try:
            validate_tuning(updates)
            expanded = {}
            group_fields = (
                "speed_motor_turns_s",
                "accel_motor_turns_s2",
                "position_gain",
                "velocity_gain",
                "integrator_gain",
            )
            for key, value in updates.items():
                group, _, field = key.rpartition(".")
                if group in JOINT_GROUPS and field in group_fields:
                    for axis in JOINT_GROUPS[group]:
                        if axis in self.actuator_names:
                            axis_key = f"{axis}.{field}"
                            if axis_key in updates:
                                raise ValueError(
                                    f"Cannot combine group and per-axis updates for {axis_key}"
                                )
                            expanded[axis_key] = value
                elif group not in JOINT_GROUPS:
                    expanded[key] = value
            proposed = {**self.tuning, **updates, **expanded}
            if "policy_gain_scale" in updates and any(
                proposed[f"{axis}.{gain}_gain"] < 0
                for axis in self.actuator_names
                for gain in ("position", "velocity", "integrator")
            ):
                raise ValueError("Configure all per-axis gain baselines before scaling")
            for group, axes in JOINT_GROUPS.items():
                if f"{group}.gain_scale" in updates and any(
                    proposed[f"{axis}.{gain}_gain"] < 0
                    for axis in axes
                    if axis in self.actuator_names
                    for gain in ("position", "velocity", "integrator")
                ):
                    raise ValueError(f"Configure {group} gain baselines before scaling")
            for key, value in expanded.items():
                axis, _, field = key.rpartition(".")
                if field == "speed_motor_turns_s":
                    if not actuator_actions.set_trajectory_speed(
                        axis, value, "motor_turns_per_second"
                    ):
                        raise ValueError(
                            f"CAN rejected {key}; earlier writes may have applied"
                        )
                elif (
                    field == "accel_motor_turns_s2"
                    and not actuator_actions.set_trajectory_acceleration(axis, value)
                ):
                    raise ValueError(
                        f"CAN rejected {key}; earlier writes may have applied"
                    )
            self.tuning = proposed
            self.gains_dirty = True
            self.get_logger().info("Runtime tuning: " + json.dumps(updates))
            return SetParametersResult(successful=True)
        except (ValueError, TypeError) as error:
            return SetParametersResult(successful=False, reason=str(error))

    def _sync_tuning_parameters(self):
        """Publish retained speed/accel as the ROS tuning parameters.

        Retained per-axis limits are Foundation's authoritative record of
        the last limits sent to the drives. Operator tuning updates them
        together with the parameters, but other paths change them without
        a parameter write: the startup profile push, calibration restore,
        and an explicit trajectory_default reset. Without this sync the
        Foxglove tuning panel keeps showing the pre-reset values while the
        drives run the reset ones. Group aggregates are recomputed from
        the per-axis values (-1 when they differ), which also repairs a
        group value made stale by a per-axis update. The calibration cap
        deliberately does not change retained limits, so the panel keeps
        showing the operator tuning that the restore will re-apply.
        """
        tuning = getattr(self, "tuning", None)
        set_parameters = getattr(self, "set_parameters", None)
        if tuning is None or set_parameters is None:
            return
        authoritative = {}
        for axis in self.actuator_names:
            authoritative[f"{axis}.speed_motor_turns_s"] = (
                actuator_actions.get_trajectory_velocity_motor_turns(axis)
            )
            authoritative[f"{axis}.accel_motor_turns_s2"] = (
                actuator_actions.get_trajectory_acceleration_motor_turns(axis)
            )
        for group, axes in JOINT_GROUPS.items():
            for field in ("speed_motor_turns_s", "accel_motor_turns_s2"):
                values = [
                    authoritative[f"{axis}.{field}"]
                    for axis in axes
                    if axis in self.actuator_names
                ]
                if values:
                    authoritative[f"{group}.{field}"] = (
                        values[0] if all(v == values[0] for v in values) else -1.0
                    )
        changed = {
            name: value
            for name, value in authoritative.items()
            if name in tuning and tuning[name] != value
        }
        if not changed:
            return
        self._syncing_tuning_parameters = True
        try:
            results = set_parameters(
                [Parameter(name, value=value) for name, value in changed.items()]
            )
        except Exception as error:  # noqa: BLE001 - sync must not break I/O
            self.get_logger().error(
                f"Tuning parameter sync failed: {type(error).__name__}: {error}"
            )
            return
        finally:
            self._syncing_tuning_parameters = False
        failed = [
            name
            for name, result in zip(changed, results)
            if not getattr(result, "successful", False)
        ]
        if failed:
            self.get_logger().error(
                "Tuning parameter sync rejected for: " + ", ".join(failed)
            )
        else:
            # The _tune guard already recorded these; keep the dict exact
            # even if a parameter callback was not invoked.
            tuning.update(changed)

    def _apply_gains(self):
        target = self.tuning["policy_gain_scale"]
        scale = self.applied_gain_scale + max(
            -self.gain_scale_step,
            min(self.gain_scale_step, target - self.applied_gain_scale),
        )
        group_scales = {
            group: current
            + max(
                -self.gain_scale_step,
                min(
                    self.gain_scale_step,
                    self.tuning.get(f"{group}.gain_scale", 1.0) - current,
                ),
            )
            for group, current in getattr(self, "applied_group_scales", {}).items()
        }
        if (
            not self.gains_dirty
            and scale == self.applied_gain_scale
            and group_scales == getattr(self, "applied_group_scales", {})
        ):
            return
        complete = True
        for axis in self.actuator_names:
            gains = [
                self.tuning[f"{axis}.{gain}_gain"]
                for gain in ("position", "velocity", "integrator")
            ]
            if any(value < 0 for value in gains):
                continue
            group = next(
                (group for group, axes in JOINT_GROUPS.items() if axis in axes), None
            )
            group_scale = group_scales.get(group, 1.0)
            if not actuator_actions.set_controller_gains(
                axis, *(value * scale * group_scale for value in gains)
            ):
                complete = False
                self.get_logger().error(f"CAN gain update failed: {axis}")
        if complete:
            self.applied_gain_scale = scale
            self.applied_group_scales = group_scales
            self.gains_dirty = False

    def _reboot_controllers(self, request, response):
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
            response.message = "Controller reboot requires unique axis IDs and configured board representatives"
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

    def _motor_command(self, request, response):
        names = list(request.actuator_names) or self.ordered_motor_names
        try:
            validate_motor_command(
                names,
                self.actuator_names,
                request.operation,
                request.state,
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
                self.motion_inhibited = True
                # Never downgrade an explicit e-stop to a holding stop.
                keep = set() if self.emergency_disarm else self._ready_motor_names()
                failed = []
                for name in names:
                    sent = (
                        motor_actions.hold_after_fault(name)
                        if name in keep
                        else motor_actions.set_axis_state(name, MotorState.IDLE)
                    )
                    if not sent:
                        # Feedback may have changed since the readiness snapshot.
                        motor_actions.set_axis_state(name, MotorState.IDLE)
                        failed.append(name)
                response.success = not failed
                response.message = (
                    "motion inhibited; healthy closed-loop axes retained"
                    if not failed
                    else "Send failed: " + ", ".join(failed)
                )
                return response
            if request.operation == "recover":
                allow_hold = not self.emergency_disarm
                ready = self._ready_motor_names() if allow_hold else set()
                if any(
                    not heartbeat_available(
                        motor_actions.get_state_snapshot(name),
                        time.monotonic(),
                        self.heartbeat_timeout_seconds,
                    )
                    or (
                        motor_actions.get_state_snapshot(name).current_state
                        != MotorState.IDLE
                        and name not in ready
                    )
                    or (
                        allow_hold
                        and motor_actions.has_fault(
                            motor_actions.get_state_snapshot(name)
                        )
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
            if self.motion_inhibited and (
                request.operation == "hold"
                or (
                    request.operation == "state"
                    and request.state != int(MotorState.IDLE)
                )
            ):
                raise ValueError("Motion inhibited by emergency; recover first")
            # Validate the entire batch before issuing any non-idle operation.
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
            failed = []
            for name in names:
                if request.operation in ("idle", "emergency"):
                    sent = motor_actions.set_axis_state(name, MotorState.IDLE)
                elif request.operation == "clear_errors":
                    sent = motor_actions.clear_error_message(name)
                elif request.operation == "trajectory":
                    sent = actuator_actions.configure_trajectory(name)
                elif request.operation == "trajectory_cap":
                    self.calibration_capped.add(name)
                    sent = actuator_actions.configure_trajectory_capped(
                        name,
                        request.value,
                        getattr(request, "accel_value", 0.0),
                    )
                elif request.operation == "trajectory_default":
                    sent = actuator_actions.configure_trajectory_default(name)
                    if sent:
                        self.calibration_capped.discard(name)
                elif request.operation == "hold":
                    sent = motor_actions.hold_current_position(name)
                else:
                    sent = motor_actions.set_axis_state(name, MotorState(request.state))
                if not sent:
                    failed.append(name)
            response.success = not failed
            response.message = (
                "sent" if not failed else "Send failed: " + ", ".join(failed)
            )
        except ValueError as error:
            response.success = False
            response.message = str(error)
        finally:
            if request.operation in ("idle", "emergency", "fault_stop", "recover"):
                failed_restore = self._restore_calibration_limits()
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
                BodyControlNode._sync_tuning_parameters(self)
        return response

    def _restore_calibration_limits(self):
        """Restore every capped axis, including after partial calibration or abort."""
        failed = []
        for name in sorted(self.calibration_capped):
            try:
                restored = actuator_actions.configure_trajectory_default(name)
            except (ValueError, RuntimeError, OSError):
                restored = False
            if restored:
                self.calibration_capped.discard(name)
            else:
                failed.append(name)
        return failed

    def _publish_limits(self) -> None:
        # Reconcile the tuning parameters with retained limits on the
        # existing 1 Hz cadence, so any path that changed applied limits
        # without a parameter write (including a partially applied tuning
        # batch) reaches the panel within a second.
        BodyControlNode._sync_tuning_parameters(self)
        limits = {
            name: list(actuator_actions.get_logical_position_limits(name))
            for name in self.actuator_names
        }
        self.limits_publisher.publish(String(data=json.dumps(limits, allow_nan=False)))

    def _publish_position_state(self) -> None:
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
                        "publishing invalid feedback. Check encoder zero and motion profile."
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

    def _push_trajectory_defaults_once(self, snapshots, now):
        """Push profile trap-traj limits once Foundation startup sees all axes.

        Waits until every axis is fresh, fault-free and IDLE or closed-loop
        (never during calibration/homing, where caps are deliberate), then
        writes limits only. This initial push is the one place profile
        limits are applied without an operator request; policy enable
        deliberately does not re-assert them, so operator tuning set
        after startup stays in effect. A startup failure here is logged
        and retried, not silently dropped, and the tuning parameters are
        synced to the pushed values so the panel shows them.
        """
        if self.calibration_capped or getattr(
            self, "trajectory_defaults_pushed", False
        ):
            return
        if now - getattr(self, "trajectory_defaults_attempt_at", float("-inf")) < 1.0:
            return
        if set(snapshots) != set(self.ordered_motor_names):
            return
        for name in self.ordered_motor_names:
            motor = snapshots[name]
            if (
                motor.current_state
                not in (MotorState.IDLE, MotorState.CLOSED_LOOP_CONTROL)
                or motor_actions.has_fault(motor)
                or not heartbeat_available(motor, now, self.heartbeat_timeout_seconds)
                or not encoder_available(motor, now, self.encoder_timeout_seconds)
            ):
                return
        self.trajectory_defaults_attempt_at = now
        self.trajectory_defaults_pushed = False
        failed = [
            name
            for name in self.ordered_motor_names
            if not actuator_actions.configure_trajectory_default(name)
        ]
        BodyControlNode._sync_tuning_parameters(self)
        if failed:
            message = "Profile trap-traj limits not verified for: " + ", ".join(failed)
            if message != getattr(self, "trajectory_defaults_error", ""):
                self.get_logger().error(message)
            self.trajectory_defaults_error = message
            return
        self.trajectory_defaults_pushed = True
        self.trajectory_defaults_error = ""
        self.get_logger().info(
            "Profile trap-traj speed/acceleration limits pushed to every drive"
        )

    def _update_error_state(self) -> None:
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
            ready = self._motor_ready(name, motor, now)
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

            has_detailed_error = any(
                (
                    motor.motor_error_flag,
                    motor.encoder_error_flag,
                    motor.sensorless_error_flag,
                    motor.controller_error_flag,
                )
            )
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
        BodyControlNode._push_trajectory_defaults_once(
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
        self._position_callback(message, auto_arm=True)

    def _position_callback(
        self, message: ActuatorPositionCommand, *, auto_arm=False
    ) -> None:
        try:
            if self.motion_inhibited:
                raise ValueError("Motion inhibited by emergency; recover first")
            targets = prepare_position_targets(
                list(message.actuator_names),
                list(message.positions_degrees),
                self.actuator_names,
                self._ready_motor_names(allow_idle=auto_arm),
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
        failed = self._restore_calibration_limits()
        if failed:
            self.get_logger().error(
                "Profile limit restore failed: " + ", ".join(failed)
            )
        for bus_name in can_actions.get_names():
            try:
                can_actions.close(bus_name)
            except (OSError, ValueError) as error:
                self.get_logger().error(
                    "Unable to close CAN bus %s: %s", bus_name, error
                )
        diagnostics = getattr(self, "heartbeat_diagnostics", None)
        if diagnostics is not None:
            diagnostics.close()


def main(args=None):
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
