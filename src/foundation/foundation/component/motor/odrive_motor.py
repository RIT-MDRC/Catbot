import logging
import math
import time
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Annotated, TypedDict, TypeVar, cast

import cantools

if TYPE_CHECKING:
    import can
    from cantools.database.can import Database

from cantools.database.namedsignalvalue import NamedSignalValue
from catbot_description.protocol import (
    COMMAND_BITS,
    COMMAND_MASK,
    DBC_FILE,
    HEARTBEAT_COMMAND,
)
from state_management import (
    Identifier,
    create_generic_context,
    device,
    device_action,
    device_parser,
)

from ..can import can_actions
from .odrive_enums import AxisError, ControlMode, InputMode, MotorState

logger = logging.getLogger(__name__)
# The shared protocol module (catbot_description) carries no DBC;
# Foundation owns the CAN database. A configured protocol file may
# point elsewhere, otherwise use the bundled database.
ODRIVE_CAN_DB = cast(
    "Database",
    cantools.database.load_file(
        DBC_FILE or str(Path(__file__).with_name("odrive-cansimple.dbc"))
    ),
)

if ODRIVE_CAN_DB.get_message_by_name("Heartbeat").frame_id != HEARTBEAT_COMMAND:
    raise ValueError("Heartbeat command does not match the configured DBC")


@device
@dataclass
class ODriveMotor:
    axis_id: int
    control_mode: ControlMode
    input_mode: InputMode
    bus: can_actions.CanBusDevice
    position_min: float | None = None
    position_max: float | None = None

    current_state: MotorState = MotorState.UNDEFINED
    axis_error: int = 0
    current_position: float | None = None
    current_velocity: float | None = None
    last_heartbeat_time: float | None = None
    last_encoder_estimate_time: float | None = None
    last_motion_arm_request_time: float | None = None
    pending_motion: (
        tuple[str, dict[str, float], tuple[ControlMode, InputMode]] | None
    ) = None
    controller_mode_configured: bool = False
    # Last trap-traj limits whose CAN send succeeded. CANSimple has no
    # readback for these, so this is send verification, not drive readback.
    trajectory_velocity_limit: float | None = None
    trajectory_acceleration_limit: float | None = None
    trajectory_deceleration_limit: float | None = None

    motor_error: int = 0
    encoder_error: int = 0
    sensorless_error: int = 0
    controller_error: int = 0
    motor_error_flag: bool = False
    encoder_error_flag: bool = False
    sensorless_error_flag: bool = False
    controller_error_flag: bool = False

    controller_reboot_axis: int | None = None
    encoder_log_period_seconds: float = 1.0
    last_encoder_log_time: float = float("-inf")
    heartbeat_timeout_seconds: float = 0.5
    encoder_timeout_seconds: float = 0.25
    motor_arm_timeout_seconds: float = 0.5

    strict_bounds: bool = True

    def __post_init__(self) -> None:
        if type(self.axis_id) is not int or not 0 <= self.axis_id < (
            1 << (11 - COMMAND_BITS)
        ):
            raise ValueError("CAN axis_id is outside the configured standard-ID layout")
        can_actions.add_listener(
            self.bus, self.axis_id, lambda msg: read_message(self, msg)
        )


@dataclass(frozen=True)
class ODriveMotorState:
    """Read-only snapshot of state exposed to framework consumers."""

    axis_id: int
    current_state: MotorState
    axis_error: int
    current_position: float | None
    current_velocity: float | None
    last_heartbeat_time: float | None
    last_encoder_estimate_time: float | None
    motor_error: int
    encoder_error: int
    sensorless_error: int
    controller_error: int
    motor_error_flag: bool
    encoder_error_flag: bool
    sensorless_error_flag: bool
    controller_error_flag: bool

    controller_reboot_axis: int | None = None


# region Message Handling

# cantools decodes a message to signal name -> value; named-choice
# signals decode to NamedSignalValue, the rest to int/float/str.
SignalValue = int | float | str | NamedSignalValue
SignalDict = dict[str, SignalValue]


class _HeartbeatData(TypedDict):
    Axis_State: NamedSignalValue
    Axis_Error: int | NamedSignalValue
    Motor_Error_Flag: int
    Encoder_Error_Flag: int
    Controller_Error_Flag: int


class _EstimatesData(TypedDict):
    Pos_Estimate: float
    Vel_Estimate: float


class _MotorErrorData(TypedDict):
    Motor_Error: int | NamedSignalValue


class _EncoderErrorData(TypedDict):
    Encoder_Error: int | NamedSignalValue


class _SensorlessErrorData(TypedDict):
    Sensorless_Error: int | NamedSignalValue


class _ControllerErrorData(TypedDict):
    Controller_Error: int | NamedSignalValue


DataT = TypeVar("DataT")

EVENT_HANDLE: dict[str, Callable[[ODriveMotor, SignalDict], None]] = {}
EVENT_IGNORE = [
    "Get_Encoder_Count",
    "Get_IQ",
    "Get_Sensorless_Estimates",
    "Get_Bus_Voltage_Current",
    "Get_ADC_Voltage",
]


def read_message(motor: ODriveMotor, msg: "can.Message") -> None:
    msg_id = msg.arbitration_id & COMMAND_MASK
    msg_db = ODRIVE_CAN_DB.get_message_by_frame_id(msg_id)
    if msg_db.name in EVENT_HANDLE:
        EVENT_HANDLE[msg_db.name](
            motor, cast("SignalDict", msg_db.decode(cast("bytes", msg.data)))
        )
    elif msg_db.name not in EVENT_IGNORE:
        logger.warning(
            'Unrecognized message "%s" recieved (id %#x)', msg_db.name, msg_id
        )


def event_decorator(
    name: str,
) -> Callable[
    [Callable[[ODriveMotor, DataT], None]], Callable[[ODriveMotor, DataT], None]
]:
    def wrapper(
        func: Callable[[ODriveMotor, DataT], None],
    ) -> Callable[[ODriveMotor, DataT], None]:
        EVENT_HANDLE[name] = cast("Callable[[ODriveMotor, SignalDict], None]", func)
        return func

    return wrapper


@event_decorator("Heartbeat")
def read_heartbeat(motor: ODriveMotor, data: _HeartbeatData) -> None:
    state = cast("MotorState", data["Axis_State"].value)
    axis_error = data["Axis_Error"]
    motor.last_heartbeat_time = time.monotonic()
    motor.axis_error = get_error_num(axis_error)
    motor.motor_error_flag = bool(data["Motor_Error_Flag"])
    motor.encoder_error_flag = bool(data["Encoder_Error_Flag"])
    motor.controller_error_flag = bool(data["Controller_Error_Flag"])
    motor.sensorless_error_flag = bool(
        motor.axis_error & AxisError.SENSORLESS_ESTIMATOR_FAILED
    )
    if state != MotorState.CLOSED_LOOP_CONTROL or motor.axis_error:
        # Calibration/homing and controller restarts may change firmware modes.
        motor.controller_mode_configured = False
    if motor.current_state != state:
        motor.current_state = state
        logger.info(
            "Axis %s Heartbeat w/ state: %s data: %s", motor.axis_id, state, data
        )
        if motor.axis_error != 0:
            logger.error(
                "Axis %s Error w/ following data: %s", motor.axis_id, axis_error
            )
    pending = motor.pending_motion
    if pending is not None:
        requested_at = motor.last_motion_arm_request_time
        if (
            motor.axis_error
            or requested_at is None
            or time.monotonic() - requested_at > motor.motor_arm_timeout_seconds
            or state not in (MotorState.IDLE, MotorState.CLOSED_LOOP_CONTROL)
        ):
            set_axis_state(motor, MotorState.IDLE)
        elif state == MotorState.CLOSED_LOOP_CONTROL:
            motor.pending_motion = None
            if not _send_motion(motor, *pending, auto_arm=False):
                set_axis_state(motor, MotorState.IDLE)
    if state == MotorState.CLOSED_LOOP_CONTROL:
        motor.last_motion_arm_request_time = None


@event_decorator("Get_Encoder_Estimates")
def update_estimates(motor: ODriveMotor, data: _EstimatesData) -> None:
    pos_estimate = data["Pos_Estimate"]
    vel_estimate = data["Vel_Estimate"]
    now = time.monotonic()
    if (
        motor.current_position != pos_estimate or motor.current_velocity != vel_estimate
    ) and now - motor.last_encoder_log_time >= motor.encoder_log_period_seconds:
        logger.debug("Axis %s Encoder Estimates %s", motor.axis_id, data)
        motor.last_encoder_log_time = now
    motor.current_position = pos_estimate
    motor.current_velocity = vel_estimate
    motor.last_encoder_estimate_time = now

    position = motor.current_position
    velocity = motor.current_velocity
    if motor.strict_bounds and position is not None and velocity is not None:
        if (
            motor.position_min is not None
            and position <= motor.position_min
            and velocity < 0
        ):
            logger.warning("Motor %s has reached its lower bounds.", motor.axis_id)
            stop(motor)
        elif (
            motor.position_max is not None
            and position >= motor.position_max
            and velocity > 0
        ):
            logger.warning("Motor %s has reached its upper bounds.", motor.axis_id)
            stop(motor)


@event_decorator("Get_Motor_Error")
def report_motor_error(motor: ODriveMotor, data: _MotorErrorData) -> None:
    motor.motor_error = get_error_num(data["Motor_Error"])
    if motor.motor_error:
        logger.error(
            "Motor Error on axis %s w/ following data: %s", motor.axis_id, data
        )


@event_decorator("Get_Encoder_Error")
def report_encoder_error(motor: ODriveMotor, data: _EncoderErrorData) -> None:
    motor.encoder_error = get_error_num(data["Encoder_Error"])
    if motor.encoder_error:
        logger.error(
            "Encoder Error on axis %s w/ following data: %s", motor.axis_id, data
        )


@event_decorator("Get_Sensorless_Error")
def report_sensorless_error(motor: ODriveMotor, data: _SensorlessErrorData) -> None:
    motor.sensorless_error = get_error_num(data["Sensorless_Error"])
    if motor.sensorless_error:
        logger.error(
            "Sensorless Error on axis %s w/ following data: %s", motor.axis_id, data
        )


@event_decorator("Get_Controller_Error")
def report_controller_error(motor: ODriveMotor, data: _ControllerErrorData) -> None:
    motor.controller_error = get_error_num(data["Controller_Error"])
    if motor.controller_error:
        logger.error(
            "Controller Error on axis %s w/ following data: %s", motor.axis_id, data
        )


def get_error_num(error: int | NamedSignalValue) -> int:
    # errors are flags, which cantools does not properly handle
    # if only 1 flag is present, it returns a "NamedSignalValue"
    # if multiple flags are present, it returns an int
    # "NamedSignalValue" can not be cast to int, the only way to get the number is to do
    # "error.value", which is invalid if "error" is an int
    if isinstance(error, int):
        return error
    return error.value


# endregion

# region Device Actions

ctx = create_generic_context("odrive_motor", [ODriveMotor])

ODriveMotorDevice = Annotated[ODriveMotor | str, Identifier(ctx)]


class _ODriveConfig(TypedDict, total=False):
    axis_id: int
    # Enum values and the bus identifier arrive as int/str in config.
    control_mode: int
    input_mode: int
    bus: str
    position_min: float | None
    position_max: float | None
    controller_reboot_axis: int | None
    encoder_log_period_seconds: float
    heartbeat_timeout_seconds: float
    encoder_timeout_seconds: float
    motor_arm_timeout_seconds: float
    strict_bounds: bool


@device_parser(ctx)
def parse_odrive(data: _ODriveConfig) -> ODriveMotor:
    return ODriveMotor(
        axis_id=data["axis_id"],
        control_mode=ControlMode(data["control_mode"]),
        input_mode=InputMode(data["input_mode"]),
        bus=data["bus"],
        position_min=data.get("position_min"),
        position_max=data.get("position_max"),
        controller_reboot_axis=data.get("controller_reboot_axis"),
        encoder_log_period_seconds=data.get("encoder_log_period_seconds", 1.0),
        heartbeat_timeout_seconds=data.get("heartbeat_timeout_seconds", 0.5),
        encoder_timeout_seconds=data.get("encoder_timeout_seconds", 0.25),
        motor_arm_timeout_seconds=data.get("motor_arm_timeout_seconds", 0.5),
        strict_bounds=data.get("strict_bounds", True),
    )


def get_names() -> tuple[str, ...]:
    """Return configured motor component names."""
    return tuple(ctx.store)


def validate_feedback_timeouts(heartbeat: float, encoder: float, arm: float) -> None:
    for name, value in (
        ("heartbeat", heartbeat),
        ("encoder", encoder),
        ("motor arm", arm),
    ):
        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
            or value <= 0
        ):
            raise ValueError(f"{name} timeout must be positive and finite")


@device_action(ctx)
def set_feedback_timeouts(
    motor: ODriveMotor, heartbeat: float, encoder: float, arm: float
) -> None:
    """Configure feedback gates without changing controller state or targets."""
    validate_feedback_timeouts(heartbeat, encoder, arm)
    motor.heartbeat_timeout_seconds = heartbeat
    motor.encoder_timeout_seconds = encoder
    motor.motor_arm_timeout_seconds = arm


@device_action(ctx)
def set_encoder_log_period(motor: ODriveMotor, period_seconds: float) -> None:
    """Bound routine receive-thread logging without suppressing controller faults."""
    if (
        isinstance(period_seconds, bool)
        or not math.isfinite(period_seconds)
        or period_seconds <= 0
    ):
        raise ValueError("encoder_log_period_seconds must be positive and finite")
    motor.encoder_log_period_seconds = period_seconds


@device_action(ctx)
def get_state_snapshot(motor: ODriveMotor) -> ODriveMotorState:
    """Return a stable read-only snapshot of one motor's observable state."""
    return ODriveMotorState(
        axis_id=getattr(motor, "axis_id", 0),
        controller_reboot_axis=getattr(motor, "controller_reboot_axis", None),
        current_state=getattr(motor, "current_state", MotorState.UNDEFINED),
        axis_error=getattr(motor, "axis_error", 0),
        current_position=getattr(motor, "current_position", None),
        current_velocity=getattr(motor, "current_velocity", None),
        last_heartbeat_time=getattr(motor, "last_heartbeat_time", None),
        last_encoder_estimate_time=getattr(motor, "last_encoder_estimate_time", None),
        motor_error=getattr(motor, "motor_error", 0),
        encoder_error=getattr(motor, "encoder_error", 0),
        sensorless_error=getattr(motor, "sensorless_error", 0),
        controller_error=getattr(motor, "controller_error", 0),
        motor_error_flag=getattr(motor, "motor_error_flag", False),
        encoder_error_flag=getattr(motor, "encoder_error_flag", False),
        sensorless_error_flag=getattr(motor, "sensorless_error_flag", False),
        controller_error_flag=getattr(motor, "controller_error_flag", False),
    )


@device_action(ctx)
def set_position_bounds(motor: ODriveMotor, minimum: float, maximum: float) -> None:
    """Set validated raw position bounds for an actuator-owned motor."""
    if motor.position_min is not None or motor.position_max is not None:
        raise ValueError(
            "actuator-referenced ODrive motors may not define raw position bounds"
        )
    motor.position_min, motor.position_max = sorted((minimum, maximum))


@device_action(ctx)
def set_target_position(
    motor: ODriveMotor,
    position: float,
    velocity_ff: float = 0.0,
    torque_ff: float = 0.0,
    *,
    auto_arm: bool = True,
) -> bool:
    """Select position mode and send a target, optionally entering closed loop."""
    if not all(math.isfinite(v) for v in (position, velocity_ff, torque_ff)):
        return False
    if motor.position_min is not None and position < motor.position_min:
        if motor.strict_bounds:
            logger.error(
                "Attempting to set position on motor %s past lower bounds in strict "
                "bounds mode. This can be turned off by setting strict_bounds to "
                "False in pinconfig.json.",
                motor.axis_id,
            )
            return False
        logger.warning(
            "Attempting to set position on motor %s past lower bounds.", motor.axis_id
        )
        position = motor.position_min
    elif motor.position_max is not None and position > motor.position_max:
        if motor.strict_bounds:
            logger.error(
                "Attempting to set position on motor %s past upper bounds in strict "
                "bounds mode. This can be turned off by setting strict_bounds to "
                "False in pinconfig.json.",
                motor.axis_id,
            )
            return False
        logger.warning(
            "Attempting to set position on motor %s past upper bounds.", motor.axis_id
        )
        position = motor.position_max
    return _send_motion(
        motor,
        "Set_Input_Pos",
        {"Input_Pos": position, "Vel_FF": velocity_ff, "Torque_FF": torque_ff},
        (ControlMode.POSITION_CONTROL, InputMode.TRAP_TRAJ),
        auto_arm=auto_arm,
    )


def has_fault(motor: ODriveMotor | ODriveMotorState) -> bool:
    """Check axis and detailed fault state without sending a request."""
    return any(
        getattr(motor, key, 0)
        for key in (
            "axis_error",
            "motor_error",
            "encoder_error",
            "sensorless_error",
            "controller_error",
            "motor_error_flag",
            "encoder_error_flag",
            "sensorless_error_flag",
            "controller_error_flag",
        )
    )


def _send_motion(
    motor: ODriveMotor,
    command: str,
    values: dict[str, float],
    modes: tuple[ControlMode, InputMode],
    *,
    auto_arm: bool,
) -> bool:
    """Select mode and enable motion, sending idle-axis targets after state 8."""
    control_mode, input_mode = modes
    now = time.monotonic()
    allowed = (
        (MotorState.IDLE, MotorState.CLOSED_LOOP_CONTROL)
        if auto_arm
        else (MotorState.CLOSED_LOOP_CONTROL,)
    )
    if (
        motor.current_state not in allowed
        or has_fault(motor)
        or motor.last_heartbeat_time is None
        or not 0 <= now - motor.last_heartbeat_time <= motor.heartbeat_timeout_seconds
        or motor.last_encoder_estimate_time is None
        or not 0
        <= now - motor.last_encoder_estimate_time
        <= motor.encoder_timeout_seconds
        or motor.current_position is None
        or not math.isfinite(motor.current_position)
        or motor.current_velocity is None
        or not math.isfinite(motor.current_velocity)
    ):
        logger.error(
            "Motion rejected for axis %s: unavailable, busy, faulted or stale",
            motor.axis_id,
        )
        return False
    pending = motor.last_motion_arm_request_time
    if (
        motor.current_state == MotorState.IDLE
        and pending is not None
        and now - pending > motor.motor_arm_timeout_seconds
    ):
        set_axis_state(motor, MotorState.IDLE)
        logger.error("Axis %s did not confirm closed loop", motor.axis_id)
        return False
    if motor.current_state == MotorState.IDLE and pending is not None:
        motor.pending_motion = (command, values, modes)
        return True
    # CANSimple mode updates reset the position input, and entering closed loop
    # resets it again (ODrive fw-v0.5.6 controller.cpp / axis.cpp). Select mode
    # before the target; defer idle-axis targets until a closed-loop heartbeat.
    sent = True
    if (
        auto_arm
        or not motor.controller_mode_configured
        or motor.control_mode != control_mode
        or motor.input_mode != input_mode
    ):
        sent = set_controller_mode(motor, control_mode, input_mode)
    if sent and motor.current_state == MotorState.IDLE:
        if not auto_arm:
            return False
        # Velocity input survives entry to closed loop. Zero its old value first.
        if control_mode == ControlMode.VELOCITY_CONTROL:
            sent = send_message(
                motor, "Set_Input_Vel", {"Input_Vel": 0.0, "Input_Torque_FF": 0.0}
            )
        if sent:
            motor.pending_motion = (command, values, modes)
            sent = set_axis_state(motor, MotorState.CLOSED_LOOP_CONTROL)
    elif sent:
        sent = send_message(motor, command, values)
    if not sent:
        set_axis_state(motor, MotorState.IDLE)
    return sent


@device_action(ctx)
def hold_current_position(motor: ODriveMotor) -> bool:
    """Command the measured position as a no-motion hold before arming.

    The measured encoder position may be outside logical command bounds before
    hardware zeroing. This action intentionally bypasses those target bounds,
    but it never accepts a caller-provided position.
    """
    if motor.current_position is None:
        logger.error("Cannot hold motor %s without encoder feedback", motor.axis_id)
        return False
    return send_message(
        motor,
        "Set_Input_Pos",
        {
            "Input_Pos": motor.current_position,
            "Vel_FF": 0.0,
            "Torque_FF": 0.0,
        },
    )


@device_action(ctx)
def set_position_control_velocity(
    motor: ODriveMotor,
    velocity_ff: float = 0.0,
) -> bool:
    logger.info("Setting position control velocity")
    return send_message(
        motor,
        "Set_Input_Pos",
        {
            "Input_Pos": ControlMode.POSITION_CONTROL,
            "Vel_FF": velocity_ff,
            "Torque_FF": 0.0,
        },
    )


@device_action(ctx)
def set_trajectory_velocity(motor: ODriveMotor, velocity: float) -> bool:
    logger.info("Setting trajectory velocity")
    sent = send_message(motor, "Set_Traj_Vel_Limit", {"Traj_Vel_Limit": velocity})
    if sent:
        motor.trajectory_velocity_limit = velocity
    return sent


@device_action(ctx)
def set_trajectory_accel(
    motor: ODriveMotor, accel: float, decel: float | None = None
) -> bool:
    logger.info("Setting trajectory acceleration")
    deceleration = decel or accel
    sent = send_message(
        motor,
        "Set_Traj_Accel_Limits",
        {"Traj_Accel_Limit": accel, "Traj_Decel_Limit": deceleration},
    )
    if sent:
        motor.trajectory_acceleration_limit = accel
        motor.trajectory_deceleration_limit = deceleration
    return sent


@device_action(ctx)
def get_trajectory_limits(
    motor: ODriveMotor,
) -> tuple[float | None, float | None, float | None]:
    """Return last successfully sent (velocity, acceleration, deceleration).

    CANSimple cannot read saved trap-traj configuration back from the
    drive, so this verifies what Foundation sent, not drive state.
    """
    return (
        motor.trajectory_velocity_limit,
        motor.trajectory_acceleration_limit,
        motor.trajectory_deceleration_limit,
    )


@device_action(ctx)
def set_target_velocity(
    motor: ODriveMotor,
    velocity: float,
    torque_ff: float = 0.0,
    *,
    auto_arm: bool = True,
) -> bool:
    """Select velocity/ramp mode without changing the configured ramp rate."""
    logger.info("Setting target velocity to %s", velocity)
    if not all(math.isfinite(v) for v in (velocity, torque_ff)):
        return False
    return _send_motion(
        motor,
        "Set_Input_Vel",
        {"Input_Vel": velocity, "Input_Torque_FF": torque_ff},
        (ControlMode.VELOCITY_CONTROL, InputMode.VEL_RAMP),
        auto_arm=auto_arm,
    )


@device_action(ctx)
def stop(motor: ODriveMotor) -> None:
    logger.info("Stopping motor(Axis: %s)", motor.axis_id)
    if motor.current_state != MotorState.CLOSED_LOOP_CONTROL:
        return
    match motor.control_mode:
        case ControlMode.POSITION_CONTROL:
            if motor.current_position is not None:
                set_target_position(motor, motor.current_position, auto_arm=False)
        case ControlMode.VELOCITY_CONTROL:
            set_target_velocity(motor, 0, auto_arm=False)


@device_action(ctx)
def get_current_position(motor: ODriveMotor) -> float | None:
    logger.info("Getting current position of motor(Axis: %s)", motor.axis_id)
    return motor.current_position


@device_action(ctx)
def get_position_limits(motor: ODriveMotor) -> list[float | None]:
    logger.info("Getting position limits of motor(Axis: %s)", motor.axis_id)
    return [motor.position_min, motor.position_max]


@device_action(ctx)
def get_current_velocity(motor: ODriveMotor) -> float | None:
    logger.info("Getting current velocity of motor(Axis: %s)", motor.axis_id)
    return motor.current_velocity


# These are safety limits set by the hardware team. DO NOT CHANGE THESE LIMITS.
# @device_action(ctx)
# def set_limits(motor: ODriveMotor, velocity_limit: float, current_limit: float) ->
# bool:
#     """Set the velocity and current limits for this motor
#     Consider changing the motor's config instead of using this function"""
# return send_message(motor, "Set_Limits", {'Velocity_Limit': velocity_limit,
# 'Current_Limit': current_limit})


@device_action(ctx)
def request_set_state(motor: ODriveMotor, state: MotorState) -> bool:
    """Set the state of the motor
    Motor will not recieve position/velocity input if not set to CLOSED_LOOP_CONTROL"""
    logger.info("Setting state of motor(Axis: %s) to %s", motor.axis_id, state)
    return send_message(motor, "Set_Axis_State", {"Axis_Requested_State": state})


@device_action(ctx)
def get_state(motor: ODriveMotor) -> MotorState:
    """Returns the most recent state reported by the motor."""
    logger.info("Getting state of motor(Axis: %s)", motor.axis_id)
    return motor.current_state


@device_action(ctx)
def set_controller_mode(
    motor: ODriveMotor,
    new_control_mode: ControlMode | None = None,
    new_input_mode: InputMode | None = None,
) -> bool:
    control_mode = motor.control_mode if new_control_mode is None else new_control_mode
    input_mode = motor.input_mode if new_input_mode is None else new_input_mode
    if control_mode != ControlMode.POSITION_CONTROL and (
        motor.position_min is not None or motor.position_max is not None
    ):
        logger.warning(
            "Motor %s has position limits, but is being set to non-position control. "
            "Position limits can not be enforced under non-position control.",
            motor.axis_id,
        )
    res = send_message(
        motor,
        "Set_Controller_Mode",
        {
            "Control_Mode": control_mode,
            "Input_Mode": input_mode,
        },
    )
    if res:
        motor.control_mode = control_mode
        motor.input_mode = input_mode
        motor.controller_mode_configured = True
    return res


@device_action(ctx)
def clear_error_message(motor: ODriveMotor) -> bool:
    result = send_message(motor, "Clear_Errors", {})
    if result:
        motor.motor_error = 0
        motor.encoder_error = 0
        motor.sensorless_error = 0
        motor.controller_error = 0
    return result


@device_action(ctx)
def request_error_details(motor: ODriveMotor) -> bool:
    """Request detailed CANSimple 0.5.6 errors indicated by the heartbeat."""
    message_names = []
    if motor.motor_error_flag:
        message_names.append("Get_Motor_Error")
    if motor.encoder_error_flag:
        message_names.append("Get_Encoder_Error")
    if motor.sensorless_error_flag:
        message_names.append("Get_Sensorless_Error")
    if motor.controller_error_flag:
        message_names.append("Get_Controller_Error")
    result = True
    for name in message_names:
        result = request_message(motor, name) and result
    return result


@device_action(ctx)
def get_control_mode(motor: ODriveMotor) -> ControlMode:
    return motor.control_mode


@device_action(ctx)
def get_input_mode(motor: ODriveMotor) -> InputMode:
    return motor.input_mode


@device_action(ctx)
def send_message(
    motor: ODriveMotor, msg_name: str, data: Mapping[str, SignalValue]
) -> bool:
    msg = ODRIVE_CAN_DB.get_message_by_name(msg_name)
    msg_id = msg.frame_id | motor.axis_id << COMMAND_BITS
    encoded_data = msg.encode(data)
    return can_actions.send_message(motor.bus, msg_id, encoded_data)


@device_action(ctx)
def request_message(motor: ODriveMotor, msg_name: str) -> bool:
    msg = ODRIVE_CAN_DB.get_message_by_name(msg_name)
    msg_id = msg.frame_id | motor.axis_id << COMMAND_BITS
    return can_actions.request_message(motor.bus, msg_id, msg.length)


@device_action(ctx)
def reboot(motor: ODriveMotor) -> bool:
    return send_message(motor, "Reboot", {})


@device_action(ctx)
def hold_after_fault(motor: ODriveMotor) -> bool:
    """Cancel queued motion and hold measured position, without arming or limits."""
    motor.pending_motion = None
    motor.last_motion_arm_request_time = None
    return _send_motion(
        motor,
        "Set_Input_Pos",
        {
            "Input_Pos": cast("float", motor.current_position),
            "Vel_FF": 0.0,
            "Torque_FF": 0.0,
        },
        (ControlMode.POSITION_CONTROL, InputMode.TRAP_TRAJ),
        auto_arm=False,
    )


@device_action(ctx)
def set_axis_state(motor: ODriveMotor, state: MotorState) -> bool:
    logger.info("Motor %s is being set to state %s", motor.axis_id, state)
    if state != MotorState.CLOSED_LOOP_CONTROL:
        motor.pending_motion = None
        motor.last_motion_arm_request_time = None
    sent = send_message(motor, "Set_Axis_State", {"Axis_Requested_State": state})
    if sent:
        motor.last_motion_arm_request_time = (
            time.monotonic() if state == MotorState.CLOSED_LOOP_CONTROL else None
        )
    return sent


# endregion


@device_action(ctx)
def set_controller_gains(
    motor: ODriveMotor, position: float, velocity: float, integrator: float
) -> bool:
    """ODrive 0.5.6 cascaded position/velocity gains; no mode or arming changes."""
    if any(not math.isfinite(v) or v < 0 for v in (position, velocity, integrator)):
        raise ValueError("controller gains must be finite and nonnegative")
    return send_message(motor, "Set_Pos_Gain", {"Pos_Gain": position}) and send_message(
        motor,
        "Set_Vel_Gains",
        {"Vel_Gain": velocity, "Vel_Integrator_Gain": integrator},
    )
