"""Pure helpers for converting and describing ODrive body state."""

import math
from enum import IntFlag
from typing import TYPE_CHECKING

from component.actuator import actuator_actions
from component.actuator.actuator import Actuator
from component.motor import motor_actions

if TYPE_CHECKING:
    from component.motor.odrive_motor import ODriveMotorState


def encoder_available(
    motor: "ODriveMotorState", now: float, stale_seconds: float
) -> bool:
    """Check raw encoder freshness without performing kinematic conversion."""
    return (
        motor.current_position is not None
        and motor.current_velocity is not None
        and math.isfinite(motor.current_position)
        and math.isfinite(motor.current_velocity)
        and motor.last_encoder_estimate_time is not None
        and 0 <= now - motor.last_encoder_estimate_time <= stale_seconds
    )


def kinematic_values(
    actuator: Actuator | str,
    now: float,
    stale_seconds: float,
    *,
    motor_state: "ODriveMotorState | None" = None,
) -> tuple[bool, float, float]:
    """Convert one captured state; callers sample ``now`` after capturing it."""
    motor_name = actuator if isinstance(actuator, str) else actuator.motor
    motor = (
        motor_actions.get_state_snapshot(motor_name)
        if motor_state is None
        else motor_state
    )
    position, velocity = motor.current_position, motor.current_velocity
    if (
        position is None
        or velocity is None
        or not encoder_available(motor, now, stale_seconds)
    ):
        return False, math.nan, math.nan
    try:
        logical_position = actuator_actions.motor_turns_to_position(actuator, position)
        logical_velocity = actuator_actions.motor_turns_to_velocity(
            actuator,
            velocity,
            position_motor_turns=position,
        )
    except ValueError:
        # Raw feedback can remain fresh while its configured linkage cannot
        # represent it, for example before a correct encoder zero is restored.
        return False, math.nan, math.nan
    if not all(math.isfinite(v) for v in (logical_position, logical_velocity)):
        return False, math.nan, math.nan
    return True, logical_position, logical_velocity


def heartbeat_available(
    motor: "ODriveMotorState | Actuator | str", now: float, stale_seconds: float
) -> bool:
    """Return whether a recent heartbeat has been received."""
    if isinstance(motor, Actuator):
        motor = motor_actions.get_state_snapshot(motor.motor)
    elif isinstance(motor, str):
        motor = motor_actions.get_state_snapshot(motor)
    return (
        motor.last_heartbeat_time is not None
        and now - motor.last_heartbeat_time <= stale_seconds
    )


def flag_messages(value: int, flag_type: type[IntFlag]) -> list[str]:
    """Describe every known flag and preserve any unknown bits."""
    if value == 0:
        return []
    messages = [flag.name for flag in flag_type if flag.value and value & flag.value]
    known_bits = 0
    for flag in flag_type:
        known_bits |= flag.value
    unknown_bits = value & ~known_bits
    if unknown_bits:
        messages.append(f"UNKNOWN_BITS_0x{unknown_bits:x}")
    return messages
