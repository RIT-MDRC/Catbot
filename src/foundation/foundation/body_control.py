"""Validation helpers for sparse logical actuator position commands."""

import math
from collections.abc import Collection, Mapping

from component.actuator import actuator_actions
from component.actuator.actuator import Actuator
from component.motor import motor_actions
from component.motor.odrive_enums import MotorState


def validate_trajectory_caps(operation: str, value: float, accel_value: float) -> None:
    """Validate trajectory_cap speed/acceleration caps for an operation."""
    if operation == "trajectory_cap":
        if not math.isfinite(value) or value <= 0:
            msg = "trajectory_cap requires a finite positive speed cap"
            raise ValueError(msg)
        if accel_value != 0.0 and (not math.isfinite(accel_value) or accel_value <= 0):
            msg = "trajectory_cap acceleration cap must be finite and positive"
            raise ValueError(msg)
    elif value != 0.0:
        msg = "Motor command value is only used by trajectory_cap"
        raise ValueError(msg)
    elif accel_value != 0.0:
        msg = "Motor command accel_value is only used by trajectory_cap"
        raise ValueError(msg)


def validate_motor_command(
    names: list[str], configured: Collection[str], operation: str, state: int
) -> None:
    """Validate an immediate command batch before touching hardware."""
    if (
        not names
        or len(names) != len(set(names))
        or any(n not in configured for n in names)
    ):
        msg = "Motor command requires unique configured actuator names"
        raise ValueError(msg)
    if operation not in {
        "idle",
        "emergency",
        "fault_stop",
        "recover",
        "clear_errors",
        "trajectory",
        "trajectory_cap",
        "trajectory_default",
        "hold",
        "state",
    }:
        msg = "Unknown immediate motor operation"
        raise ValueError(msg)
    if operation == "state" and state not in {
        int(MotorState.IDLE),
        int(MotorState.CLOSED_LOOP_CONTROL),
        int(MotorState.HOMING),
        int(MotorState.MOTOR_CALIBRATION),
        int(MotorState.FULL_CALIBRATION_SEQUENCE),
    }:
        msg = "Unsupported explicit motor state"
        raise ValueError(msg)


def actuators_by_axis_id(
    actuators: Mapping[str, Actuator],
) -> list[tuple[str, Actuator]]:
    """Return configured actuators in deterministic CAN axis-ID order."""
    ordered = sorted(
        actuators.items(),
        key=lambda item: (
            motor_actions.get_state_snapshot(item[1].motor).axis_id,
            item[0],
        ),
    )
    axis_ids = [
        motor_actions.get_state_snapshot(actuator.motor).axis_id
        for _, actuator in ordered
    ]
    if len(axis_ids) != len(set(axis_ids)):
        msg = "Configured ODrive CAN axis IDs must be unique"
        raise ValueError(msg)
    return ordered


def actuator_names_by_axis_id(actuator_names: Collection[str]) -> list[str]:
    """Return configured actuator names in deterministic CAN axis-ID order."""
    ordered = sorted(
        actuator_names,
        key=lambda name: (motor_actions.get_state_snapshot(name).axis_id, name),
    )
    axis_ids = [motor_actions.get_state_snapshot(name).axis_id for name in ordered]
    if len(axis_ids) != len(set(axis_ids)):
        msg = "Configured ODrive CAN axis IDs must be unique"
        raise ValueError(msg)
    return ordered


def prepare_position_targets(
    actuator_names: list[str],
    positions_degrees: list[float],
    actuators: Mapping[str, Actuator] | Collection[str],
    ready_actuator_names: set[str],
) -> list[tuple[str, float]]:
    """Validate a sparse command completely before returning logical targets."""
    if not actuator_names:
        msg = "Position command must name at least one actuator"
        raise ValueError(msg)
    if len(actuator_names) != len(positions_degrees):
        msg = "actuator_names and positions_degrees must have the same length"
        raise ValueError(msg)
    if len(actuator_names) != len(set(actuator_names)):
        msg = "Position command contains duplicate actuator names"
        raise ValueError(msg)

    targets = []
    for name, degrees in zip(actuator_names, positions_degrees, strict=True):
        if name not in actuators:
            msg = f'Unknown actuator "{name}"'
            raise ValueError(msg)
        actuator: Actuator | str
        if isinstance(actuators, Mapping):
            actuator = actuators[name]
            motor_name = actuator.motor
        else:
            actuator = name
            motor_name = name
        if name not in ready_actuator_names:
            msg = f'Actuator "{name}" is not ready for position control'
            raise ValueError(msg)
        motor = motor_actions.get_state_snapshot(motor_name)
        if motor.axis_error:
            msg = f'Actuator "{name}" has ODrive axis error 0x{motor.axis_error:x}'
            raise ValueError(msg)
        if not math.isfinite(degrees):
            msg = f'Actuator "{name}" has a non-finite position'
            raise ValueError(msg)

        try:
            actuator_actions.validate_target_position(actuator, degrees)
        except ValueError as error:
            msg = f'Actuator "{name}" {error}'
            raise ValueError(msg) from error
        targets.append((name, degrees))

    return targets
