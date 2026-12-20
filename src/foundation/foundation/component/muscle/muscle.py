import logging
from dataclasses import dataclass
from typing import TypedDict

from state_management import (
    create_generic_context,
    device,
    device_action,
    device_parser,
)

from .pneumatics import pressure_actions, valve_actions

logger = logging.getLogger(__name__)


@device
@dataclass
class MuscleObj:
    """Pneumatic muscle: pressure sensor and valve by name."""

    pressure: pressure_actions.Pressure
    valve: valve_actions.Valve
    pressure_threshold: float = 0.3

    def __getitem__(self, key: str) -> object:
        return getattr(self, key)

    def __setitem__(self, key: str, value: object) -> None:
        setattr(self, key, value)


ctx = create_generic_context("muscle", (MuscleObj))


class _MuscleConfig(TypedDict, total=False):
    # Identifier strings for the pressure sensor and valve.
    pressure: str
    valve: str
    pressure_threshold: float


@device_parser(ctx)
def parse_muscle(data: _MuscleConfig) -> MuscleObj:
    """Parse a muscle from a dictionary.

    Args:
        data (dict): the dictionary to parse

    Returns:
        (Muscle) the parsed muscle
    """
    return MuscleObj(**data)


@device_action(ctx)
def contract(muscle: MuscleObj) -> bool:
    """Contract a muscle.

    Args:
        muscle (Muscle): the muscle to contract
        check (callable): the function to check the pressure (default: is_pressure_ok
        from pressure_actions)

    Returns:
        True if the muscle was contracted, False otherwise
    """
    logger.info("Contracting muscle %s", muscle)
    if pressure_actions.lt(muscle.pressure, muscle.pressure_threshold):
        logger.warning(
            "%s: Pressure check failed, cannot contract muscle", muscle.pressure
        )
        return False
    valve_actions.turn_valve_on(muscle.valve)
    return True


@device_action(ctx)
def relax(muscle: MuscleObj) -> bool:
    """Relax a muscle.

    Args:
        muscle (Muscle): the muscle to relax
        check (callable): the function to check the state of the valve (default:
        get_valve_state from valve_actions)

    Returns:
        True if the muscle was relaxed, False otherwise
    """
    logger.info("relaxing muscle %s", muscle)
    if not valve_actions.get_valve_state(muscle.valve):
        logger.warning(
            "%s: Valve check failed, Muscle is already relaxed", muscle.valve
        )
        return False
    valve_actions.turn_valve_off(muscle.valve)
    return True


@device_action(ctx)
def toggle_muscle_state(muscle: MuscleObj) -> bool:
    """Toggle a muscle.

    Args:
        muscle (Muscle): the muscle to toggle

    Returns:
        True if the muscle was toggled, False otherwise
    """
    is_contracted = valve_actions.get_valve_state(muscle.valve)
    if is_contracted:
        return relax(muscle)
    return contract(muscle)
