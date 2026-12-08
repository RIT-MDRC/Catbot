import logging
from dataclasses import dataclass

from gpiozero import DigitalOutputDevice
from state_management import (
    create_generic_context,
    device,
    device_action,
    device_parser,
    identifier,
)
from state_management.generic_devices.generic_devices import AnalogInputDevice

from .pneumatics import pressure_actions, valve_actions


@device
@dataclass
class MuscleObj:
    """
    Args:
        pressure (str): the name of the pressure sensor
        valve (str): the name of the valve
    """

    pressure: AnalogInputDevice = identifier(pressure_actions.ctx)  # noqa: RUF009 - framework parser identifier
    valve: DigitalOutputDevice = identifier(valve_actions.ctx)  # noqa: RUF009 - framework parser identifier
    pressure_threshold: int = 0.3

    def __getitem__(self, key):
        return getattr(self, key)

    def __setitem__(self, key, value):
        setattr(self, key, value)


ctx = create_generic_context("muscle", (MuscleObj))


@device_parser(ctx)
def parse_muscle(data: dict) -> MuscleObj:
    """
    Parse a muscle from a dictionary.

    Args:
        data (dict): the dictionary to parse

    Returns:
        (Muscle) the parsed muscle
    """
    return MuscleObj(**data)


@device_action(ctx)
def contract(muscle: MuscleObj) -> bool:
    """
    Contract a muscle.

    Args:
        muscle (Muscle): the muscle to contract
        check (callable): the function to check the pressure (default: is_pressure_ok from pressure_actions)

    Returns:
        True if the muscle was contracted, False otherwise
    """
    logging.getLogger(__name__).info("Contracting muscle %s", muscle)
    if pressure_actions.lt(muscle.pressure, muscle.pressure_threshold):
        logging.getLogger(__name__).warning(
            f"{muscle.pressure}: Pressure check failed, cannot contract muscle"
        )
        return False
    valve_actions.turn_valve_on(muscle.valve)
    return True


@device_action(ctx)
def relax(muscle: MuscleObj) -> bool:
    """
    Relax a muscle.

    Args:
        muscle (Muscle): the muscle to relax
        check (callable): the function to check the state of the valve (default: get_valve_state from valve_actions)

    Returns:
        True if the muscle was relaxed, False otherwise
    """
    logging.getLogger(__name__).info("relaxing muscle %s", muscle)
    if not valve_actions.get_valve_state(muscle.valve):
        logging.getLogger(__name__).warning(
            f"{muscle.valve}: Valve check failed, Muscle is already relaxed"
        )
        return False
    valve_actions.turn_valve_off(muscle.valve)
    return True


@device_action(ctx)
def toggle_muscle_state(muscle: MuscleObj) -> bool:
    """
    Toggle a muscle.

    Args:
        muscle (Muscle): the muscle to toggle

    Returns:
        True if the muscle was toggled, False otherwise
    """
    is_contracted = valve_actions.get_valve_state(muscle.valve)
    if is_contracted:
        return relax(muscle)
    return contract(muscle)
