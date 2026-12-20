"""
!!!DEPRECATED!!!: This module is deprecated and will be removed in a future version.

This module is used to control the step pin and direction pin of a motor used by the
raw_motor module.
"""

from typing import Annotated

from gpiozero import DigitalOutputDevice
from state_management import (
    Identifier,
    create_masked_context,
    device_action,
    output_device_ctx,
)

step_ctx = create_masked_context(output_device_ctx, "step_pin")
direction_ctx = create_masked_context(output_device_ctx, "direction_pin")

StepPin = Annotated[DigitalOutputDevice, Identifier(step_ctx)]
DirectionPin = Annotated[DigitalOutputDevice, Identifier(direction_ctx)]


@device_action(step_ctx)
def set_high(step_pin: DigitalOutputDevice) -> None:
    """
    Set the step pin to high

    Args:
        step_pin (DigitalOutputDevice): the step pin to set to high
    """
    step_pin.on()


@device_action(step_ctx)
def set_low(step_pin: DigitalOutputDevice) -> None:
    """
    Set the step pin to low

    Args:
        step_pin (DigitalOutputDevice): the step pin to set to low
    """
    step_pin.off()


@device_action(step_ctx)
def toggle(step_pin: DigitalOutputDevice) -> None:
    """
    Toggle the step pin

    Args:
        step_pin (DigitalOutputDevice): the step pin to toggle
    """
    step_pin.toggle()


@device_action(step_ctx)
def check_direction_high(step_pin: DigitalOutputDevice) -> bool:
    """
    Check if the step pin is high

    Args:
        step_pin (DigitalOutputDevice): the step pin to check
    """
    return step_pin.is_active


@device_action(step_ctx)
def check_direction_low(step_pin: DigitalOutputDevice) -> bool:
    """
    Check if the step pin is low

    Args:
        step_pin (DigitalOutputDevice): the step pin to check
    """
    return not step_pin.is_active


@device_action(step_ctx)
def check_direction_state(step_pin: DigitalOutputDevice) -> bool:
    """
    Check the state of the step pin

    Args:
        step_pin (DigitalOutputDevice): the step pin to check
    """
    return step_pin.value


@device_action(direction_ctx)
def set_direction_high(direction_pin: DigitalOutputDevice) -> None:
    """
    Set the direction pin to low

    Args:
        direction_pin (DigitalOutputDevice): the direction pin to set to low
    """
    direction_pin.on()


@device_action(direction_ctx)
def set_direction_low(direction_pin: DigitalOutputDevice) -> None:
    """
    Set the direction pin to low

    Args:
        direction_pin (DigitalOutputDevice): the direction pin to set to low
    """
    direction_pin.off()


@device_action(direction_ctx)
def toggle_direction(direction_pin: DigitalOutputDevice) -> None:
    """
    Toggle the direction pin

    Args:
        direction_pin (DigitalOutputDevice): the direction pin to toggle
    """
    direction_pin.toggle()


@device_action(direction_ctx)
def set_direction(direction_pin: DigitalOutputDevice, direction: int) -> None:
    """
    Set the direction of the direction pin

    Args:
        direction_pin (DigitalOutputDevice): the direction pin to set
        direction (bool): the direction to set
    """
    direction_pin.value = direction


# Preserve the registered step actions before binding the direction actions.
_check_step_high = check_direction_high
_check_step_low = check_direction_low


@device_action(direction_ctx)
def check_direction_high(direction_pin: DigitalOutputDevice) -> bool:
    """
    Check if the direction pin is high

    Args:
        direction_pin (DigitalOutputDevice): the direction pin to check
    """
    return direction_pin.is_active


@device_action(direction_ctx)
def check_direction_low(direction_pin: DigitalOutputDevice) -> bool:
    """
    Check if the direction pin is low

    Args:
        direction_pin (DigitalOutputDevice): the direction pin to check
    """
    return not direction_pin.is_active
