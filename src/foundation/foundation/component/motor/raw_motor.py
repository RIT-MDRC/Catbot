"""
!!!DEPRECATED!!!: This module is deprecated and will be removed in a future version.

This is a raw motor module that used to be used for motor controller used by pulse width modulation (PWM) and GPIO pins.
Now, it is replaced by odrive motor controller.
@see odrive_motor.py
@see odrive_enums.py
"""

import logging
from dataclasses import dataclass, field
from time import sleep
from typing import Annotated

from gpiozero import DigitalOutputDevice
from state_management import (
    Identifier,
    create_context,
    device,
    device_action,
    device_parser,
)

from .pin import step_pin_action


@device
@dataclass
class RawMotor:
    """A data class for a raw motor."""

    high_duration: float = 0  # seconds but can basically be zero.
    low_duration: float = 0  # seconds but can basically be zero.
    step_pin: Annotated[DigitalOutputDevice, Identifier(step_pin_action.step_ctx)] = (
        field(kw_only=True)
    )
    direction_pin: Annotated[
        DigitalOutputDevice, Identifier(step_pin_action.direction_ctx)
    ] = field(kw_only=True)


ctx = create_context("raw_motor", (RawMotor,))


@device_parser(ctx)
def parse_raw_motor(data: dict) -> RawMotor:
    """Parse a raw motor from a dictionary."""
    return RawMotor(**data)


@device_action(ctx)
def step_1(motor: RawMotor) -> None:
    """Step the motor once."""
    step_pin_action.set_high(motor.step_pin)
    sleep(motor.high_duration)
    step_pin_action.set_low(motor.step_pin)


@device_action(ctx)
def step_n(motor: RawMotor, n: int) -> None:
    """Step the motor n times."""
    logging.getLogger(__name__).info("Stepping motor %d times", n)
    direction = n > 0
    set_dir(motor, int(direction))
    logging.getLogger(__name__).info("successfully switched direction")
    for i in range(abs(n)):
        step_1(motor)
        if i != n - 1:
            sleep(motor.low_duration)


@device_action(ctx)
def set_dir(motor: RawMotor, direction: int) -> None:
    """Switch the motor direction."""
    logging.getLogger(__name__).debug("Switching motor direction")
    step_pin_action.set_direction(motor.direction_pin, direction)
