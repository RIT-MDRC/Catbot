"""
!!!DEPRECATED!!!: This module is deprecated and will be removed in a future version.

This module is used to control the step pin and direction pin of a motor used by the
raw_motor module.
"""

import logging

from gpiozero import PWMOutputDevice
from state_management import create_masked_context, device_action, pwm_output_device_ctx

logger = logging.getLogger(__name__)

ctx = create_masked_context(pwm_output_device_ctx, "speed_pin")


@device_action(ctx)
def get(speed_pin: PWMOutputDevice) -> float:
    """
    Get the current PWM output

    Args:
        speed_pin (PWMOutputDevice): the device to get the speed of
    """
    return speed_pin.value


@device_action(ctx)
def set_speed(speed_pin: PWMOutputDevice, speed: int) -> float:
    """
    Set the PWM outout to be the absolute number of the speed value

    Args:
        speed_pin (PWMOutputDevice): the device to set the speed of
        speed (int): the speed value to set. The code will take an absolute value of the
        speed
    """
    logger.info("Setting speed device to %s", speed)
    speed_pin.value = abs(speed)
    return get(speed_pin)


@device_action(ctx)
def stop(speed_pin: PWMOutputDevice) -> float:
    """
    Stop the PWM output

    Args:
        speed_pin (PWMOutputDevice): the device to stop sending PWM output
    """
    speed_pin.off()
    return get(speed_pin)


@device_action(ctx)
def check_speed(speed_pin: PWMOutputDevice, speed: float) -> bool:
    return speed_pin.value == speed
