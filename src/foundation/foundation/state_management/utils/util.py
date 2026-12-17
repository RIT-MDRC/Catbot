import json
import logging
import os
from collections.abc import Callable
from pathlib import Path

from dotenv import load_dotenv
from gpiozero import DigitalInputDevice, DigitalOutputDevice, PWMOutputDevice

from .device_mock import (
    FakeDigitalInputDevice,
    FakeDigitalOutputDevice,
    FakePWMOutputDevice,
)


def is_dev() -> bool:
    """Check if the environment is set to development.

    :return: True if the environment is set to development, False otherwise
    """
    res = load_dotenv(".env")
    config_data = os.environ
    if config_data is None and res is False:
        msg = "No config file found. Create a .env file in src/raspi"
        raise ValueError(msg)
    return config_data.get("ENV") == "dev"


def create_input_device(
    pin: int, on_dev: Callable | None = None
) -> DigitalInputDevice | FakeDigitalInputDevice:
    """Create a new input device.

    :param pin: the pin number of the device
    :return: the device object
    """
    if is_dev():
        logging.getLogger(__name__).info("dev environment detected")
        logging.getLogger(__name__).info("mocking input device for pin %s", pin)
        obj = FakeDigitalInputDevice(pin)
    else:
        obj = DigitalInputDevice(pin)
    return obj


def create_output_device(
    pin: int, on_dev: Callable | None = None
) -> DigitalOutputDevice | FakeDigitalOutputDevice:
    """Create a new output device.

    :param pin: the pin number of the device
    :return: the device class
    """
    if is_dev():
        logging.getLogger(__name__).info("dev environment detected")
        logging.getLogger(__name__).info("mocking output device for pin %s", pin)
        obj = FakeDigitalOutputDevice(pin)
        if on_dev is not None:
            on_dev(obj)
    else:
        obj = DigitalOutputDevice(pin)
    return obj


def create_dataclass(dataclass: object, data: dict) -> object:
    for key in data:
        k = key.split("_")[-1]
        dataclass[k] = key
    return dataclass


def create_pwm_device(
    pin: int, on_dev: Callable | None = None
) -> FakePWMOutputDevice | PWMOutputDevice:
    """Create a new output device.

    :param pin: the pin number of the device
    :return: the device class
    """
    if is_dev():
        logging.getLogger(__name__).info("dev environment detected")
        logging.getLogger(__name__).info("mocking output device for pin %s", pin)
        obj = FakePWMOutputDevice(pin)
        if on_dev is not None:
            on_dev(obj)
    else:
        obj = PWMOutputDevice(pin)
    return obj


def get_pinconfig(filepath: str = "src/raspi/pinconfig.json") -> dict:
    """Get the pin configuration from a JSON file.

    :param filepath: the path to the JSON file
    :return: the pin configuration
    """
    with Path(filepath).open() as file:
        return json.load(file)
