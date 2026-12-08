import logging
from collections.abc import Callable

from gpiozero import CPUTemperature
from interval import is_dev, set_interval


def make_cpu() -> CPUTemperature:
    return CPUTemperature()


def setup_cpu(update_func: Callable | None = None):
    if is_dev():
        print("dev environment detected: terminating cpu temp")
        logging.getLogger(__name__).info(
            "dev environment detected: terminating cpu temp"
        )
        return
    cpu = make_cpu()
    set_interval(lambda: update_func(cpu.temperature), 1)
