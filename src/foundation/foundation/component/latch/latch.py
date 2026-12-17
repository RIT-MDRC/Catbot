import logging
from dataclasses import dataclass, field
from time import sleep

from state_management import (
    create_generic_context,
    device,
    device_parser,
    output_device_ctx,
    register_device,
)
from state_management.utils.device_mock import value_change

from .pin import latch_pin_actions

USE = False
ENABLE_DURATION = 0.1


# helper method to convert an integer to a bitfield
# used for converting address of the devices hooked on the latch to a bitfield
# returns a list of 1s and 0s
def bitfield(n: int, length: int = 3) -> float:
    res = [1 if digit == "1" else 0 for digit in f"{n:b}"]
    return [0] * (length - len(res)) + res


class VirtualDigitalOutputDevice:
    _value: int
    latch: "Latch"

    def __init__(self, latch: "Latch", addr: int) -> None:
        self.latch = latch
        self.addr = addr
        self._value = 0
        self.pin = addr  # debugging purposes

    @value_change
    def on(self) -> None:
        self.value = 1

    @value_change
    def off(self) -> None:
        self.value = 0

    @value_change
    def toggle(self) -> None:
        new_val = 1 - self._value
        self.value = new_val

    def set_value(self, value: float) -> None:
        logging.getLogger(__name__).info("setting VirtualDigitalOutputDevice value")
        if self._value == value:
            return
        self.latch.set(self.addr, value)
        # this might need to change in the future as it might need to be check if the
        # latch has actually switched state
        self._value = value

    @property
    def value(self) -> bool:
        return self._value

    @value.setter
    def value(self, value: int) -> None:
        if value not in [0, 1]:
            msg = "Value must be 0 or 1"
            raise ValueError(msg)
        self.set_value(value)

    def __repr__(self) -> str:
        return f"VirtualDigitalOutputDevice(pin={self.pin}, value={self._value})"


@device
@dataclass
class Latch:
    pins: dict[str, int]
    data: latch_pin_actions.DataPin
    enab: latch_pin_actions.EnabPin
    addr_1: latch_pin_actions.AddrPin
    addr_2: latch_pin_actions.AddrPin
    addr_3: latch_pin_actions.AddrPin
    queue: list[tuple[str, int]] = field(default_factory=list)
    lock: bool = False
    _identifier: str = field(default="latch")

    def set(self, addr: str, state: int) -> None:
        self.queue.append((addr, state))
        if not self.lock:
            self.process_queue()

    def process_queue(self) -> None:
        logging.getLogger(__name__).info("Processing Queue on the latch")
        self.lock = True
        while len(self.queue) > 0:
            addr, new_state = self.queue.pop(0)
            self._set_one_device(addr, new_state)
            # not using asyncio.sleep because real output devices are not async
        self.lock = False

    def _set_one_device(self, addr: int, new_state: bool) -> None:
        b0, b1, b2 = bitfield(addr)
        latch_pin_actions.set_addr(self.addr_1, b0)
        latch_pin_actions.set_addr(self.addr_2, b1)
        latch_pin_actions.set_addr(self.addr_3, b2)
        latch_pin_actions.set_data(self.data, new_state)
        latch_pin_actions.set_enab(self.enab, 0)
        sleep(ENABLE_DURATION)
        latch_pin_actions.set_enab(self.enab, 1)


ctx = create_generic_context("latch", [Latch])


@device_parser(ctx)
def parse_latch(data: dict) -> Latch:
    """Parse a latch from a dictionary.

    Args:
        data (dict): the dictionary to parse

    Returns:
        (Latch) the parsed latch
    """
    latch = Latch(**data)

    if output_device_ctx is None:
        msg = (
            "No output device parser found. Makesure to define output device "
            "before the latch"
        )
        raise ValueError(msg)
    if VirtualDigitalOutputDevice not in output_device_ctx.allowed_classes:
        output_device_ctx.allowed_classes = (
            VirtualDigitalOutputDevice,
            *output_device_ctx.allowed_classes,
        )
    for pin_identifier, addr in latch.pins.items():
        dev_identifier = f"{latch._identifier}.{pin_identifier}"
        virtual_device = VirtualDigitalOutputDevice(latch, addr)
        register_device(output_device_ctx, dev_identifier, virtual_device)

    return latch
