import logging
from dataclasses import dataclass, field
from time import sleep
from typing import TypedDict

from state_management import (
    Context,
    create_generic_context,
    device,
    device_parser,
    output_device_ctx,
    register_device,
)
from state_management.utils.device_mock import value_change

from .pin import latch_pin_actions

logger = logging.getLogger(__name__)

USE = False
ENABLE_DURATION = 0.1


# helper method to convert an integer to a bitfield
# used for converting address of the devices hooked on the latch to a bitfield
# returns a list of 1s and 0s
def bitfield(n: int, length: int = 3) -> list[int]:
    res = [1 if digit == "1" else 0 for digit in f"{n:b}"]
    return [0] * (length - len(res)) + res


class VirtualDigitalOutputDevice:
    _value: int
    latch: "Latch"
    addr: int
    pin: int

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

    def set_value(self, value: int) -> None:
        logger.info("setting VirtualDigitalOutputDevice value")
        if self._value == value:
            return
        self.latch.set(self.addr, value)
        self._value = value

    @property
    def value(self) -> int:
        return self._value

    @value.setter
    def value(self, value: int) -> None:
        if value not in [0, 1]:
            raise ValueError("Value must be 0 or 1")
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
    queue: list[tuple[int, int]] = field(default_factory=list)
    lock: bool = False
    _identifier: str = field(default="latch")

    @property
    def identifier(self) -> str:
        return self._identifier

    def set(self, addr: int, state: int) -> None:
        self.queue.append((addr, state))
        if not self.lock:
            self.process_queue()

    def process_queue(self) -> None:
        logger.info("Processing Queue on the latch")
        self.lock = True
        while len(self.queue) > 0:
            addr, new_state = self.queue.pop(0)
            self._set_one_device(addr, new_state)
            # not using asyncio.sleep because real output devices are not async
        self.lock = False

    def _set_one_device(self, addr: int, new_state: int) -> None:
        b0, b1, b2 = bitfield(addr)
        latch_pin_actions.set_addr(self.addr_1, b0)
        latch_pin_actions.set_addr(self.addr_2, b1)
        latch_pin_actions.set_addr(self.addr_3, b2)
        latch_pin_actions.set_data(self.data, new_state)
        latch_pin_actions.set_enab(self.enab, 0)
        sleep(ENABLE_DURATION)
        latch_pin_actions.set_enab(self.enab, 1)


ctx = create_generic_context("latch", [Latch])


class _LatchConfig(TypedDict, total=False):
    pins: dict[str, int]
    # Identifier strings, or raw pin numbers parse_latch resolves
    # to identifiers (see test_device_identifier).
    data: int | str
    enab: int | str
    addr_1: int | str
    addr_2: int | str
    addr_3: int | str
    queue: list[tuple[int, int]]
    lock: bool
    _identifier: str


def _resolve_pin(value: int | str, pin_ctx: Context, identifier: str, key: str) -> str:
    if isinstance(value, str):
        return value
    if pin_ctx.parse_device is None:
        raise ValueError(
            f"{pin_ctx}: {key} is an identifier attribute but no parser is "
            "registered for this context. Please register a parser using "
            "the @device_parser decorator."
        )
    pin = pin_ctx.parse_device(value, _identifier=identifier)
    new_key = f"{identifier}.{key}"
    register_device(pin_ctx, new_key, pin)
    return new_key


@device_parser(ctx)
def parse_latch(data: _LatchConfig) -> Latch:
    """Parse a latch from a dictionary.

    Args:
        data (dict): the dictionary to parse

    Returns:
        (Latch) the parsed latch
    """
    identifier = data.get("_identifier") or "latch"
    latch = Latch(
        pins=data["pins"],
        data=_resolve_pin(
            data["data"], latch_pin_actions.data_pin_ctx, identifier, "data"
        ),
        enab=_resolve_pin(
            data["enab"], latch_pin_actions.enab_pin_ctx, identifier, "enab"
        ),
        addr_1=_resolve_pin(
            data["addr_1"], latch_pin_actions.addr_pin_ctx, identifier, "addr_1"
        ),
        addr_2=_resolve_pin(
            data["addr_2"], latch_pin_actions.addr_pin_ctx, identifier, "addr_2"
        ),
        addr_3=_resolve_pin(
            data["addr_3"], latch_pin_actions.addr_pin_ctx, identifier, "addr_3"
        ),
        queue=data.get("queue", []),
        lock=data.get("lock", False),
        _identifier=identifier,
    )

    if output_device_ctx is None:
        raise ValueError(
            "No output device parser found. Makesure to define output device "
            "before the latch"
        )
    if VirtualDigitalOutputDevice not in output_device_ctx.allowed_classes:
        output_device_ctx.allowed_classes = [
            VirtualDigitalOutputDevice,
            *output_device_ctx.allowed_classes,
        ]
    for pin_identifier, addr in latch.pins.items():
        dev_identifier = f"{latch.identifier}.{pin_identifier}"
        virtual_device = VirtualDigitalOutputDevice(latch, addr)
        register_device(output_device_ctx, dev_identifier, virtual_device)

    return latch
