"""Identifier metadata through Annotated type aliases."""

import os
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Annotated

FOUNDATION_ROOT = Path(__file__).resolve().parents[1] / "foundation"
sys.path.insert(0, str(FOUNDATION_ROOT))
os.environ.setdefault("ENV", "dev")

from component.latch.latch import Latch
from component.latch.pin.pin import AddrPin, DataPin, EnabPin, data_pin_ctx
from state_management import (
    Identifier,
    create_generic_context,
    device,
    device_parser,
)
from state_management._device import _identifier_attrs


class FakePin:
    def __init__(self, pin):
        self.pin = pin


pin_ctx = create_generic_context("alias_test_pin", (FakePin,))


@device_parser(pin_ctx)
def parse_pin(config):
    return FakePin(config)


AliasPin = Annotated[FakePin, Identifier(pin_ctx)]


@device
@dataclass
class AliasDevice:
    pin: AliasPin
    label: str = "alias"


def test_alias_metadata_is_picked_up():
    assert _identifier_attrs(AliasDevice) == {"pin": pin_ctx}
    assert _identifier_attrs(Latch)["data"] is data_pin_ctx
    device_obj = AliasDevice(_identifier="alias1", pin=7)
    assert device_obj.pin == "alias1.pin"
    assert pin_ctx.store["alias1.pin"].pin == 7


def test_latch_alias_fields_construct_by_keyword():
    latch = Latch(
        _identifier="latch_alias",
        pins={},
        data=17,
        enab=18,
        addr_1=19,
        addr_2=20,
        addr_3=21,
    )
    assert latch.data == "latch_alias.data"
    assert latch.enab == "latch_alias.enab"
    assert latch.addr_1 == "latch_alias.addr_1"
    assert DataPin is not EnabPin
    assert AddrPin is not DataPin
