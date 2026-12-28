"""Identifier metadata through Annotated type aliases."""

import os
import sys
from dataclasses import dataclass
from typing import Annotated

from tests.paths import FOUNDATION_ROOT_DIR

sys.path.insert(0, str(FOUNDATION_ROOT_DIR))
os.environ.setdefault("ENV", "dev")

from state_management import (
    Identifier,
    create_generic_context,
    device,
    device_parser,
    identifier_attrs,
)


@dataclass
class FakePin:
    pin: int


pin_ctx = create_generic_context("alias_test_pin", (FakePin,))


@device_parser(pin_ctx)
def parse_pin(config: int) -> FakePin:
    return FakePin(config)


AliasPin = Annotated[FakePin | str | int, Identifier(pin_ctx)]


@device
@dataclass
class AliasDevice:
    pin: AliasPin
    label: str = "alias"
    _identifier: str = "alias"


def test_alias_metadata_is_picked_up():
    assert identifier_attrs(AliasDevice) == {"pin": pin_ctx}
    device_obj = AliasDevice(_identifier="alias1", pin=7)
    assert device_obj.pin == "alias1.pin"
    stored_pin = pin_ctx.store["alias1.pin"]
    assert isinstance(stored_pin, FakePin)
    assert stored_pin.pin == 7


def test_alias_fields_register_distinct_pins():
    @device
    @dataclass
    class Pair:
        first: AliasPin
        second: AliasPin
        _identifier: str = "pair"

    pair = Pair(first=17, second=18, _identifier="pair")
    assert identifier_attrs(Pair) == {"first": pin_ctx, "second": pin_ctx}
    assert pair.first == "pair.first"
    assert pair.second == "pair.second"
    assert pin_ctx.store["pair.first"] == FakePin(17)
    assert pin_ctx.store["pair.second"] == FakePin(18)
