import logging
from typing import TYPE_CHECKING, Annotated, cast

if TYPE_CHECKING:
    from collections.abc import Iterable

    from smbus2 import i2c_msg

from state_management import (
    Identifier,
    create_generic_context,
    device_action,
    device_parser,
)
from state_management.utils import FakeSMBus as SMBus
from state_management.utils import is_dev

if not is_dev():
    from smbus2 import SMBus

logger = logging.getLogger(__name__)

ctx = create_generic_context("smbus2", (SMBus,))

I2cBus = Annotated[SMBus | str, Identifier(ctx)]


@device_parser(ctx)
def parse_smbus2(config: int) -> SMBus:
    """Parse a new smbus2 device.

    Args:
        bus_num (int): the bus number of the device

    Returns:
        (SMBus) the new smbus2 device
    """
    if not isinstance(config, int):
        raise TypeError("Must be a bus number. Got " + str(config))
    return SMBus(config)


@device_action(ctx)
def write_byte(smbus2: SMBus, address: int, value: int) -> None:
    """Write a byte to the smbus2 device.

    Args:
        smbus2 (SMBus): the smbus2 device
        address (int): the address to write to
        value (list[int]): the value to write
        start_register (int): the register to start writing to
    """
    smbus2.write_byte(address, value)


@device_action(ctx)
def read_byte(smbus2: SMBus, address: int, length: int = 1) -> int | None:
    """Read bytes from the smbus2 device.

    Args:
        smbus2 (SMBus): SMBus device to use
        address (int): I2C address of the device
        start_register (int): index of the register to start reading from
        length (int, optional): legnth of the data to read. Defaults to 1.

    Returns:
        int: data read from the device
    """
    return smbus2.read_byte_data(address, length)


@device_action(ctx)
def i2c_wrrd(
    smbus2: SMBus, address: int, write_data: int, read_length: int
) -> int | None:
    """Write and read data from the smbus2 device in that order.

    Args:
        smbus2 (SMBus): the smbus2 device
        address (int): the address to write to
        write_data (list[int]): the data to write
        read_length (int): the length of the data to read

    Returns:
        list: the data read from the device
    """
    try:
        smbus2.write_byte_data(address, 0, write_data)
    except OSError:
        logger.exception("smbus write failed")

    try:
        return smbus2.read_byte_data(address, read_length)
    except OSError:
        logger.exception("smbus read failed")


@device_action(ctx)
def i2c_rdwr(smbus2: SMBus, *actions: "i2c_msg") -> list[list[int]]:
    """Read bytes or write bytes from the smbus2 device in any order in a unspecified
    amount given in actions argument.

    Args:
        smbus2 (SMBus): the smbus2 device
        address (int): the address to write to
        write_data (list[int]): the data to write
        read_length (int): the length of the data to read

    Returns:
        list: the data read from the device
    """
    smbus2.i2c_rdwr(*actions)
    return [list(cast("Iterable[int]", action)) for action in actions]
