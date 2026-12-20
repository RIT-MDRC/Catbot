import logging
from dataclasses import dataclass
from typing import TypedDict

from component.smbus import smbus_actions
from smbus2 import i2c_msg
from state_management import (
    create_context,
    device,
    device_parser,
    register_device,
)
from state_management.generic_devices import analog_input_device_ctx

logger = logging.getLogger(__name__)

USE = False
MAX_CHANNEL = 7


class ADCAnalogInputDevice:
    adc: "ADC"
    address: int

    def __init__(self, adc: "ADC", address: int) -> None:
        """Create a channel on an ADC.

        The address is the channel register value on the ADC, not
        including the ADC's own I2C address.
        """
        self.adc = adc
        self.address = address

    @property
    def value(self) -> int:
        return int.from_bytes(self.adc.read_data(self.address)[1], "big")


@device
@dataclass
class ADC:
    """Analog to Digital Converter."""

    address: int
    input_devices: dict[str, int]
    power_down: int
    _identifier: str
    i2c: smbus_actions.I2cBus

    @property
    def identifier(self) -> str:
        return self._identifier

    def read_data(self, register: int) -> list[list[int]]:
        """Read a channel register from the ADC.

        Returns the write and read message bytes, in that order.
        """
        write = i2c_msg.write(self.address, [register])
        read = i2c_msg.read(self.address, 2)
        return smbus_actions.i2c_rdwr(self.i2c, write, read)  # [[write data], [0,0]]


ctx = create_context("adc", ADC)


class _AdcConfig(TypedDict, total=False):
    # address/power_down may arrive as strings; i2c is an identifier.
    address: str | int
    input_devices: dict[str, int]
    power_down: str | int
    _identifier: str
    i2c: str


@device_parser(ctx)
def parse_adc(config: _AdcConfig) -> ADC:
    """Parse a new adc device.

    Config:
    {
        address: str = i2c address of the adc (i.e. "0x48" or "48" will be converted to
        integers)
        i2c: SMBus = i2c object
        power_down: str = power down selection (i.e. "0b00" or "10" will be converted to
        integers)
        input_devices: dict = {
            "name_of_device": int = channel of the device on the adc (0 ~ 7)
            ...
        }
    }

    NOTE: Documentation for the logic explained here
    https://drive.google.com/open?id=1gvnOic5LwNqlCqx-z4vHShFm0rJplFgQ&disco=AAABJ0xEwNY
    """
    raw_power_down = config["power_down"]
    power_down = (
        int(raw_power_down, 2) if isinstance(raw_power_down, str) else raw_power_down
    )
    if power_down not in [0, 1, 2, 3]:
        raise ValueError(
            "Power down must be 00, 01, 10, or 11. Got " + f"{power_down:02b}"
        )
    raw_address = config["address"]
    address = int(raw_address, 16) if isinstance(raw_address, str) else raw_address
    adc = ADC(
        address=address,
        input_devices=config["input_devices"],
        power_down=power_down,
        _identifier=config["_identifier"],
        i2c=config["i2c"],
    )

    if ADCAnalogInputDevice not in analog_input_device_ctx.allowed_classes:
        analog_input_device_ctx.allowed_classes = [
            ADCAnalogInputDevice,
            *analog_input_device_ctx.allowed_classes,
        ]

    for name, addr in adc.input_devices.items():
        # 1 bit for Single-Ended/Differential Inputs and 3 channel bits
        register: int = 1 << 3 | channel_to_adc_addr(addr)
        register = (register << 2) | power_down  # 2 power down bits
        register = register << 2  # 2 unused bits
        analog_device = ADCAnalogInputDevice(adc, register)
        register_device(
            analog_input_device_ctx, f"{adc.identifier}.{name}", analog_device
        )
        logger.info(
            "Created analog input device %s with address %s: %s",
            name,
            f"{register:08b}",
            analog_device,
        )
    return adc


def channel_to_adc_addr(channel: int) -> int:
    """NOTE: channel will be mapped to the following due to the hardware:
    CH0 -> 000 (A0)
    CH1 -> 010 (A2)
    CH2 -> 100 (A4)
    CH3 -> 110 (A6)
    CH4 -> 001 (A1)
    CH5 -> 011 (A3)
    CH6 -> 101 (A5)
    CH7 -> 111 (A7)
    """
    if channel < 0 or channel > MAX_CHANNEL:
        raise ValueError("Channel must be between 0 and 7. Got " + str(channel))
    bit = channel % 4
    return bit << 1 | (channel // 4)
