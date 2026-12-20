import logging
from collections.abc import Callable
from functools import wraps
from typing import TYPE_CHECKING, Concatenate, ParamSpec, Protocol, TypeVar, cast

if TYPE_CHECKING:
    from types import FunctionType

    from smbus2 import i2c_msg

logger = logging.getLogger(__name__)

Params = ParamSpec("Params")
Return = TypeVar("Return")


class _MockedDevice(Protocol):
    pin: int

    @property
    def value(self) -> int | float: ...


DeviceT = TypeVar("DeviceT", bound=_MockedDevice)


def value_change(
    func: Callable[Concatenate[DeviceT, Params], Return],
) -> Callable[Concatenate[DeviceT, Params], None]:
    """Decorator for value changed functions.
    Prints the value before and after the function is called for debugging purposes.

    :param func: the function to decorate
    :return: the decorated function

    Debug level message format:
    before: "{function} called: {MockedDevice.pin} {MockedDevice.value}"
    after: "{function} finished: {MockedDevice.pin} {MockedDevice.value}"
    """

    @wraps(func)
    def wrapper(*args: object, **kwargs: object) -> None:
        """Decorated function."""
        device = cast("_MockedDevice", args[0])
        logger.debug(
            "%s called: %s %s",
            cast("FunctionType", func).__qualname__,
            device.pin,
            device.value,
        )
        func(
            cast("DeviceT", args[0]),
            *cast("tuple[Params.args]", args[1:]),
            **cast("Params.kwargs", kwargs),
        )
        logger.debug(
            "%s finished: %s %s",
            cast("FunctionType", func).__qualname__,
            device.pin,
            device.value,
        )

    return cast("Callable[Concatenate[DeviceT, Params], None]", wrapper)


class FakeDigitalOutputDevice:
    pin: int
    value: int

    def __init__(self, pin: int, initial_value: int = 0) -> None:
        self.pin = pin
        self.value = initial_value

    @value_change
    def on(self) -> None:
        self.value = 1

    @value_change
    def off(self) -> None:
        self.value = 0

    @value_change
    def toggle(self) -> None:
        self.value = 1 - self.value

    def __repr__(self) -> str:
        return f"FakeDigitalOutputDevice(pin={self.pin}, value={self.value})"


class FakeDigitalInputDevice:
    pin: int
    value: int
    is_active: bool
    when_activated: Callable[[], None] | None = None
    when_deactivated: Callable[[], None] | None = None

    def __init__(
        self,
        pin: int,
        initial_value: int = 0,
        initial_is_state: bool = False,
        pull_up: bool = False,
    ) -> None:
        self.pin = pin
        self.value = initial_value
        self.is_active = initial_is_state

    @value_change
    def toggle(self) -> None:
        """This is used for debugging purposes only. The state of the device is
        changed physically in the real world."""
        self.value = 1 - self.value
        self.is_active = self.value == 1
        if self.value == 1 and self.when_activated is not None:
            logger.debug("FakeDigitalInputDevice.toggle: Calling when_deactivated")
            self.when_activated()
            logger.debug("FakeDigitalInputDevice.toggle: Called when_deactivated")
        elif self.value == 0 and self.when_deactivated is not None:
            logger.debug("FakeDigitalInputDevice.toggle: Calling when_deactivated")
            self.when_deactivated()
            logger.debug("FakeDigitalInputDevice.toggle: Called when_deactivated")

    def __repr__(self) -> str:
        return (
            f"FakeDigitalInputDevice(pin={self.pin}, value={self.value}, "
            f"is_active={self.is_active})"
        )


class FakePWMOutputDevice:
    pin: int
    value: float
    frequency: int

    def __init__(
        self, pin: int, initial_value: float = 0.0, frequency: int = 1000
    ) -> None:
        self.pin = pin
        self.value = initial_value
        self.frequency = frequency

    @value_change
    def is_active(self) -> bool:
        return self.value > 0

    @value_change
    def on(self) -> None:
        self.value = 1

    @value_change
    def off(self) -> None:
        self.value = 0

    @value_change
    def toggle(self) -> None:
        self.value = 1 - self.value

    @value_change
    def blink(
        self,
        on_time: float = 1,
        off_time: float = 1,
        fade_in_time: float = 0,
        fade_out_time: float = 0,
        n: int | None = None,
        background: bool = True,
    ) -> None:
        pass

    @value_change
    def pulse(
        self,
        fade_in_time: float = 1,
        fade_out_time: float = 1,
        n: int | None = None,
        background: bool = True,
    ) -> None:
        pass

    def __repr__(self) -> str:
        return f"FakePWMOutputDevice(pin={self.pin}, value={self.value})"


class FakeSMBus:
    def __init__(self, bus: int) -> None:
        logger.info("Mocking smbus2 device for bus %s", bus)
        self.bus = bus

    def write_quick(self, i2c_addr: int, force: bool | None = None) -> None:
        """Perform quick transaction. Throws IOError if unsuccessful.
        :param i2c_addr: i2c address
        :type i2c_addr: int
        :param force:
        :type force: Boolean
        """

    def read_byte(self, i2c_addr: int, force: bool | None = None) -> int | None:
        """Read a single byte from a device.

        :rtype: int
        :param i2c_addr: i2c address
        :type i2c_addr: int
        :param force:
        :type force: Boolean
        :return: Read byte value
        """

    def write_byte(self, i2c_addr: int, value: int, force: bool | None = None) -> None:
        """Write a single byte to a device.

        :param i2c_addr: i2c address
        :type i2c_addr: int
        :param value: value to write
        :type value: int
        :param force:
        :type force: Boolean
        """

    def read_byte_data(
        self, i2c_addr: int, register: int, force: bool | None = None
    ) -> int | None:
        """Read a single byte from a designated register.

        :param i2c_addr: i2c address
        :type i2c_addr: int
        :param register: Register to read
        :type register: int
        :param force:
        :type force: Boolean
        :return: Read byte value
        :rtype: int
        """

    def write_byte_data(
        self, i2c_addr: int, register: int, value: int, force: bool | None = None
    ) -> None:
        """Write a byte to a given register.

        :param i2c_addr: i2c address
        :type i2c_addr: int
        :param register: Register to write to
        :type register: int
        :param value: Byte value to transmit
        :type value: int
        :param force:
        :type force: Boolean
        :rtype: None
        """

    def read_word_data(
        self, i2c_addr: int, register: int, force: bool | None = None
    ) -> int | None:
        """Read a single word (2 bytes) from a given register.

        :param i2c_addr: i2c address
        :type i2c_addr: int
        :param register: Register to read
        :type register: int
        :param force:
        :type force: Boolean
        :return: 2-byte word
        :rtype: int
        """

    def write_word_data(
        self, i2c_addr: int, register: int, value: int, force: bool | None = None
    ) -> None:
        """Write a single word (2 bytes) to a given register.

        :param i2c_addr: i2c address
        :type i2c_addr: int
        :param register: Register to write to
        :type register: int
        :param value: Word value to transmit
        :type value: int
        :param force:
        :type force: Boolean
        :rtype: None
        """

    def process_call(
        self, i2c_addr: int, register: int, value: int, force: bool | None = None
    ) -> int | None:
        """Executes a SMBus Process Call, sending a 16-bit value and receiving a 16-bit
        response

        :param i2c_addr: i2c address
        :type i2c_addr: int
        :param register: Register to read/write to
        :type register: int
        :param value: Word value to transmit
        :type value: int
        :param force:
        :type force: Boolean
        :rtype: int
        """

    def read_block_data(
        self, i2c_addr: int, register: int, force: bool | None = None
    ) -> list[int] | None:
        """Read a block of up to 32-bytes from a given register.

        :param i2c_addr: i2c address
        :type i2c_addr: int
        :param register: Start register
        :type register: int
        :param force:
        :type force: Boolean
        :return: List of bytes
        :rtype: list
        """

    def write_block_data(
        self, i2c_addr: int, register: int, data: list[int], force: bool | None = None
    ) -> None:
        """Write a block of byte data to a given register.

        :param i2c_addr: i2c address
        :type i2c_addr: int
        :param register: Start register
        :type register: int
        :param data: List of bytes
        :type data: list
        :param force:
        :type force: Boolean
        :rtype: None
        """

    def block_process_call(
        self, i2c_addr: int, register: int, data: list[int], force: bool | None = None
    ) -> list[int] | None:
        """Executes a SMBus Block Process Call, sending a variable-size data
        block and receiving another variable-size response

        :param i2c_addr: i2c address
        :type i2c_addr: int
        :param register: Register to read/write to
        :type register: int
        :param data: List of bytes
        :type data: list
        :param force:
        :type force: Boolean
        :return: List of bytes
        :rtype: list
        """

    def read_i2c_block_data(
        self, i2c_addr: int, register: int, length: int, force: bool | None = None
    ) -> list[int] | None:
        """Read a block of byte data from a given register.

        :param i2c_addr: i2c address
        :type i2c_addr: int
        :param register: Start register
        :type register: int
        :param length: Desired block length
        :type length: int
        :param force:
        :type force: Boolean
        :return: List of bytes
        :rtype: list
        """
        logger.debug(
            "Reading %s bytes from %s at register %s", length, i2c_addr, register
        )

    def write_i2c_block_data(
        self, i2c_addr: int, register: int, data: list[int], force: bool | None = None
    ) -> None:
        """Write a block of byte data to a given register.

        :param i2c_addr: i2c address
        :type i2c_addr: int
        :param register: Start register
        :type register: int
        :param data: List of bytes
        :type data: list
        :param force:
        :type force: Boolean
        :rtype: None
        """
        logger.debug("Writing %s to %s at register %s", data, i2c_addr, register)

    def i2c_rdwr(self, *i2c_msgs: "i2c_msg") -> None:
        """Combine a series of i2c read and write operations in a single
        transaction (with repeated start bits but no stop bits in between).

        This method takes i2c_msg instances as input, which must be created
        first with :py:meth:`i2c_msg.read` or :py:meth:`i2c_msg.write`.

        :param i2c_msgs: One or more i2c_msg class instances.
        :type i2c_msgs: i2c_msg
        :rtype: None
        """
