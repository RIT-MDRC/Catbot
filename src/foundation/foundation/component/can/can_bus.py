import logging
import socket
import struct
import sys
import time
import typing
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Annotated, TypedDict

import can
from catbot_description.protocol import COMMAND_BITS, COMMAND_MASK, HEARTBEAT_COMMAND
from state_management import (
    Identifier,
    create_generic_context,
    device,
    device_action,
    device_parser,
)
from state_management._device import JsonValue

logger = logging.getLogger(__name__)
DEFAULT_BUS_CONFIG: dict[str, JsonValue] = {
    "channel": "can0",
    "interface": "socketcan",
    "config_context": None,
    "ignore_config": False,
}
USE: bool = False


@dataclass(frozen=True)
class RecurringMessageOptions:
    """Periodic-send options for send_message_recurring."""

    period: float
    is_extended_id: bool = False
    duration: float | None = None
    modifier_callback: Callable[[can.Message], None] | None = None


@device
@dataclass
class CanBus:
    silence: bool = field(default=False)  # silence received message log
    bus_config: dict[str, JsonValue] = field(default_factory=dict)
    bus: can.BusABC = field(init=False)
    notifier: can.Notifier = field(init=False)
    listeners: dict[int, Callable[[can.Message], None]] = field(default_factory=dict)
    heartbeat_counts: dict[int, int] = field(
        default_factory=dict, init=False, repr=False
    )
    heartbeat_dispatch: dict[int, float] = field(
        default_factory=dict, init=False, repr=False
    )
    heartbeat_kernel: dict[int, float] = field(
        default_factory=dict, init=False, repr=False
    )
    tx_commands: dict[int, int] = field(default_factory=dict, init=False, repr=False)
    rx_count: int = field(default=0, init=False, repr=False)
    last_rx_monotonic: float | None = field(default=None, init=False, repr=False)
    last_kernel_timestamp: float = field(default=0.0, init=False, repr=False)
    peak_receive_lag: float = field(default=0.0, init=False, repr=False)
    peak_receive_lag_at: float | None = field(default=None, init=False, repr=False)
    last_callback_seconds: float = field(default=0.0, init=False, repr=False)
    peak_callback_seconds: float = field(default=0.0, init=False, repr=False)

    def __post_init__(self) -> None:
        self.bus_config = {**DEFAULT_BUS_CONFIG, **self.bus_config}
        bus_factory = typing.cast("typing.Callable[..., can.BusABC]", can.Bus)
        self.bus = bus_factory(**self.bus_config)
        self.notifier = can.Notifier(self.bus, [lambda msg: read_message(self, msg)])


def read_message(can_bus: CanBus, msg: can.Message) -> None:
    started = time.monotonic()
    can_bus.rx_count += 1
    can_bus.last_rx_monotonic = started
    can_bus.last_kernel_timestamp = msg.timestamp
    if msg.timestamp > 0:
        lag = time.time() - msg.timestamp
        if lag > can_bus.peak_receive_lag:
            can_bus.peak_receive_lag, can_bus.peak_receive_lag_at = lag, started
    axis_id = msg.arbitration_id >> COMMAND_BITS
    if msg.arbitration_id & COMMAND_MASK == HEARTBEAT_COMMAND:
        can_bus.heartbeat_counts[axis_id] = can_bus.heartbeat_counts.get(axis_id, 0) + 1
        can_bus.heartbeat_dispatch[axis_id] = started
        can_bus.heartbeat_kernel[axis_id] = msg.timestamp
    try:
        if not can_bus.silence:
            logger.info("Received message with id %#x", msg.arbitration_id)
        if axis_id in can_bus.listeners:
            can_bus.listeners[axis_id](msg)
        else:
            logger.warning("Unhandled message with id %#x", msg.arbitration_id)
    finally:
        elapsed = time.monotonic() - started
        can_bus.last_callback_seconds = elapsed
        can_bus.peak_callback_seconds = max(can_bus.peak_callback_seconds, elapsed)


ctx = create_generic_context("can_bus", [CanBus])

CanBusDevice = Annotated[CanBus | str, Identifier(ctx)]


class _CanBusConfig(TypedDict, total=False):
    silence: bool
    bus_config: dict[str, JsonValue]
    listeners: dict[int, Callable[[can.Message], None]]


@device_parser(ctx)
def parse_can_bus(data: _CanBusConfig) -> CanBus:
    return CanBus(**data)


def get_names() -> tuple[str, ...]:
    """Return configured CAN bus component names."""
    return tuple(ctx.store)


def socket_memory_health(sock: socket.socket | None) -> dict[str, int] | None:
    """Read Linux socket memory/drop counters without receiving or opening sockets."""
    if sock is None or sys.platform != "linux":
        return None
    try:
        # Linux UAPI: asm-generic/socket.h SO_MEMINFO; linux/sock_diag.h SK_MEMINFO_*.
        values = struct.unpack(
            "=9I",
            sock.getsockopt(socket.SOL_SOCKET, getattr(socket, "SO_MEMINFO", 55), 36),
        )
    except (OSError, struct.error):
        return None
    return {
        "receive_allocated_bytes": values[0],
        "receive_limit_bytes": values[1],
        "backlog_bytes": values[7],
        "drops_total": values[8],
    }


class _HeartbeatHealth(TypedDict):
    count: int
    dispatch_age_ms: float
    kernel_to_callback_ms: float


class ReceiveHealth(TypedDict):
    frames_processed: int
    tx_commands_accepted: dict[str, int]
    heartbeat_processed: dict[int, _HeartbeatHealth]
    last_dispatch_age_ms: float | None
    kernel_to_callback_ms: float | None
    peak_kernel_to_callback_ms: float
    peak_receive_lag_at_monotonic: float | None
    last_callback_ms: float
    peak_callback_ms: float
    notifier_error: str | None
    socket_receive_buffer_bytes: int | None
    socket_memory: dict[str, int] | None


@device_action(ctx)
def get_receive_health(bus: CanBus) -> ReceiveHealth:
    """Read existing receiver metrics; never opens another CAN socket."""
    now = time.monotonic()
    received = bus.last_rx_monotonic
    lag = None
    if received is not None and bus.last_kernel_timestamp > 0:
        lag = (time.time() - (now - received) - bus.last_kernel_timestamp) * 1000
    error = bus.notifier.exception
    sock = getattr(bus.bus, "socket", None)
    try:
        receive_buffer = (
            sock.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF)
            if sock is not None
            else None
        )
    except OSError:
        receive_buffer = None
    return {
        "frames_processed": bus.rx_count,
        "tx_commands_accepted": {
            hex(command): count
            for command, count in getattr(bus, "tx_commands", {}).items()
        },
        "heartbeat_processed": {
            axis: {
                "count": count,
                "dispatch_age_ms": (now - bus.heartbeat_dispatch[axis]) * 1000,
                "kernel_to_callback_ms": (
                    time.time()
                    - (now - bus.heartbeat_dispatch[axis])
                    - bus.heartbeat_kernel[axis]
                )
                * 1000,
            }
            for axis, count in bus.heartbeat_counts.items()
        },
        "last_dispatch_age_ms": None if received is None else (now - received) * 1000,
        "kernel_to_callback_ms": lag,
        "peak_kernel_to_callback_ms": bus.peak_receive_lag * 1000,
        "peak_receive_lag_at_monotonic": bus.peak_receive_lag_at,
        "last_callback_ms": bus.last_callback_seconds * 1000,
        "peak_callback_ms": bus.peak_callback_seconds * 1000,
        "notifier_error": None if error is None else repr(error),
        "socket_receive_buffer_bytes": receive_buffer,
        "socket_memory": socket_memory_health(sock),
    }


@device_action(ctx)
def send_message(
    bus: CanBus, arbitration_id: int, data: bytes, is_extended_id: bool = False
) -> bool:
    """Sends a message through the can bus. Returns whether the send was successful."""
    msg = can.Message(
        arbitration_id=arbitration_id, is_extended_id=is_extended_id, data=data
    )
    try:
        bus.bus.send(msg)
    except (can.CanError, OSError):
        logger.exception("Unable to send message on CAN bus.")
        return False
    counts = getattr(bus, "tx_commands", None)
    if counts is None:
        counts = bus.tx_commands = {}
    command = arbitration_id & COMMAND_MASK
    counts[command] = counts.get(command, 0) + 1
    return True


@device_action(ctx)
def request_message(
    bus: CanBus,
    arbitration_id: int,
    dlc: int = 8,
    is_extended_id: bool = False,
) -> bool:
    """Request one CANSimple ``Get_`` response using a remote frame."""
    msg = can.Message(
        arbitration_id=arbitration_id,
        is_extended_id=is_extended_id,
        is_remote_frame=True,
        dlc=dlc,
    )
    try:
        bus.bus.send(msg)
    except (can.CanError, OSError):
        logger.exception("Unable to request message on CAN bus.")
        return False
    return True


@device_action(ctx)
def send_message_recurring(
    bus: CanBus, arbitration_id: int, data: bytes, options: RecurringMessageOptions
) -> can.CyclicSendTaskABC:
    """Repeatedly sends a message through the can bus. Returns a task for it."""
    msg = can.Message(
        arbitration_id=arbitration_id, is_extended_id=options.is_extended_id, data=data
    )
    return bus.bus.send_periodic(
        msg,
        options.period,
        options.duration,
        modifier_callback=options.modifier_callback,
    )


@device_action(ctx)
def add_listener(
    bus: CanBus, axis_id: int, callback: Callable[[can.Message], None]
) -> None:
    """Adds a listener to check for messages on a certain axis. There should be one
    listener per axis."""
    if axis_id in bus.listeners:
        logger.warning(
            "Attempting to register multiple listeners for the same CAN Axis when only "
            "one allowed. Overriding old listener."
        )
    bus.listeners[axis_id] = callback


@device_action(ctx)
def close(bus: CanBus) -> None:
    logger.info("Closing CAN Bus")
    bus.notifier.stop()
    bus.bus.shutdown()
