"""Independent CANSimple subset for the software bench. No Foundation imports."""

import math
import struct
from dataclasses import dataclass
from enum import IntEnum

import can


class Op(IntEnum):
    HEARTBEAT = 1
    STATE = 7
    ESTIMATES = 9
    MODE = 11
    POSITION = 12
    SPEED = 17
    ACCEL = 18
    REBOOT = 22
    CLEAR = 24


class State(IntEnum):
    IDLE = 1
    FULL_CALIBRATION = 3
    CALIBRATION = 4
    ARMED = 8
    HOME = 11


LAYOUT = {
    Op.HEARTBEAT: "<IBBBB",
    Op.ESTIMATES: "<ff",
    Op.STATE: "<I4x",
    Op.MODE: "<ii",
    Op.POSITION: "<fhh",
    Op.SPEED: "<f4x",
    Op.ACCEL: "<ff",
    Op.REBOOT: "<",
    Op.CLEAR: "<",
}
TRAP = (3, 5)


class ProtocolError(ValueError):
    """A frame violates the independent wire or motion contract."""


def frame(axis: int, op: Op, *values: int | float) -> can.Message:
    return can.Message(
        arbitration_id=(axis << 5) | op,
        data=struct.pack(LAYOUT[op], *values),
        is_extended_id=False,
        check=True,
    )


def decode(message: can.Message) -> tuple[int, Op, tuple]:
    if (
        message.is_extended_id
        or message.is_remote_frame
        or message.is_error_frame
        or message.is_fd
        or not 0 <= message.arbitration_id < 1 << 11
    ):
        raise ProtocolError("expected a standard CAN data frame")
    axis, code = divmod(message.arbitration_id, 32)
    try:
        op = Op(code)
    except ValueError as error:
        raise ProtocolError(f"unsupported opcode {code}") from error
    if message.dlc != len(message.data) or message.dlc != struct.calcsize(LAYOUT[op]):
        raise ProtocolError(f"invalid DLC for {op.name}")
    values = struct.unpack(LAYOUT[op], message.data)
    if not all(map(math.isfinite, values)):
        raise ProtocolError(f"nonfinite {op.name}")
    if message.data != struct.pack(LAYOUT[op], *values):
        raise ProtocolError("nonzero reserved bytes")
    return axis, op, values


@dataclass
class Drive:
    """One simulated axis in motor turns. Transitions require explicit feedback."""

    axis: int
    lower: float
    upper: float
    max_speed: float
    max_accel: float
    position: float
    velocity: float = 0.0
    state: State = State.IDLE
    error: int = 0
    target: float | None = None
    mode: tuple = ()
    speed: float = 0.0
    accel: float = 0.0
    decel: float = 0.0

    def feedback(self) -> tuple[can.Message, can.Message]:
        return (
            frame(self.axis, Op.ESTIMATES, self.position, self.velocity),
            frame(self.axis, Op.HEARTBEAT, self.error, self.state, 0, 0, 0),
        )

    def stop(self) -> None:
        self.state = State.IDLE
        self.target = None
        self.velocity = 0.0

    def change_state(self, state: State) -> None:
        if self.error and state != State.IDLE:
            raise ProtocolError("state request on faulted drive")
        self.stop()
        self.state = state

    def apply(self, message: can.Message) -> None:
        axis, op, values = decode(message)
        if axis != self.axis:
            raise ProtocolError(f"expected axis {self.axis}, got {axis}")
        if op == Op.STATE:
            self.change_state(State(values[0]))
        elif op == Op.MODE:
            if values != TRAP:
                raise ProtocolError("expected position / trap trajectory")
            self.mode = values
            self.target = None
        elif op == Op.SPEED:
            if not 0 < values[0] <= self.max_speed:
                raise ProtocolError("invalid velocity cap")
            self.speed = values[0]
        elif op == Op.ACCEL:
            if not all(0 < v <= self.max_accel for v in values):
                raise ProtocolError("invalid acceleration cap")
            self.accel, self.decel = values
        elif op == Op.POSITION:
            self._target(*values)
        elif op == Op.CLEAR:
            self.error = 0
        elif op == Op.REBOOT:
            self.stop()
            self.mode = ()
            self.speed = self.accel = self.decel = 0.0
        else:
            raise ProtocolError(f"unexpected host command {op.name}")

    def _target(self, position: float, velocity: int, torque: int) -> None:
        if self.error or self.state != State.ARMED or self.mode != TRAP:
            raise ProtocolError("motion without healthy position control")
        if min(self.speed, self.accel, self.decel) <= 0:
            raise ProtocolError("missing trajectory limits")
        if not self.lower <= position <= self.upper or velocity or torque:
            raise ProtocolError("unsafe position or feedforward")
        self.target = position

    def advance(self, dt: float) -> None:
        """Advance rate-limited motion without instantaneous reversal."""
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("invalid timestep")
        if self.error:
            self.stop()
        if self.target is None:
            return
        distance = self.target - self.position
        # Allow room to brake on subsequent discrete steps.
        brake = self.decel * dt
        safe = math.sqrt(brake**2 + 2 * self.decel * abs(distance)) - brake
        desired = math.copysign(min(self.speed, safe), distance)
        if self.velocity * desired < 0:
            desired = 0.0
        limit = self.accel if abs(desired) > abs(self.velocity) else self.decel
        change = limit * dt
        self.velocity += max(-change, min(change, desired - self.velocity))
        self.position += self.velocity * dt
        if not self.lower <= self.position <= self.upper:
            raise ProtocolError("simulated motion crossed position limit")
