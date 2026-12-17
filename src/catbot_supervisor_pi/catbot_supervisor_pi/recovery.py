"""Validate a complete stopped roster before clearing all controller faults."""

from catbot_description.protocol import MotorState
from catbot_supervisor.script_errors import ERROR_FIELDS


def recovery_axes(body: dict[str, object], names: list[str]) -> tuple:
    if not names or set(body) != set(names):
        msg = "Recovery requires the complete actuator state roster"
        raise ValueError(msg)
    for name in names:
        state = body[name]
        if not state.heartbeat_available:
            msg = f"Recovery requires a fresh heartbeat: {name}"
            raise ValueError(msg)
        if state.axis_state not in (
            MotorState.IDLE,
            MotorState.CLOSED_LOOP_CONTROL,
        ) or (
            any(getattr(state, field) for field in ERROR_FIELDS)
            and state.axis_state != MotorState.IDLE
        ):
            msg = f"Fault clearing requires a stopped axis: {name}"
            raise ValueError(msg)
    return tuple(names)
