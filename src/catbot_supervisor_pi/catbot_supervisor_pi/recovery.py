"""Validate a complete stopped roster before clearing all controller faults."""

from collections.abc import Collection
from typing import TYPE_CHECKING

from catbot_description.protocol import MotorState
from catbot_supervisor.script_errors import ERROR_FIELDS

if TYPE_CHECKING:
    from catbot_interfaces.msg import ActuatorErrorState


def recovery_axes(
    body: dict[str, "ActuatorErrorState"], names: Collection[str]
) -> tuple[str, ...]:
    if not names or set(body) != set(names):
        raise ValueError("Recovery requires the complete actuator state roster")
    for name in names:
        state = body[name]
        if not state.heartbeat_available:
            raise ValueError(f"Recovery requires a fresh heartbeat: {name}")
        if state.axis_state not in (
            MotorState.IDLE,
            MotorState.CLOSED_LOOP_CONTROL,
        ) or (
            any(getattr(state, field) for field in ERROR_FIELDS)
            and state.axis_state != MotorState.IDLE
        ):
            raise ValueError(f"Fault clearing requires a stopped axis: {name}")
    return tuple(names)
