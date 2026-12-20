"""Feedback checks for the fault-intolerant robot homing sequence."""

import math
from collections.abc import Collection
from typing import TYPE_CHECKING

from catbot_description.protocol import MotorState
from catbot_supervisor.script_errors import ERROR_FIELDS

if TYPE_CHECKING:
    from catbot_interfaces.msg import ActuatorErrorState, ActuatorKinematicState


def actuator_details(state: "ActuatorErrorState") -> str:
    """Keep the raw masks and Foundation's decoded flags in supervisor errors."""
    details = [
        f"axis_state={state.axis_state}",
        f"heartbeat_available={state.heartbeat_available}",
    ]
    for field in ERROR_FIELDS:
        value = getattr(state, field)
        messages = getattr(state, field.replace("_flags", "_messages"), ())
        labels = (messages or ("UNDECODED",)) if value else ("NONE",)
        details.append(f"{field}={value} [{', '.join(labels)}]")
    return ", ".join(details)


def readiness_reason(body: dict[str, "ActuatorErrorState"]) -> str:
    unavailable = []
    for name, state in body.items():
        if state.ready:
            continue
        if not state.heartbeat_available or any(
            getattr(state, field) for field in ERROR_FIELDS
        ):
            detail = actuator_details(state)
        elif state.axis_state == MotorState.IDLE:
            detail = (
                f"IDLE/disarmed (state {int(MotorState.IDLE)}), no controller "
                f"faults; motion requires closed-loop control (state "
                f"{int(MotorState.CLOSED_LOOP_CONTROL)}). Arm before starting policy "
                f"motion"
            )
        elif state.axis_state == MotorState.CLOSED_LOOP_CONTROL:
            detail = (
                f"closed loop (state {int(MotorState.CLOSED_LOOP_CONTROL)}), no "
                f"controller faults; waiting for fresh valid encoder/position feedback"
            )
        else:
            detail = (
                f"controller state {state.axis_state}; motion requires closed-loop "
                f"control (state {int(MotorState.CLOSED_LOOP_CONTROL)})"
            )
        unavailable.append(f"{name} ({detail})")
    return (
        "Foundation actuator not ready: " + "; ".join(unavailable)
        if unavailable
        else ""
    )


def fault_reason(body: dict[str, "ActuatorErrorState"], names: Collection[str]) -> str:
    if set(body) != set(names):
        return "Foundation requires the complete actuator state roster"
    for name in names:
        state = body[name]
        if not state.heartbeat_available:
            return (
                f"Foundation actuator heartbeat unavailable: {name} "
                f"({actuator_details(state)})"
            )
        if any(getattr(state, field) for field in ERROR_FIELDS):
            return f"Foundation actuator fault: {name} ({actuator_details(state)})"
    return ""


class StateCycle:
    """Observe every requested axis become active, then all return to idle."""

    def __init__(self, names: Collection[str], state: int) -> None:
        self.names, self.state = tuple(names), state
        # FULL_CALIBRATION_SEQUENCE expands into these tasks in ODrive 0.5.6.
        self.active_states = (
            {
                MotorState.FULL_CALIBRATION_SEQUENCE,
                MotorState.MOTOR_CALIBRATION,
                MotorState.ENCODER_INDEX_SEARCH,
                MotorState.ENCODER_OFFSET_CALIBRATION,
                MotorState.ENCODER_HALL_POLARITY_CALIBRATION,
                MotorState.ENCODER_HALL_PHASE_CALIBRATION,
            }
            if state == MotorState.FULL_CALIBRATION_SEQUENCE
            else {state}
        )
        self.started = set()

    def observe(self, body: dict[str, "ActuatorErrorState"]) -> None:
        for name in self.names:
            sample = body.get(name)
            if (
                sample is not None
                and sample.heartbeat_available
                and sample.axis_state in self.active_states
            ):
                self.started.add(name)

    def complete(self, body: dict[str, "ActuatorErrorState"]) -> bool:
        samples = {name: body[name] for name in self.names if name in body}
        reason = fault_reason(samples, self.names)
        if reason:
            raise RuntimeError(reason)
        self.observe(samples)
        return self.started == set(self.names) and all(
            sample.axis_state == MotorState.IDLE for sample in samples.values()
        )


def at_position(
    body: dict[str, "ActuatorKinematicState"],
    names: Collection[str],
    targets: Collection[float],
    *,
    position_tolerance: float = 1.0,
    velocity_tolerance: float = 1.0,
) -> bool:
    if len(names) != len(targets) or not names:
        return False
    for name, target in zip(names, targets, strict=True):
        state = body.get(name)
        if state is None or not state.valid:
            return False
        position, velocity = state.position_degrees, state.velocity_degrees_per_second
        if not all(math.isfinite(v) for v in (position, velocity, target)):
            return False
        if (
            abs(position - target) > position_tolerance
            or abs(velocity) > velocity_tolerance
        ):
            return False
    return True
