"""Feedback checks for the fault-intolerant robot homing sequence."""

import math
from collections.abc import Collection, Mapping
from typing import Protocol

from catbot_description.protocol import MotorState
from catbot_supervisor.script_errors import ERROR_FIELDS


class ErrorState(Protocol):
    """Actuator error feedback homing checks read (ROS msg or test fake)."""

    heartbeat_available: bool
    axis_state: int
    ready: bool
    axis_error_flags: int
    axis_error_messages: list[str]
    motor_error_flags: int
    motor_error_messages: list[str]
    encoder_error_flags: int
    encoder_error_messages: list[str]
    sensorless_error_flags: int
    sensorless_error_messages: list[str]
    controller_error_flags: int
    controller_error_messages: list[str]


class KinematicState(Protocol):
    """Actuator kinematic feedback position checks read."""

    valid: bool
    position_degrees: float
    velocity_degrees_per_second: float


def actuator_details(state: ErrorState) -> str:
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


def readiness_reason(body: Mapping[str, ErrorState]) -> str:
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


def fault_reason(body: Mapping[str, ErrorState], names: Collection[str]) -> str:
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

    def observe(self, body: Mapping[str, ErrorState]) -> None:
        for name in self.names:
            sample = body.get(name)
            if (
                sample is not None
                and sample.heartbeat_available
                and sample.axis_state in self.active_states
            ):
                self.started.add(name)

    def complete(self, body: Mapping[str, ErrorState]) -> bool:
        samples = {name: body[name] for name in self.names if name in body}
        reason = fault_reason(samples, self.names)
        if reason:
            raise RuntimeError(reason)
        self.observe(samples)
        return self.started == set(self.names) and all(
            sample.axis_state == MotorState.IDLE for sample in samples.values()
        )


def at_position(
    body: Mapping[str, KinematicState],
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
