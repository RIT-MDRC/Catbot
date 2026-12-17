"""Configuration and conversion for logical actuator motion profiles."""

import math
from dataclasses import dataclass, field
from typing import Annotated

from state_management import (
    Identifier,
    create_context,
    device,
    device_action,
    device_parser,
)

RADICAND_TOLERANCE = 1e-10


@dataclass(frozen=True)
class MotionQuantity:
    """A numeric motion value with an explicit unit."""

    value: float
    unit: str

    def __post_init__(self) -> None:
        if not isinstance(self.value, (int, float)) or not math.isfinite(self.value):
            msg = "motion quantity value must be finite"
            raise ValueError(msg)


@dataclass(frozen=True)
class BallscrewLinkage:
    """Knee linkage dimensions and ballscrew pitch, expressed in centimeters."""

    L1: float
    L2: float
    A: float
    B: float
    ballscrew_travel_per_motor_turn: MotionQuantity
    x_offset: MotionQuantity = field(
        default_factory=lambda: MotionQuantity(0.0, "centimeters")
    )

    def __post_init__(self) -> None:
        dimensions = (self.L1, self.L2, self.A, self.B)
        if any(
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
            for value in dimensions
        ):
            msg = "linkage dimensions must be finite numbers"
            raise ValueError(msg)
        if self.L1 <= 0 or self.L2 <= 0 or self.B < 0:
            msg = "invalid linkage dimensions"
            raise ValueError(msg)
        pitch = ballscrew_pitch_centimeters(self)
        if pitch <= 0:
            msg = "ballscrew travel must be a positive magnitude"
            raise ValueError(msg)
        length_centimeters(self.x_offset, "x_offset")


@device
@dataclass(frozen=True)
class ActuatorMotionProfile:
    """Shared actuator conversion, bounds, and trajectory configuration."""

    motor_turns_per_actuator_turn: float | None
    position_min: MotionQuantity
    position_max: MotionQuantity
    trajectory_velocity: MotionQuantity
    trajectory_acceleration: MotionQuantity
    inverted: bool = False
    ballscrew_linkage: BallscrewLinkage | None = None

    def __post_init__(self) -> None:
        if type(self.inverted) is not bool:
            msg = "inverted must be a boolean"
            raise ValueError(msg)
        ratio = self.motor_turns_per_actuator_turn
        if self.ballscrew_linkage is None:
            if (
                isinstance(ratio, bool)
                or not isinstance(ratio, (int, float))
                or not math.isfinite(ratio)
                or ratio <= 0
            ):
                msg = "motor_turns_per_actuator_turn must be finite and positive"
                raise ValueError(msg)
        elif ratio is not None:
            msg = "nonlinear profiles may not define motor_turns_per_actuator_turn"
            raise ValueError(msg)
        minimum = position_to_degrees(self, self.position_min)
        maximum = position_to_degrees(self, self.position_max)
        if minimum >= maximum:
            msg = "position_min must be less than position_max"
            raise ValueError(msg)
        if self.ballscrew_linkage is not None:
            actuator_x(minimum, self.ballscrew_linkage)
            actuator_x(maximum, self.ballscrew_linkage)
        if velocity_to_motor_turns(self, self.trajectory_velocity) <= 0:
            msg = "trajectory_velocity must be a positive magnitude"
            raise ValueError(msg)
        if acceleration_to_motor_turns(self, self.trajectory_acceleration) <= 0:
            msg = "trajectory_acceleration must be a positive magnitude"
            raise ValueError(msg)


ctx = create_context("actuator_motion_profile", (ActuatorMotionProfile,))

MotionProfile = Annotated[ActuatorMotionProfile, Identifier(ctx)]


@device_action(ctx)
def get_profile(profile: ActuatorMotionProfile) -> ActuatorMotionProfile:
    """Return one immutable configured motion profile."""
    return profile


def _quantity(value: float, field: str) -> MotionQuantity:
    if not isinstance(value, dict) or set(value) != {"value", "unit"}:
        msg = f'{field} must contain exactly "value" and "unit"'
        raise ValueError(msg)
    return MotionQuantity(**value)


@device_parser(ctx)
def parse_motion_profile(data: dict) -> ActuatorMotionProfile:
    """Parse and validate one motion profile."""
    data = dict(data)
    for field_name in (
        "position_min",
        "position_max",
        "trajectory_velocity",
        "trajectory_acceleration",
    ):
        data[field_name] = _quantity(data[field_name], field_name)
    linkage = data.get("ballscrew_linkage")
    if linkage is not None:
        linkage = dict(linkage)
        linkage["ballscrew_travel_per_motor_turn"] = _quantity(
            linkage["ballscrew_travel_per_motor_turn"],
            "ballscrew_travel_per_motor_turn",
        )
        if "x_offset" in linkage:
            linkage["x_offset"] = _quantity(linkage["x_offset"], "x_offset")
        data["ballscrew_linkage"] = BallscrewLinkage(**linkage)
        data.setdefault("motor_turns_per_actuator_turn", None)
    return ActuatorMotionProfile(**data)


def ballscrew_pitch_centimeters(linkage: BallscrewLinkage) -> float:
    """Return ballscrew linear travel per motor turn in centimeters."""
    quantity = linkage.ballscrew_travel_per_motor_turn
    if quantity.unit == "millimeters":
        return quantity.value / 10.0
    if quantity.unit == "centimeters":
        return quantity.value
    msg = f'unsupported ballscrew travel unit "{quantity.unit}"'
    raise ValueError(msg)


def length_centimeters(quantity: MotionQuantity, field_name: str) -> float:
    """Convert a configured length to centimeters."""
    if quantity.unit == "millimeters":
        return quantity.value / 10.0
    if quantity.unit == "centimeters":
        return quantity.value
    msg = f'unsupported {field_name} unit "{quantity.unit}"'
    raise ValueError(msg)


def actuator_x(angle_degrees: float, linkage: BallscrewLinkage) -> float:
    """Map a knee angle to ballscrew displacement in centimeters."""
    angle = math.radians(angle_degrees)
    radicand = linkage.L2**2 - (linkage.B - linkage.L1 * math.cos(angle)) ** 2
    if radicand < -RADICAND_TOLERANCE:
        msg = "unreachable knee angle"
        raise ValueError(msg)
    return -linkage.L1 * math.sin(angle) - linkage.A + math.sqrt(max(radicand, 0.0))


def knee_angle(displacement: float, linkage: BallscrewLinkage) -> float:
    """Map ballscrew displacement in centimeters to knee angle in degrees."""
    distance = math.hypot(linkage.A + displacement, linkage.B)
    if distance == 0:
        msg = "invalid linkage dimensions"
        raise ValueError(msg)
    cosine = (linkage.L1**2 + distance**2 - linkage.L2**2) / (2 * linkage.L1 * distance)
    if abs(cosine) > 1 + 1e-10:
        msg = "unreachable linkage configuration"
        raise ValueError(msg)
    theta = math.atan2(linkage.B, linkage.A + displacement)
    alpha = math.acos(max(-1.0, min(1.0, cosine)))
    return math.degrees(theta + alpha) - 90.0


def position_to_degrees(
    profile: ActuatorMotionProfile, quantity: MotionQuantity
) -> float:
    """Convert a logical position quantity to degrees."""
    if quantity.unit == "degrees":
        return quantity.value
    if quantity.unit == "actuator_turns":
        return quantity.value * 360.0
    if quantity.unit == "motor_turns":
        if profile.motor_turns_per_actuator_turn is None:
            msg = "motor-turn logical bounds are invalid for nonlinear profiles"
            raise ValueError(msg)
        return quantity.value * 360.0 / profile.motor_turns_per_actuator_turn
    msg = f'unsupported position unit "{quantity.unit}"'
    raise ValueError(msg)


def position_to_actuator_turns(
    profile: ActuatorMotionProfile, quantity: MotionQuantity
) -> float:
    """Convert a logical position quantity to actuator turns."""
    if profile.motor_turns_per_actuator_turn is None:
        msg = "actuator-turn conversion is invalid for nonlinear profiles"
        raise ValueError(msg)
    return position_to_degrees(profile, quantity) / 360.0


def velocity_to_motor_turns(
    profile: ActuatorMotionProfile, quantity: MotionQuantity
) -> float:
    """Convert a velocity magnitude to motor turns per second."""
    ratio = profile.motor_turns_per_actuator_turn
    if quantity.unit == "degrees_per_second":
        if ratio is None:
            msg = "degree velocity needs a knee position for nonlinear profiles"
            raise ValueError(msg)
        value = quantity.value * ratio / 360.0
    elif quantity.unit == "actuator_turns_per_second":
        if ratio is None:
            msg = "actuator velocity is unsupported for nonlinear profiles"
            raise ValueError(msg)
        value = quantity.value * ratio
    elif quantity.unit == "motor_turns_per_second":
        value = quantity.value
    else:
        msg = f'unsupported velocity unit "{quantity.unit}"'
        raise ValueError(msg)
    return value


def acceleration_to_motor_turns(
    profile: ActuatorMotionProfile, quantity: MotionQuantity
) -> float:
    """Convert an acceleration magnitude to motor turns per second squared."""
    ratio = profile.motor_turns_per_actuator_turn
    if quantity.unit == "degrees_per_second_squared":
        if ratio is None:
            msg = "degree acceleration is unsupported for nonlinear profiles"
            raise ValueError(msg)
        value = quantity.value * ratio / 360.0
    elif quantity.unit == "actuator_turns_per_second_squared":
        if ratio is None:
            msg = "actuator acceleration is unsupported for nonlinear profiles"
            raise ValueError(msg)
        value = quantity.value * ratio
    elif quantity.unit == "motor_turns_per_second_squared":
        value = quantity.value
    else:
        msg = f'unsupported acceleration unit "{quantity.unit}"'
        raise ValueError(msg)
    return value
