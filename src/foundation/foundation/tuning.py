"""Validation of operator-provided trajectory tuning limits."""

import math


def validate_tuning(values: list[str]) -> None:
    for name, value in values.items():
        if not isinstance(value, (int, float)) or not math.isfinite(value):
            msg = f"{name} must be finite"
            raise ValueError(msg)
        if name.endswith(("speed_motor_turns_s", "accel_motor_turns_s2")) and (
            value <= 0
        ):
            msg = f"{name} must be positive"
            raise ValueError(msg)
