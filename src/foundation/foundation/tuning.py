"""Validation of operator-provided trajectory tuning limits."""

import math
from collections.abc import Mapping


def validate_tuning(values: Mapping[str, float]) -> None:
    for name, value in values.items():
        if not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f"{name} must be finite")
        if name.endswith(("speed_motor_turns_s", "accel_motor_turns_s2")) and (
            value <= 0
        ):
            raise ValueError(f"{name} must be positive")
