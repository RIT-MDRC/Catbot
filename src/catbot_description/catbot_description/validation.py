"""Shared finite-numeric validators, standard library only.

One implementation for every consumer (profile loading, policy
protocol, supervisor configuration) so the copies cannot drift.
"""

import math


def finite_number(value, name, *, positive=False):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f"{name} must be finite numeric data")
    if positive and value <= 0:
        raise ValueError(f"{name} must be positive")
    return value


def finite_values(values, size, name, *, allow_bool=False):
    if not isinstance(values, (list, tuple)) or len(values) != size:
        raise ValueError(f"{name} must contain {size} values")
    if any(
        (isinstance(v, bool) and not allow_bool)
        or not isinstance(v, (int, float))
        or not math.isfinite(v)
        for v in values
    ):
        raise ValueError(f"{name} must contain finite numeric values")
    return list(values)


def validate_positive(values):
    for name, value in values.items():
        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
            or value <= 0
        ):
            raise ValueError(f"{name} must be positive and finite")
