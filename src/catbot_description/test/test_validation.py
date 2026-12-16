"""Shared validators and cross-machine timing constants.

Negative controls matter here: these helpers are the single
implementation every consumer relies on, so each rejection path
is exercised, not just the happy path.
"""

import math

import pytest

from catbot_description import (
    ACTION_TIMEOUT_SECONDS,
    BODY_TIMEOUT_SECONDS,
    COMMAND_TIMEOUT_SECONDS,
    HEARTBEAT_TIMEOUT_SECONDS,
    PI_LEASE_TIMEOUT_SECONDS,
    finite_number,
    finite_values,
    validate_positive,
)


def test_finite_number_accepts_int_and_float():
    assert finite_number(2, "x") == 2
    assert finite_number(0.5, "x", positive=True) == 0.5


@pytest.mark.parametrize("value", [True, "1", None, math.inf, math.nan])
def test_finite_number_rejects_non_finite_and_bool(value):
    with pytest.raises(ValueError, match="must be finite numeric data"):
        finite_number(value, "x")


@pytest.mark.parametrize("value", [0, -1.0])
def test_finite_number_positive_rejects_zero_and_negative(value):
    with pytest.raises(ValueError, match="must be positive"):
        finite_number(value, "x", positive=True)


def test_finite_values_returns_list_copy():
    assert finite_values((1, 2.5), 2, "v") == [1, 2.5]


@pytest.mark.parametrize(
    "values",
    [[1], [1, 2, 3], [1, math.inf], [1, "2"], [1, True], "12"],
)
def test_finite_values_rejects_wrong_size_and_non_finite(values):
    with pytest.raises(ValueError):
        finite_values(values, 2, "v")


def test_finite_values_allow_bool_for_contact_fields():
    assert finite_values([True, False], 2, "v", allow_bool=True) == [True, False]


def test_validate_positive_accepts_positive_finite():
    validate_positive({"a": 1, "b": 0.5})


@pytest.mark.parametrize(
    "values",
    [{"a": 0}, {"a": -1}, {"a": True}, {"a": math.inf}, {"a": "1"}],
)
def test_validate_positive_rejects(values):
    with pytest.raises(ValueError, match="must be positive and finite"):
        validate_positive(values)


def test_timing_constants_are_positive_and_ordered():
    # The action window is tighter than the command window, and the
    # Pi lease outlasts a single heartbeat window; if a future edit
    # breaks those relationships it should be a deliberate change
    # here, not a silent drift in one consumer.
    assert 0 < ACTION_TIMEOUT_SECONDS < COMMAND_TIMEOUT_SECONDS
    assert HEARTBEAT_TIMEOUT_SECONDS == COMMAND_TIMEOUT_SECONDS
    assert BODY_TIMEOUT_SECONDS == HEARTBEAT_TIMEOUT_SECONDS
    assert PI_LEASE_TIMEOUT_SECONDS > HEARTBEAT_TIMEOUT_SECONDS
