"""Ground tracker reporting cannot masquerade as a link/MC safety verdict."""

import json

import pytest
from catbot_supervisor.ground_status import GroundStatus


def report(**changes):
    return json.dumps(
        {
            "state": "active",
            "confidence_percent": 96.2,
            "correction_cm": -3.1,
            "error": "",
            **changes,
        }
    )


def test_fresh_report_recovers_after_source_timeout():
    status = GroundStatus(enabled=True)
    status.receive(report(), 2.0)
    assert status.status(4.01)["state"] == "error"
    status.receive(
        report(state="resetting", confidence_percent=22.0, correction_cm=0.8), 5.0
    )
    recovered = status.status(5.0)
    assert recovered["state"] == "resetting"
    assert recovered["confidence_percent"] == 22.0
    assert recovered["correction_cm"] == 0.8
    assert recovered["error"] == ""


def test_enabled_tracker_waits_for_first_source_report():
    waiting = GroundStatus(enabled=True).status(1.0)
    assert waiting["enabled"] is True
    assert waiting["state"] == "starting"
    assert waiting["confidence_percent"] == 0.0
    assert waiting["correction_cm"] is None
    assert "Waiting" in waiting["error"]


@pytest.mark.parametrize("confidence,state", [(0.0, "resetting"), (100.0, "active")])
def test_zero_and_full_confidence_are_valid_reports(confidence, state):
    status = GroundStatus(enabled=True)
    status.receive(report(confidence_percent=confidence, state=state), 1.0)
    result = status.status(1.0)
    assert result["state"] == state
    assert result["confidence_percent"] == confidence


@pytest.mark.parametrize(
    "now,state",
    [(9.999, "error"), (10.0, "active"), (12.0, "active"), (12.001, "error")],
)
def test_only_current_source_status_is_presented_as_current(now, state):
    status = GroundStatus(enabled=True)
    status.receive(report(), 10.0)
    result = status.status(now)
    assert result["enabled"] is True
    assert result["state"] == state
    if state == "active":
        assert result["confidence_percent"] == 96.2
        assert result["correction_cm"] == -3.1
    else:
        assert result["confidence_percent"] == 0
        assert result["correction_cm"] is None
        assert "stale" in result["error"]


@pytest.mark.parametrize(
    "changes",
    [
        {"state": "idle"},
        {"confidence_percent": -0.1},
        {"confidence_percent": 101},
        {"confidence_percent": float("nan")},
        {"correction_cm": float("inf")},
        {"confidence_percent": True},
        {"error": []},
        {"source_detail": {"unexpected": float("nan")}},
        {"operator_cmd_overridden": "false"},
        {"obstruction_seconds": -1},
        {"obstruction_seconds": True},
        {"obstruction_seconds": False},
    ],
)
def test_invalid_source_is_reported_as_error(changes):
    status = GroundStatus(enabled=True)
    status.receive(report(**changes), 1)
    assert status.status(1)["state"] == "error"
    assert status.status(1)["confidence_percent"] == 0


@pytest.mark.parametrize("data", ["bad json", "[]", "null"])
def test_malformed_source_report_cannot_present_old_confidence(data):
    status = GroundStatus(enabled=True)
    status.receive(report(), 1.0)
    status.receive(data, 2.0)
    result = status.status(2.0)
    assert result["state"] == "error"
    assert result["confidence_percent"] == 0
    assert result["correction_cm"] is None
    assert result["error"]


def test_disabled_tracker_does_not_claim_an_incoming_source_error():
    status = GroundStatus(enabled=False)
    status.receive(report(state="error", error="Floor obstructed"), 1.0)
    disabled = status.status(1.0)
    assert disabled["enabled"] is False
    assert disabled["confidence_percent"] is None
    assert disabled["correction_cm"] is None
    assert disabled["error"] == ""
