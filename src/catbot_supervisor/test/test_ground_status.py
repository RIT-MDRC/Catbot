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


def test_status_retains_correction_and_does_not_present_stale_confidence():
    status = GroundStatus(enabled=True)
    assert status.status(1)["state"] == "starting"
    status.receive(report(), 2)
    assert status.status(3)["confidence_percent"] == 96.2
    assert status.status(3)["correction_cm"] == -3.1
    stale = status.status(4.01)
    assert stale["state"] == "error" and stale["confidence_percent"] == 0
    assert "stale" in stale["error"]
    status.receive(report(state="resetting", confidence_percent=22), 5)
    assert status.status(5)["state"] == "resetting"


@pytest.mark.parametrize(
    "changes",
    [
        {"state": "idle"},
        {"confidence_percent": 101},
        {"confidence_percent": float("nan")},
        {"correction_cm": float("inf")},
        {"confidence_percent": True},
        {"error": []},
        {"source_detail": {"unexpected": float("nan")}},
        {"operator_cmd_overridden": "false"},
        {"obstruction_seconds": -1},
    ],
)
def test_invalid_source_is_reported_as_error(changes):
    status = GroundStatus(enabled=True)
    status.receive(report(**changes), 1)
    assert status.status(1)["state"] == "error"
    assert status.status(1)["confidence_percent"] == 0


def test_malformed_json_and_disabled_tracker():
    status = GroundStatus()
    assert not status.status(0)["enabled"]
    assert status.status(0)["confidence_percent"] is None
    status.enabled = True
    for data in ("bad json", "[]", "null"):
        status.receive(data, 1)
        assert status.status(1)["state"] == "error"
