"""LinkHealthStatus freshness rules hold without RpiSupervisor or ROS."""

import math

import pytest
from catbot_supervisor_pi.link_health import AcceptedHeartbeat, LinkHealthStatus


def make_link_health():
    return LinkHealthStatus(
        heartbeat_age_seconds=1.0,
        health_period_seconds=1.0,
        min_headroom_percent=10.0,
        max_temperature_c=80.0,
    )


def record_heartbeat(link_health, now=100.0):
    link_health.record_accepted_heartbeat(
        now,
        AcceptedHeartbeat(
            action_sequence=7,
            policy_active=True,
            policy_present=True,
            preflight_passed=True,
            policy_ready=True,
            policy_verified=True,
            bundle_id="b" * 64,
            load_error="",
        ),
    )


def health_sample(at):
    return {
        "sample_monotonic_seconds": at,
        "errors": [],
        "interface_state": "up",
        "temperature_c": 40.0,
        "system_cpu_headroom_percent": 50.0,
    }


def test_snapshot_masks_orin_state_after_heartbeat_age_boundary():
    link_health = make_link_health()
    record_heartbeat(link_health)

    fresh = link_health.snapshot(101.0)
    assert fresh.orin_fresh is True
    assert math.isclose(fresh.heartbeat_age_seconds, 1.0)
    assert fresh.orin_action_sequence == 7
    assert fresh.orin_policy_ready is True
    assert fresh.orin_bundle_id == "b" * 64

    stale = link_health.snapshot(101.01)
    assert stale.orin_fresh is False
    assert stale.orin_action_sequence == 0
    assert stale.orin_policy_active is False
    assert stale.orin_policy_present is False
    assert stale.orin_preflight_passed is False
    assert stale.orin_policy_ready is False
    assert stale.orin_policy_verified is False
    assert not stale.orin_bundle_id
    assert not stale.orin_load_error
    # forward_action activation read ready/verified unmasked before
    # LinkHealthStatus existed; last-accepted fields preserve that.
    assert stale.last_accepted_orin_policy_ready is True
    assert stale.last_accepted_orin_policy_verified is True


def test_snapshot_without_accepted_heartbeat_is_not_fresh():
    snapshot = make_link_health().snapshot(100.0)
    assert snapshot.orin_fresh is False
    assert snapshot.heartbeat_age_seconds is None
    assert snapshot.orin_policy_ready is False
    assert snapshot.last_accepted_orin_policy_ready is False


def test_health_reason_requires_current_sample_and_recovers():
    link_health = make_link_health()
    assert link_health.snapshot(100.0).health_reason == "Pi health not sampled"
    assert link_health.snapshot(100.0).health_available is False

    link_health.record_health_sample(health_sample(100.0))
    current = link_health.snapshot(103.0)
    assert current.health_available is True
    assert not current.health_reason
    assert math.isclose(current.health_age_seconds, 3.0)
    assert math.isclose(current.health_sample["temperature_c"], 40.0)

    stale = link_health.snapshot(103.01)
    assert stale.health_available is False
    assert stale.health_reason == "Pi health sample stale"
    assert stale.health_sample is None
    assert math.isclose(stale.health_sample_monotonic_seconds, 100.0)

    link_health.record_health_sample(health_sample(103.01))
    recovered = link_health.snapshot(103.01)
    assert recovered.health_available is True
    assert not recovered.health_reason


@pytest.mark.parametrize("at", [None, "100", True, float("nan"), float("inf")])
def test_health_sample_with_invalid_timestamp_is_stale(at):
    link_health = make_link_health()
    sample = health_sample(100.0)
    sample["sample_monotonic_seconds"] = at
    link_health.record_health_sample(sample)
    snapshot = link_health.snapshot(100.0)
    assert snapshot.health_available is False
    assert snapshot.health_reason == "Pi health sample stale"
    assert snapshot.health_age_seconds is None


def test_snapshot_health_sample_is_read_only_copy():
    link_health = make_link_health()
    sample = health_sample(100.0)
    link_health.record_health_sample(sample)
    sample["temperature_c"] = 99.0
    snapshot = link_health.snapshot(100.0)
    assert math.isclose(snapshot.health_sample["temperature_c"], 40.0)
    with pytest.raises(TypeError):
        snapshot.health_sample["temperature_c"] = 99.0
