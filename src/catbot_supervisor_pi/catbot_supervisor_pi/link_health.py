"""Accepted Orin heartbeat state and Pi health freshness for RpiSupervisor.

ActionGate decides whether an Orin heartbeat is accepted. RpiSupervisor
records only accepted heartbeats in LinkHealthStatus. LinkHealthStatus
holds that accepted state plus the latest Pi health sample, applies the
freshness and masking rules, and returns LinkHealthSnapshot values.
LinkHealthStatus never decides heartbeat acceptance, emergency, enable,
or script behavior.
"""

import math
from collections.abc import Mapping
from dataclasses import dataclass
from types import MappingProxyType
from typing import cast

from catbot_supervisor.health import health_reason


@dataclass(frozen=True)
class AcceptedHeartbeat:
    """Orin state carried by one heartbeat ActionGate accepted."""

    action_sequence: int
    policy_active: bool
    policy_present: bool
    preflight_passed: bool
    policy_ready: bool
    policy_verified: bool
    bundle_id: str
    load_error: str


@dataclass(frozen=True)
class LinkHealthSnapshot:
    """Orin link and Pi health state at one instant, masked when stale."""

    orin_fresh: bool
    heartbeat_age_seconds: float | None
    orin_action_sequence: int
    orin_policy_active: bool
    orin_policy_present: bool
    orin_preflight_passed: bool
    orin_policy_ready: bool
    orin_policy_verified: bool
    orin_bundle_id: str
    orin_load_error: str
    # Last accepted values without freshness masking. RpiSupervisor
    # forward_action activation read these fields unmasked before
    # LinkHealthStatus existed; keeping the named fields preserves
    # that exact behavior while status publication uses masked fields.
    last_accepted_orin_policy_ready: bool
    last_accepted_orin_policy_verified: bool
    health_available: bool
    health_reason: str
    health_age_seconds: float | None
    health_sample_monotonic_seconds: float
    health_sample: MappingProxyType[str, object] | None


class LinkHealthStatus:
    """Freshness and masking for accepted Orin state and Pi health."""

    def __init__(
        self,
        *,
        heartbeat_age_seconds: float,
        health_period_seconds: float,
        min_headroom_percent: float,
        max_temperature_c: float,
    ) -> None:
        self._heartbeat_age_seconds = heartbeat_age_seconds
        self._health_period_seconds = health_period_seconds
        self._min_headroom_percent = min_headroom_percent
        self._max_temperature_c = max_temperature_c
        self._accepted_heartbeat_at = None
        self._orin_action_sequence = 0
        self._orin_policy_active = False
        self._orin_policy_present = False
        self._orin_preflight_passed = False
        self._orin_policy_ready = False
        self._orin_policy_verified = False
        self._orin_bundle_id = ""
        self._orin_load_error = ""
        self._health_sample = None

    def record_accepted_heartbeat(
        self, now: float, heartbeat: AcceptedHeartbeat
    ) -> None:
        """Store Orin state from a heartbeat ActionGate accepted at ``now``."""
        self._accepted_heartbeat_at = now
        self._orin_action_sequence = heartbeat.action_sequence
        self._orin_policy_active = heartbeat.policy_active
        self._orin_policy_present = heartbeat.policy_present
        self._orin_preflight_passed = heartbeat.preflight_passed
        self._orin_policy_ready = heartbeat.policy_ready
        self._orin_policy_verified = heartbeat.policy_verified
        self._orin_bundle_id = heartbeat.bundle_id
        self._orin_load_error = heartbeat.load_error

    def record_health_sample(self, sample: Mapping[str, object] | None) -> None:
        """Store the latest Pi health sample dict from PiHealth.sample."""
        self._health_sample = None if sample is None else dict(sample)

    def snapshot(self, now: float) -> LinkHealthSnapshot:
        """Return LinkHealthSnapshot with stale Orin/health state masked."""
        heartbeat_age = (
            None
            if self._accepted_heartbeat_at is None
            else now - self._accepted_heartbeat_at
        )
        orin_fresh = (
            heartbeat_age is not None
            and 0 <= heartbeat_age <= self._heartbeat_age_seconds
        )
        health_reason_text, health_age, health_sample = self._health_at(now)
        return LinkHealthSnapshot(
            orin_fresh=orin_fresh,
            heartbeat_age_seconds=heartbeat_age,
            orin_action_sequence=self._orin_action_sequence if orin_fresh else 0,
            orin_policy_active=bool(self._orin_policy_active and orin_fresh),
            orin_policy_present=bool(self._orin_policy_present and orin_fresh),
            orin_preflight_passed=bool(self._orin_preflight_passed and orin_fresh),
            orin_policy_ready=bool(self._orin_policy_ready and orin_fresh),
            orin_policy_verified=bool(self._orin_policy_verified and orin_fresh),
            orin_bundle_id=self._orin_bundle_id if orin_fresh else "",
            orin_load_error=self._orin_load_error if orin_fresh else "",
            last_accepted_orin_policy_ready=bool(self._orin_policy_ready),
            last_accepted_orin_policy_verified=bool(self._orin_policy_verified),
            health_available=health_sample is not None,
            health_reason=health_reason_text,
            health_age_seconds=health_age,
            health_sample_monotonic_seconds=(
                cast(
                    "float",
                    self._health_sample.get("sample_monotonic_seconds", 0.0),
                )
                if self._health_sample is not None
                else 0.0
            ),
            health_sample=(
                None if health_sample is None else MappingProxyType(health_sample)
            ),
        )

    def _health_at(
        self, now: float
    ) -> tuple[str, float | None, dict[str, object] | None]:
        """Health verdict from a current sample only; stale never passes.

        The sampler runs every health_period_seconds; three periods
        tolerates two missed samples before the last verdict stops
        being presented (or gated on) as current.
        """
        sample = self._health_sample
        if sample is None:
            return "Pi health not sampled", None, None
        at = sample.get("sample_monotonic_seconds")
        if (
            isinstance(at, bool)
            or not isinstance(at, (int, float))
            or not math.isfinite(at)
        ):
            return "Pi health sample stale", None, None
        age = now - at
        if not 0 <= age <= 3 * self._health_period_seconds:
            return "Pi health sample stale", age, None
        reason = health_reason(
            sample, self._min_headroom_percent, self._max_temperature_c
        )
        return reason, age, dict(sample)
