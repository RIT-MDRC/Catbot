"""Cross-machine timing contract: freshness windows both sides reason about.

Each hop still zeroes stale commands independently; these constants only
single-source the values so the relationship between hops is visible in
one place. Machine-local periods (encoder logging, health ticks, ...)
stay with their owners.
"""

# Foundation declares the Orin heartbeat stale after this long.
HEARTBEAT_TIMEOUT_SECONDS = 0.5
# Policy node and sim bridge zero operator commands older than this.
COMMAND_TIMEOUT_SECONDS = 0.5
# Orin supervisor declares policy actions stale after this long.
# Canonical value is the production launcher's; orin_supervisor.yaml
# and ORIN_DEFAULTS are pinned to it by test.
ACTION_TIMEOUT_SECONDS = 0.4
# Pi supervisor declares body state stale after this long.
BODY_TIMEOUT_SECONDS = 0.5
# Orin supervisor declares the Pi lease lost after this long.
# Canonical value is the production launcher's (see above).
PI_LEASE_TIMEOUT_SECONDS = 2.0
