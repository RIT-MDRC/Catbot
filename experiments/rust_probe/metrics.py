"""Definitions and verdicts shared by the report and offline checks."""

import math
from itertools import pairwise

PERIOD_NS = 20_000_000
DEFINITIONS = {
    "timing": (
        "Monotonic nanoseconds. Nearest-rank percentiles in ms. RTT "
        "includes both DDS legs and driver scheduling."
    ),
    "timer": (
        "Absolute error from 20 ms between consecutive received callback "
        "timestamps. Exclude sequence gaps. Missed slots = sum(max(0, "
        "floor(interval/20ms)-1)) for adjacent ticks."
    ),
    "resources": (
        "Child user+system CPU as percent of one core over measurement "
        "window. Peak sampled resident MiB from /proc at 5 Hz."
    ),
    "pass": (
        "All named checks true in both processes. No relative performance "
        "threshold. Require at least 90% nominal timer samples and 90% "
        "scheduled sends, every sent request answered correctly, no "
        "missing ticks within observed sequence, and verified reverse "
        "calls."
    ),
    "scope": (
        "Pi-local synthetic ROS loop only. No CAN, physical latency, "
        "production baseline or Orin inference."
    ),
}


def distribution(samples: list[int]) -> dict:
    ordered = sorted(samples)
    if not ordered:
        return {}
    return {
        key: ordered[math.ceil(len(ordered) * p / 100) - 1] / 1e6
        for key, p in [("p50", 50), ("p95", 95), ("p99", 99), ("max", 100)]
    }


def summarize(data: dict) -> dict:
    ticks = data["ticks"]
    intervals = [b[1] - a[1] for a, b in pairwise(ticks) if b[0] == a[0] + 1]
    checks = data["checks"]
    checks["timer"] = (
        len(ticks) >= 0.9 * data["expected"]
        and len(intervals) == len(ticks) - 1
        and all(t > 0 for t in intervals)
    )
    checks["driver"] = len(data["sent"]) >= 0.9 * data["expected"]
    for key in ("action", "service"):
        sent = data["sent" if key == "action" else "calls"]
        checks[key] = bool(sent) and sorted(sent) == sorted(data[key])
    checks["peer"] = bool(data["peer"]) and sorted(data["peer"]) == sorted(
        data["verified"]
    )
    checks["resources"] = bool(data["rss_mib"]) and data["cpu_percent"] >= 0
    return {
        "pass": all(
            checks.get(k) is True
            for k in (
                "timer",
                "driver",
                "action",
                "service",
                "peer",
                "resources",
                "parameter",
                "shutdown",
            )
        )
        and all(checks.values()),
        "ready_ms": data["ready_ms"],
        "tick_count": len(ticks),
        "missed_slots": sum(max(0, t // PERIOD_NS - 1) for t in intervals),
        "cpu_percent": data["cpu_percent"],
        "peak_rss_mib": max(data["rss_mib"], default=None),
        **{
            f"{key}_ms_{stat}": value
            for key, samples in (
                ("jitter", [abs(t - PERIOD_NS) for t in intervals]),
                ("action_rtt", list(data["action"].values())),
                ("service_rtt", list(data["service"].values())),
            )
            for stat, value in distribution(samples).items()
        },
    }
