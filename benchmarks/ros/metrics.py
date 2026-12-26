"""Definitions and verdicts shared by the report and offline checks."""

import math
from itertools import pairwise, starmap
from statistics import median

PERIOD_NS = 20_000_000
SUPERVISOR_WARMUP = 250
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
        "Host-local synthetic ROS loop only. No CAN, physical latency, "
        "production baseline or Orin inference."
    ),
}


def next_deadline(due: int, sent: int) -> int:
    """Keep the nominal phase, but skip slots less than half a period away."""
    return due + (1 + (sent - due + PERIOD_NS // 2 - 1) // PERIOD_NS) * PERIOD_NS


def trace_delivery(data: dict, lines: list[str]) -> dict:
    published = {"ack": set(), "tick": set()}
    for line in lines:
        key, _, value = line.partition(" ")
        if key in published:
            published[key].add(int(value))
    missing = data["sent"].keys() - data["action"].keys()
    observed = {seq for seq, _ in data["ticks"]}
    gaps = set(range(min(observed), max(observed))) - observed if observed else set()
    return {
        "no_ack_published": sorted(missing - published["ack"]),
        "ack_published_unseen": sorted(missing & published["ack"]),
        "tick_published_unseen": sorted(gaps & published["tick"]),
        "no_tick_published": sorted(gaps - published["tick"]),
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
        "missing_ticks": sum(max(0, b[0] - a[0] - 1) for a, b in pairwise(ticks)),
        "actions_sent": len(data["sent"]),
        "missing_acks": len(data["sent"].keys() - data["action"].keys()),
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


def supervisor_comparison(baseline: dict, candidate: dict) -> dict:
    """Phase 2 compares the Rust node against a passing Phase 0 Python probe."""
    reference = baseline["python"]["summary"]
    keys = ("jitter_ms_p99", "action_rtt_ms_p99")
    checks = {
        "baseline": reference["pass"] is True,
        "backend": candidate["backend"] == "rust",
        "delivery": (
            candidate["actions"] >= reference["actions_sent"] > 0
            and candidate["commands"] == candidate["actions"] + SUPERVISOR_WARMUP + 1
            and candidate["ticks"] >= candidate["actions"] * 0.9
        ),
        **{key: 0 <= candidate[key] <= reference[key] < math.inf for key in keys},
    }
    return {
        "pass": all(checks.values()),
        "checks": checks,
        "python_probe": {key: reference[key] for key in keys},
        "rust_supervisor": {key: candidate[key] for key in keys},
    }


def repeated_comparison(trials: list[tuple[dict, dict]]) -> dict:
    """Use median p99 across runs, preserving every individual verdict."""
    if not trials:
        raise ValueError("No timing trials")
    runs = list(starmap(supervisor_comparison, trials))
    metrics = ("jitter_ms_p99", "action_rtt_ms_p99")
    sides = ("python_probe", "rust_supervisor")
    medians = {
        side: {key: median(run[side][key] for run in runs) for key in metrics}
        for side in sides
    }
    valid = all(
        all(run["checks"][key] for key in ("baseline", "backend", "delivery"))
        and all(0 <= run[side][key] < math.inf for side in sides for key in metrics)
        for run in runs
    )
    return {
        "pass": valid
        and all(
            medians["rust_supervisor"][key] <= medians["python_probe"][key]
            for key in metrics
        ),
        "valid": valid,
        "median": medians,
        "runs": runs,
    }
