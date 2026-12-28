"""Offline checks use synthetic samples and never generate a Pi report."""

import math
import unittest

from metrics import (
    PERIOD_NS,
    next_deadline,
    repeated_comparison,
    summarize,
    supervisor_comparison,
    trace_delivery,
)


def samples() -> dict:
    return {
        "expected": 50,
        "ticks": [[i, i * PERIOD_NS] for i in range(50)],
        "sent": dict.fromkeys(range(50), 0),
        "action": dict.fromkeys(range(50), 1000000),
        "calls": {1: 0},
        "service": {1: 2000000},
        "peer": [10],
        "verified": [10],
        "rss_mib": [10, 20],
        "cpu_percent": 12,
        "checks": {"parameter": True, "shutdown": True},
        "ready_ms": 50,
    }


class Verdict(unittest.TestCase):
    def test_late_send_skips_imminent_slot(self) -> None:
        assert next_deadline(0, 100_000) == PERIOD_NS
        assert next_deadline(0, 19_400_000) == 2 * PERIOD_NS
        assert next_deadline(0, 79_400_000) == 5 * PERIOD_NS

    def test_classify_unseen_messages(self) -> None:
        data = samples()
        del data["action"][3]
        del data["action"][5]
        del data["ticks"][6:8]
        result = trace_delivery(data, ["ack 3", "verified 10", "tick 7"])
        assert result["no_ack_published"] == [5]
        assert result["ack_published_unseen"] == [3]
        assert result["no_tick_published"] == [6]
        assert result["tick_published_unseen"] == [7]

    def test_missing_evidence(self) -> None:
        for key in ("action", "service", "verified", "rss_mib", "ticks", "checks"):
            with self.subTest(key=key):
                data = samples()
                data[key].clear()
                assert not summarize(data)["pass"]

    def test_delivery_counts(self) -> None:
        data = samples()
        del data["ticks"][3:6]
        del data["action"][4]
        result = summarize(data)
        assert result["missing_ticks"] == 3
        assert result["missing_acks"] == 1
        assert result["actions_sent"] == 50
        assert not result["pass"]

    def test_gap_and_wrong_reply(self) -> None:
        data = samples()
        data["ticks"].pop(4)
        assert not summarize(data)["pass"]
        data = samples()
        data["service"] = {2: 2000000}
        assert not summarize(data)["pass"]

    def test_timing_and_verdict(self) -> None:
        data = samples()
        data["ticks"][-1][1] += 41000000
        result = summarize(data)
        assert result["pass"]
        assert result["jitter_ms_p95"] == 0
        assert result["jitter_ms_p99"] == 41
        assert result["missed_slots"] == 2
        assert result["service_rtt_ms_max"] == 2

    def test_supervisor_requires_delivery_and_both_percentiles(self) -> None:
        summary = summarize(samples())
        baseline = {"python": {"summary": summary}}
        result = dict(summary, backend="rust", actions=50, commands=301, ticks=50)
        assert supervisor_comparison(baseline, result)["pass"]
        for key, value in [
            ("backend", "python"),
            ("commands", 300),
            ("ticks", 1),
            ("jitter_ms_p99", 2),
            ("action_rtt_ms_p99", 2),
            ("action_rtt_ms_p99", float("nan")),
        ]:
            assert not supervisor_comparison(baseline, {**result, key: value})["pass"]
        summary["pass"] = False
        assert not supervisor_comparison(baseline, result)["pass"]

    def test_median_never_masks_lost_delivery(self) -> None:
        summary = summarize(samples())
        base = {"python": {"summary": summary}}
        good = dict(summary, backend="rust", actions=50, commands=301, ticks=50)
        slow = dict(good, action_rtt_ms_p99=42)
        trials = [(base, good), (base, slow), (base, good)]
        result = repeated_comparison(trials)
        assert result["pass"]
        assert not result["runs"][1]["pass"]
        assert not repeated_comparison([*trials, (base, slow)])["pass"]
        for bad in [dict(slow, commands=300), dict(slow, jitter_ms_p99=math.inf)]:
            assert not repeated_comparison([*trials, (base, bad)])["pass"]
