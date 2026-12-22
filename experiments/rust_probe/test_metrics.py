"""Offline checks use synthetic samples and never generate a Pi report."""

import unittest

from metrics import PERIOD_NS, summarize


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
    def test_missing_evidence(self) -> None:
        for key in ("action", "service", "verified", "rss_mib", "ticks", "checks"):
            with self.subTest(key=key):
                data = samples()
                data[key].clear()
                assert not summarize(data)["pass"]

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
