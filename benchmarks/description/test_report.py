"""Offline controls for paired comparisons."""

import copy
import json
import tempfile
import unittest
from pathlib import Path

from report import OPERATIONS, compare, summarize


def samples():
    case: dict[str, dict] = {
        key: {"elapsed_ns": 100, "result": True} for key in OPERATIONS
    }
    case["foundation"]["result"] = {
        "actuator": {"a": {}, "b": {}},
        "odrive_motor": {},
        "actuator_motion_profile": {},
    }
    return case


def rejection_reason(reference, candidate):
    try:
        compare(reference, candidate)
    except ValueError as error:
        return str(error)
    raise AssertionError("mismatched outputs accepted")


class Comparison(unittest.TestCase):
    def test_rejects_changed_type_and_device_order(self):
        reference = samples()
        other = copy.deepcopy(reference)
        other["mapping"]["result"] = 1
        assert rejection_reason(reference, other) == "mapping outputs differ"
        other = copy.deepcopy(reference)
        other["foundation"]["result"]["actuator"] = {"b": {}, "a": {}}
        assert rejection_reason(reference, other) == "foundation device order differs"

    def test_normalizes_batches(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            for index, elapsed in enumerate([100, 900, 200]):
                record = samples()
                (folder / f"{index}.rust").write_text(
                    json.dumps(record), encoding="utf-8"
                )
                record["hash"]["elapsed_ns"] = elapsed
                (folder / f"{index}.python").write_text(
                    json.dumps(record), encoding="utf-8"
                )
            result = summarize(folder, 10, 3)["hash"]
        assert result["python_median_ns"] == 20
        assert result["python_over_rust"] == 2
