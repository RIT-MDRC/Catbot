#!/usr/bin/env python3
"""Stdlib-only adversarial worker; accepts uv-style arguments for launch tests."""

import hashlib
import json
import os
import signal
import sys
import time
from pathlib import Path

PROJECT_ROOT_DIR = Path(__file__).resolve().parents[2]

JsonValue = str | int | float | bool | None | list["JsonValue"] | dict[str, "JsonValue"]


def emit(line: str) -> None:
    sys.stdout.write(line + "\n")
    sys.stdout.flush()


def _json_value(value: object) -> JsonValue:
    if isinstance(value, dict):
        result: dict[str, JsonValue] = {}
        for key, item in value.items():
            if not isinstance(key, str):
                raise TypeError("JSON object keys must be strings")
            result[key] = _json_value(item)
        return result
    if isinstance(value, list):
        return [_json_value(item) for item in value]
    if isinstance(value, (str, int, float, bool)) or value is None:
        return value
    raise TypeError(f"not a JSON value: {type(value).__name__}")


def _parse_json(text: str) -> JsonValue:
    return _json_value(json.loads(text))


def _json_object(value: JsonValue) -> dict[str, JsonValue]:
    if isinstance(value, dict):
        return value
    raise TypeError("expected a JSON object")


def _json_array(value: JsonValue) -> list[JsonValue]:
    if isinstance(value, list):
        return value
    raise TypeError("expected a JSON array")


def _json_number(value: JsonValue) -> int | float:
    if isinstance(value, (int, float)):
        return value
    raise TypeError("expected a JSON number")


if "--preflight" in sys.argv:
    emit(
        json.dumps({
            "type": "preflight",
            "available": True,
            "device": sys.argv[sys.argv.index("--device") + 1],
        })
    )
    sys.exit(0)

mode = os.environ.get("FAKE_WORKER_MODE", "ready")
if mode == "timeout":
    time.sleep(60)
if mode == "ignore_term":
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
if mode in ("malformed", "oversized", "version", "array"):
    emit(
        {
            "malformed": "{",
            "oversized": "x" * 131073,
            "version": '{"version": 999, "type": "ready"}',
            "array": "[]",
        }[mode]
    )
    time.sleep(60)
else:
    fixture = _json_object(
        _parse_json(Path(__file__).with_name("contract.json").read_text())
    )
    rollout = "catbot_rollout.worker" in sys.argv
    ready: dict[str, JsonValue] = (
        _json_object(fixture["rollout"])
        if rollout
        else {
            "version": 1,
            "type": "ready",
            "hardware_startup_version": 3,
            "verified": True,
            "bundle_id": _json_object(fixture["metadata"])["policy_sha256"],
            "metadata": fixture["metadata"],
            "mapping": fixture["mapping"],
            "dt": 0.02,
            "python_version": sys.version,
            "device": "cpu",
        }
    )
    if rollout and "--robot-description" in sys.argv:
        # Match the real worker's stdlib profile contract without loading physics.
        sys.path.insert(
            0,
            os.environ.get(
                "CATBOT_DESCRIPTION_PACKAGE_ROOT",
                str(PROJECT_ROOT_DIR / "src/catbot_description"),
            ),
        )
        from catbot_description import load_profile, profile_hash, to_mapping

        description = load_profile(
            json.loads(sys.argv[sys.argv.index("--robot-description") + 1])
        )
        contract = _json_object(ready["contract"])
        contract["robot_profile_sha256"] = profile_hash(description)
        contract["mapping"] = _json_value(to_mapping(description))
        for key in ("geometry", "model", "world"):
            if key in description:
                contract[key] = _json_value(description[key])
        if description.get("geometry") or description.get("model"):
            contract["version"] = 2
            contract["source_model_sha256"] = contract["model_sha256"]
            contract["model_sha256"] = hashlib.sha256(
                json.dumps(description, sort_keys=True).encode()
            ).hexdigest()
    elif not rollout and "--mapping-json" in sys.argv:
        ready["mapping"] = _parse_json(sys.argv[sys.argv.index("--mapping-json") + 1])
    emit(json.dumps(ready))
    for line in sys.stdin:
        request = _json_object(_parse_json(line))
        response: dict[str, JsonValue]
        if rollout:
            response = {"feedback": fixture["feedback"]}
        elif request.get("type") == "step":
            response = {
                "version": 1,
                "type": "action",
                "id": request["id"],
                "actuator_names": _json_object(fixture["mapping"])["actuator_names"],
                "positions_degrees": fixture["degrees"],
                "inference_seconds": 0.001,
            }
            if request.get("startup_hold"):
                import math

                mapping = _json_object(ready["mapping"])
                response["actuator_names"] = mapping["actuator_names"]
                response["positions_degrees"] = [
                    math.degrees(_json_number(value)) * _json_number(sign)
                    + _json_number(offset)
                    for value, sign, offset in zip(
                        _json_array(
                            _json_object(request["feedback"])["joint_positions"]
                        ),
                        _json_array(mapping["signs"]),
                        _json_array(mapping["offsets_degrees"]),
                        strict=True,
                    )
                ]
        elif request.get("type") == "ack":
            response = {
                "version": 1,
                "type": "done",
                "id": request["id"],
                "published": request["published"],
            }
        else:
            response = {"version": 1, "type": "echo", "request": request}
        emit(json.dumps(response))
