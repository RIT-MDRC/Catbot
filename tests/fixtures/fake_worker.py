#!/usr/bin/env python3
"""Stdlib-only adversarial worker; accepts uv-style arguments for launch tests."""

import json
import os
import signal
import sys
import time
from pathlib import Path

if "--preflight" in sys.argv:
    print(
        json.dumps(
            {
                "type": "preflight",
                "available": True,
                "device": sys.argv[sys.argv.index("--device") + 1],
            }
        ),
        flush=True,
    )
    sys.exit(0)

mode = os.environ.get("FAKE_WORKER_MODE", "ready")
if mode == "timeout":
    time.sleep(60)
if mode == "ignore_term":
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
if mode in ("malformed", "oversized", "version", "array"):
    print(
        {
            "malformed": "{",
            "oversized": "x" * 131073,
            "version": '{"version": 999, "type": "ready"}',
            "array": "[]",
        }[mode],
        flush=True,
    )
    time.sleep(60)
else:
    fixture = json.loads(Path(__file__).with_name("contract.json").read_text())
    rollout = "catbot_rollout.worker" in sys.argv
    ready = (
        fixture["rollout"]
        if rollout
        else {
            "version": 1,
            "type": "ready",
            "hardware_startup_version": 1,
            "verified": True,
            "bundle_id": fixture["metadata"]["policy_sha256"],
            "metadata": fixture["metadata"],
            "mapping": fixture["mapping"],
            "dt": 0.02,
            "python_version": sys.version,
            "device": "cpu",
        }
    )
    if not rollout and "--mapping-json" in sys.argv:
        ready["mapping"] = json.loads(sys.argv[sys.argv.index("--mapping-json") + 1])
    if rollout and "--robot-description" in sys.argv:
        # WorkerLaunchSpec removes ROS PYTHONPATH for isolated interpreters.
        sys.path.insert(
            0, str(Path(__file__).resolve().parents[2] / "src/catbot_description")
        )
        from catbot_description import profile_hash, resolve_profile, to_mapping

        description = resolve_profile(
            resolved=sys.argv[sys.argv.index("--robot-description") + 1]
        )
        ready["contract"].update(
            mapping=to_mapping(description),
            robot_profile_sha256=profile_hash(description),
        )
        if description.get("geometry"):
            import hashlib

            ready["contract"].update(
                version=2,
                source_model_sha256=fixture["metadata"]["model_sha256"],
                model_sha256=hashlib.sha256(b"configured test geometry").hexdigest(),
                geometry=description["geometry"],
            )
        if description.get("model"):
            import hashlib

            ready["contract"].update(
                version=2,
                source_model_sha256=fixture["metadata"]["model_sha256"],
                model_sha256=hashlib.sha256(
                    b"configured full model fixture"
                ).hexdigest(),
                model=description["model"],
            )
            if "world" in description:
                ready["contract"]["world"] = description["world"]
    print(json.dumps(ready), flush=True)
    for line in sys.stdin:
        request = json.loads(line)
        if rollout:
            response = {"feedback": fixture["feedback"]}
        elif request.get("type") == "step":
            response = {
                "version": 1,
                "type": "action",
                "id": request["id"],
                "actuator_names": fixture["mapping"]["actuator_names"],
                "positions_degrees": fixture["degrees"],
                "inference_seconds": 0.001,
            }
            if request.get("startup_description") is not None:
                import math

                mapping = ready["mapping"]
                response["positions_degrees"] = [
                    min(
                        hi,
                        max(
                            lo,
                            math.degrees((bounds[0] + bounds[1]) / 2) * sign + offset,
                        ),
                    )
                    for bounds, sign, offset, lo, hi in zip(
                        ready["metadata"]["policy_contract"]["control_ranges"],
                        mapping["signs"],
                        mapping["offsets_degrees"],
                        mapping["minimum_degrees"],
                        mapping["maximum_degrees"],
                    )
                ]
            if request.get("startup_hold"):
                import math

                mapping = ready["mapping"]
                response["actuator_names"] = mapping["actuator_names"]
                response["positions_degrees"] = [
                    math.degrees(value) * sign + offset
                    for value, sign, offset in zip(
                        request["feedback"]["joint_positions"],
                        mapping["signs"],
                        mapping["offsets_degrees"],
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
        print(json.dumps(response), flush=True)
