"""Physical profile changes reach policy mapping without changing policy layout."""

import json
import math
import subprocess
import sys
from pathlib import Path

import pytest
import torch
from catbot_policy.runtime import ActuatorMapping


def test_resolved_mapping_reaches_real_inference_process(tmp_path):
    from test_runtime import make_bundle

    bundle = make_bundle(tmp_path)
    from mapping_fixture import profile_values

    profile = load_profile(profile_values())
    profile["joints"][ACTION_NAMES[0]]["model_offset_deg"] = 17
    mapping = to_mapping(load_profile(profile))
    runner = Path(__file__).parents[1] / "catbot_policy/inference/run_worker.py"
    result = subprocess.run(
        [
            sys.executable,
            str(runner),
            "--bundle",
            str(bundle),
            "--mapping-json",
            json.dumps(mapping),
        ],
        input="",
        text=True,
        capture_output=True,
        timeout=30,
        check=True,
    )
    ready = json.loads(result.stdout)
    assert ready["type"] == "ready" and ready["verified"]
    assert ready["mapping"]["offsets_degrees"][0] == 17
    assert ready["mapping"]["actuator_names"] == mapping["actuator_names"]


from catbot_description import ACTION_NAMES, load_profile, to_mapping


@pytest.mark.parametrize(
    "sign,offset,low,high", [(1, 12, -25, 50), (-1, -7, -70, 30), (-1, 0, -90, 90)]
)
def test_varied_profile_maps_commands_and_clamps_physical_limits(
    sign, offset, low, high
):
    from mapping_fixture import profile_values

    profile = load_profile(profile_values())
    for joint in profile["joints"].values():
        joint.update(model_sign=sign, model_offset_deg=offset, limits_deg=[low, high])
        # This fixture exercises a rotary transmission, independent of knee reach.
        joint["transmission"] = next(
            name
            for name, transmission in profile["transmissions"].items()
            if "motor_turns_per_actuator_turn" in transmission
        )
    converter = ActuatorMapping(to_mapping(load_profile(profile)))
    model_degrees = [0, 10, -10, 20, -20, 500, -500, 5, -5, 15, -15, 0]
    result = converter.convert(torch.tensor([math.radians(d) for d in model_degrees]))
    assert result == pytest.approx(
        [max(low, min(high, sign * d + offset)) for d in model_degrees]
    )
    assert len(result) == len(ACTION_NAMES)
