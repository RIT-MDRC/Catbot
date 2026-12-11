"""Measured-pose validation and training-faithful startup without a rate cap."""

import copy
import json
import math

import pytest
import torch
from catbot_policy.runtime import PolicyRuntime
from catbot_policy.startup import startup_pose_reason
from mapping_fixture import mapping_values
from test_runtime import feedback_values, make_bundle


def runtime_at_pose(tmp_path, steps=25):
    path = tmp_path / "mapping.json"
    path.write_text(json.dumps(mapping_values()))
    bundle = make_bundle(tmp_path, {"startup_blend_steps": steps})
    runtime = PolicyRuntime(bundle, path)
    runtime.startup_hold = True
    feedback = feedback_values()
    feedback["joint_positions"] = [0.2, -0.1, -math.pi / 2] * 4
    runtime.update_feedback(feedback, 10)
    return runtime, feedback


def test_hold_seeds_blend_from_latest_measured_pose(tmp_path):
    runtime, feedback = runtime_at_pose(tmp_path)
    commands = []
    for angle in (0.2, 0.3, -0.2):
        feedback["joint_positions"][0] = angle
        runtime.update_feedback(feedback, 10)
        runtime.step(10, lambda names, targets: commands.append(targets))
        assert commands[-1][0] == pytest.approx(math.degrees(angle))
        assert runtime.gait_phase == runtime.gait_blend == 0
        assert runtime.previous_action_delta.count_nonzero() == 0
        assert runtime.startup_step == 0
    runtime.startup_hold = False
    runtime.step(10.02, lambda names, targets: commands.append(targets))
    assert commands[-1] == pytest.approx(commands[-2])
    assert runtime.startup_step == 1


@pytest.mark.parametrize(
    "axis,value,reason", [(0, 1.0, "policy range"), (2, 0.0, "actuator range")]
)
def test_unrepresentable_measured_pose_rejected_without_command(
    tmp_path, axis, value, reason
):
    runtime, feedback = runtime_at_pose(tmp_path)
    feedback["joint_positions"][axis] = value
    runtime.update_feedback(feedback, 10)
    commands = []
    with pytest.raises(ValueError, match=reason):
        runtime.step(10, lambda *args: commands.append(args))
    assert not commands


def test_failed_publish_preserves_history_and_blend_progress(tmp_path):
    runtime, _ = runtime_at_pose(tmp_path)
    runtime.step(10, lambda *_: None)
    original = runtime.previous_action.clone()
    runtime.startup_hold = False

    def fail(*_):
        raise RuntimeError("publication failed")

    with pytest.raises(RuntimeError, match="publication failed"):
        runtime.step(10.02, fail)
    torch.testing.assert_close(runtime.previous_action, original)
    assert runtime.startup_step == 0


def test_after_blend_action_history_is_smoothed_action_without_rate_cap(tmp_path):
    runtime, feedback = runtime_at_pose(tmp_path)
    runtime.step(10, lambda *_: None)
    runtime.startup_hold = False
    for i in range(25):
        now = 10 + (i + 1) * runtime.dt
        runtime.update_feedback(feedback, now)
        runtime.step(now, lambda *_: None)
    assert runtime.startup_step == 25
    old = runtime.previous_action.clone()
    with torch.inference_mode():
        raw = runtime.actor(runtime.observation())[0].clamp(-1, 1)
    expected = (
        runtime.settings["action_smoothing"] * old
        + (1 - runtime.settings["action_smoothing"]) * raw
    ) * (runtime.half_range > 0)
    commands = []
    now += runtime.dt
    runtime.update_feedback(feedback, now)
    runtime.step(now, lambda names, targets: commands.append(targets))
    torch.testing.assert_close(runtime.previous_action, expected)
    torch.testing.assert_close(runtime.previous_action_delta, expected - old)
    assert commands[-1] == pytest.approx(
        runtime.mapping.convert(runtime.center + expected * runtime.half_range)
    )


def test_readiness_checks_policy_and_hardware_ranges_without_clamping():
    mapping = mapping_values()
    contract = {"control_ranges": [[-0.7, 0.7], [-0.7, 0.7], [-math.pi, 0]] * 4}
    positions = dict.fromkeys(mapping["actuator_names"], 0.0)
    assert startup_pose_reason(contract, mapping, positions) == ""
    name = mapping["actuator_names"][0]
    positions[name] = 50
    assert name in startup_pose_reason(contract, mapping, positions)
    positions[name] = float("nan")
    assert "Invalid" in startup_pose_reason(contract, mapping, positions)
    assert "roster" in startup_pose_reason(contract, mapping, {})
    positions[name] = 0
    altered = copy.deepcopy(mapping)
    altered["minimum_degrees"][0] = 1
    assert "actuator range" in startup_pose_reason(contract, altered, positions)
