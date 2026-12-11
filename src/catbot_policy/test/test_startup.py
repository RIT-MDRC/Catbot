"""Startup begins at the measured pose, then policy targets are unlimited."""

import copy
import math

import pytest
import torch
from catbot_policy.runtime import PolicyRuntime
from catbot_policy.startup import startup_pose_reason
from mapping_fixture import mapping_values
from test_runtime import feedback_values, make_bundle


def runtime_at_pose(tmp_path, settings=None):
    import json

    mapping = mapping_values()
    path = tmp_path / "mapping.json"
    path.write_text(json.dumps(mapping))
    runtime = PolicyRuntime(make_bundle(tmp_path, settings), path)
    runtime.require_startup_hold()
    feedback = feedback_values()
    feedback["joint_positions"] = [0.2, -0.1, -math.pi / 2] * 4
    runtime.update_feedback(feedback, 10)
    return runtime, feedback


def test_holds_latest_measured_pose_without_advancing_episode(tmp_path):
    runtime, feedback = runtime_at_pose(tmp_path)
    runtime.set_command([1, 0, 0])
    commands = []
    for angle in (0.2, 0.3, -0.2):
        feedback["joint_positions"][0] = angle
        runtime.update_feedback(feedback, 10)
        runtime.step(10, lambda names, targets: commands.append(targets))
        assert commands[-1][0] == pytest.approx(math.degrees(angle))
        assert runtime.gait_phase == runtime.gait_blend == 0
        assert runtime.previous_action_delta.count_nonzero() == 0

    held_action = runtime.previous_action.clone()
    previous = commands[-1]
    runtime.startup_hold = False
    runtime.step(10.02, lambda names, targets: commands.append(targets))

    # No policy-side rate cap: the first policy step publishes the full
    # smoothed demand, even though it is far more than a startup-limiter
    # step from the held pose. The test bundle has no startup blend steps.
    expected_action = 0.8 * held_action + 0.2
    torch.testing.assert_close(runtime.previous_action, expected_action)
    torch.testing.assert_close(
        runtime.previous_action_delta, expected_action - held_action
    )
    assert max(abs(a - b) for a, b in zip(previous, commands[-1])) > 0.3
    assert runtime.gait_phase > 0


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


def test_failed_publish_preserves_motion_history(tmp_path):
    runtime, _ = runtime_at_pose(tmp_path)
    runtime.step(10, lambda *_: None)
    original = runtime.previous_action.clone()
    runtime.startup_hold = False

    def fail(*_):
        raise RuntimeError("publication failed")

    with pytest.raises(RuntimeError, match="publication failed"):
        runtime.step(10.02, fail)
    torch.testing.assert_close(runtime.previous_action, original)
    assert runtime.startup_hold_published


@pytest.mark.parametrize("failed_hold", [False, True])
def test_activation_requires_a_successful_hold_and_can_recover(tmp_path, failed_hold):
    runtime, _ = runtime_at_pose(tmp_path)
    original = runtime.previous_action.clone()

    def fail(*_):
        raise RuntimeError("publication failed")

    if failed_hold:
        with pytest.raises(RuntimeError, match="publication failed"):
            runtime.step(10, fail)
    runtime.startup_hold = False
    commands = []
    with pytest.raises(ValueError, match="successfully published measured-pose hold"):
        runtime.step(10.02, lambda *args: commands.append(args))
    assert not commands
    assert not runtime.startup_hold_published
    torch.testing.assert_close(runtime.previous_action, original)
    assert runtime.gait_phase == runtime.gait_blend == 0

    runtime.require_startup_hold()
    runtime.step(10.04, lambda names, targets: commands.append(targets))
    held = commands[-1]
    runtime.startup_hold = False
    runtime.step(10.06, lambda names, targets: commands.append(targets))
    assert max(abs(a - b) for a, b in zip(held, commands[-1])) > 0.3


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


def test_startup_blend_engages_explicitly_after_measured_hold(tmp_path):
    runtime, _ = runtime_at_pose(tmp_path, {"startup_blend_steps": 25})
    commands = []
    runtime.step(10, lambda names, targets: commands.append(targets))
    held = commands[-1]
    held_action = runtime.previous_action.clone()
    assert runtime.startup_step == 0
    runtime.startup_hold = False
    runtime.step(10.02, lambda names, targets: commands.append(targets))
    # Blend weight 0 on the first policy step reproduces the measured pose;
    # previous_action is that applied (post-blend) action, as in training.
    assert commands[-1] == pytest.approx(held)
    torch.testing.assert_close(runtime.previous_action, held_action)
    assert runtime.startup_step == 1
    runtime.step(10.04, lambda names, targets: commands.append(targets))
    assert commands[-1] != pytest.approx(held)
    assert runtime.startup_step == 2


def test_after_blend_action_history_is_smoothed_action_without_rate_cap(tmp_path):
    runtime, feedback = runtime_at_pose(tmp_path, {"startup_blend_steps": 25})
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


def test_requiring_hold_again_invalidates_the_previous_hold(tmp_path):
    runtime, _ = runtime_at_pose(tmp_path)
    runtime.step(10, lambda *_: None)
    assert runtime.startup_hold_published
    runtime.startup_hold = False
    runtime.step(10.02, lambda *_: None)
    # A second activation in the same runtime lifetime must publish a
    # fresh measured-pose hold; the previous one cannot satisfy it.
    runtime.require_startup_hold()
    assert not runtime.startup_hold_published
    runtime.startup_hold = False
    commands = []
    with pytest.raises(ValueError, match="successfully published measured-pose hold"):
        runtime.step(10.04, lambda *args: commands.append(args))
    assert not commands
    runtime.require_startup_hold()
    runtime.step(10.06, lambda names, targets: commands.append(targets))
    assert commands and runtime.startup_hold_published
