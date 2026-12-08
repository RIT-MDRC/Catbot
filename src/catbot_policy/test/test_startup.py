"""Startup begins at measured pose and obeys the joint-space activation limit."""

import copy
import math

import pytest
import torch
from catbot_policy.runtime import PolicyRuntime
from catbot_policy.startup import ActivationLimiter, startup_pose_reason
from mapping_fixture import mapping_values
from test_runtime import feedback_values, make_bundle

# 15 deg/s over one 20 ms step is 0.3 degrees of joint travel.
ACTIVATION_RATE = 15.0


def runtime_at_pose(tmp_path):
    import json

    mapping = mapping_values()
    path = tmp_path / "mapping.json"
    path.write_text(json.dumps(mapping))
    runtime = PolicyRuntime(make_bundle(tmp_path), path)
    runtime.prepare_activation(ACTIVATION_RATE)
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
    assert runtime.startup_limiter.active
    previous = commands[-1]
    runtime.startup_hold = False
    runtime.step(10.02, lambda names, targets: commands.append(targets))
    # 15 deg/s at 20 ms: at most 0.3 degrees of joint travel in one step.
    assert max(abs(a - b) for a, b in zip(previous, commands[-1])) <= 0.3 + 1e-6
    assert runtime.gait_phase > 0
    assert runtime.startup_limiter.active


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


def test_failed_publish_preserves_startup_motion_history(tmp_path):
    runtime, _ = runtime_at_pose(tmp_path)
    runtime.step(10, lambda *_: None)
    original = runtime.previous_action.clone()
    targets = list(runtime.startup_targets)
    runtime.startup_hold = False

    def fail(*_):
        raise RuntimeError("publication failed")

    with pytest.raises(RuntimeError, match="publication failed"):
        runtime.step(10.02, fail)
    torch.testing.assert_close(runtime.previous_action, original)
    assert runtime.startup_targets == targets
    assert runtime.startup_limiter.active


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
    assert runtime.startup_targets is None
    assert runtime.startup_published_at is None
    assert runtime.startup_limiter.active
    torch.testing.assert_close(runtime.previous_action, original)
    assert runtime.gait_phase == runtime.gait_blend == 0

    runtime.startup_hold = True
    runtime.step(10.04, lambda names, targets: commands.append(targets))
    held = commands[-1]
    runtime.startup_hold = False
    runtime.step(10.06, lambda names, targets: commands.append(targets))
    assert max(abs(a - b) for a, b in zip(held, commands[-1])) <= 0.3 + 1e-6


def test_startup_ends_when_it_catches_current_action(tmp_path):
    runtime, feedback = runtime_at_pose(tmp_path)
    runtime.step(10, lambda *_: None)
    runtime.startup_hold = False
    for i in range(300):
        runtime.update_feedback(feedback, 10 + (i + 1) * 0.02)
        runtime.step(10 + (i + 1) * 0.02, lambda *_: None)
        if not runtime.startup_limiter.active:
            break
    assert not runtime.startup_limiter.active


@pytest.mark.parametrize("old,new", [(-20, 30), (30, -20)])
def test_activation_limiter_bounds_joint_travel_in_degrees(old, new):
    limiter = ActivationLimiter(100.0)
    (angle,), clipped = limiter.limit([old], [new], 0.02)
    assert clipped
    assert abs(angle - old) == pytest.approx(2.0)
    assert min(old, new) < angle < max(old, new)
    assert limiter.limit([angle], [angle], 0.02) == ([angle], False)
    assert limiter.limit([old], [new], 0) == ([float(old)], True)


def test_activation_limiter_rejects_mismatched_axes():
    limiter = ActivationLimiter(100.0)
    with pytest.raises(ValueError):
        limiter.limit([0.0], [0.0, 1.0], 0.02)


@pytest.mark.parametrize("rate", [0, -1, float("nan"), float("inf"), True, None, "30"])
def test_invalid_activation_rate_rejected(rate):
    with pytest.raises(ValueError, match="activation rate"):
        ActivationLimiter(rate)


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


def test_fast_worker_steps_cannot_exceed_wall_clock_speed(tmp_path):
    runtime, _ = runtime_at_pose(tmp_path)
    runtime.step(10, lambda *_: None)
    initial = list(runtime.startup_targets)
    runtime.startup_hold = False
    for i in range(1, 21):
        runtime.step(10 + i * 0.001, lambda *_: None)
    assert (
        max(abs(a - b) for a, b in zip(initial, runtime.startup_targets)) <= 0.3 + 1e-5
    )
