"""Startup begins at measured pose and obeys configured motor-space limits."""

import copy
import math

import pytest
import torch
from catbot_policy.runtime import PolicyRuntime
from catbot_policy.startup import StartupMotion, startup_pose_reason
from mapping_fixture import mapping_values
from test_runtime import feedback_values, make_bundle


def design(names, *, nonlinear=False):
    transmission = {
        "motor_turns_per_actuator_turn": 24,
        "trajectory_velocity": {"value": 2, "unit": "motor_turns_per_second"},
    }
    if nonlinear:
        transmission.pop("motor_turns_per_actuator_turn")
        transmission["ballscrew_linkage"] = {
            "L1": 2,
            "L2": 4,
            "A": 1,
            "B": 0.5,
            "ballscrew_travel_per_motor_turn": {"value": 4, "unit": "millimeters"},
            "x_offset": {"value": 0.7, "unit": "centimeters"},
        }
    return {
        "joints": {
            name: {"actuator_name": name, "transmission": "test"} for name in names
        },
        "transmissions": {"test": transmission},
    }


def runtime_at_pose(tmp_path):
    import json

    mapping = mapping_values()
    path = tmp_path / "mapping.json"
    path.write_text(json.dumps(mapping))
    runtime = PolicyRuntime(make_bundle(tmp_path), path)
    runtime.prepare_hardware_startup(design(mapping["actuator_names"]))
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
    assert runtime.hardware_startup.active
    previous = commands[-1]
    runtime.startup_hold = False
    runtime.step(10.02, lambda names, targets: commands.append(targets))
    # Half of 2 turns/s, with 24 motor turns per actuator turn, at 20 ms.
    assert max(abs(a - b) for a, b in zip(previous, commands[-1])) <= 0.3 + 1e-6
    assert runtime.gait_phase > 0
    assert runtime.hardware_startup.active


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
    assert runtime.hardware_startup.active


def test_startup_ends_when_it_catches_current_action(tmp_path):
    runtime, feedback = runtime_at_pose(tmp_path)
    runtime.step(10, lambda *_: None)
    runtime.startup_hold = False
    for i in range(300):
        runtime.update_feedback(feedback, 10 + (i + 1) * 0.02)
        runtime.step(10 + (i + 1) * 0.02, lambda *_: None)
        if not runtime.hardware_startup.active:
            break
    assert not runtime.hardware_startup.active


@pytest.mark.parametrize("old,new", [(-20, 30), (30, -20)])
def test_nonlinear_knee_limits_finite_motor_travel(old, new):
    description = design(["knee"], nonlinear=True)
    motion = StartupMotion(description, ["knee"])
    (angle,), clipped = motion.limit([old], [new], 0.02)

    def independently_measured_turns(degrees):
        a = math.radians(degrees)
        return (
            -2 * math.sin(a) - 1 + math.sqrt(16 - (0.5 - 2 * math.cos(a)) ** 2) - 0.7
        ) / 0.4

    assert clipped
    assert abs(
        independently_measured_turns(angle) - independently_measured_turns(old)
    ) == pytest.approx(0.02)
    assert min(old, new) < angle < max(old, new)
    assert motion.limit([angle], [angle], 0.02) == ([angle], False)


@pytest.mark.parametrize("speed", [0, -1, float("nan"), True])
def test_invalid_configured_speed_rejected(speed):
    description = design(["axis"])
    description["transmissions"]["test"]["trajectory_velocity"]["value"] = speed
    with pytest.raises(ValueError, match="startup speed"):
        StartupMotion(description, ["axis"])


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
    with pytest.raises(ValueError, match="roster"):
        StartupMotion(design(["axis"]), ["other"])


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
