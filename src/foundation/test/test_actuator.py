"""Hardware-free tests for actuator profiles and motor-boundary behavior."""

import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import pytest

FOUNDATION_ROOT = Path(__file__).resolve().parents[1] / "foundation"
sys.path.insert(0, str(FOUNDATION_ROOT))

from component.actuator import actuator_actions, motion_profile_actions
from component.actuator.actuator import Actuator
from component.actuator.motion_profile import (
    ActuatorMotionProfile,
    BallscrewLinkage,
    MotionQuantity,
)
from component.motor import motor_actions
from component.motor.odrive_enums import ControlMode, InputMode


def quantity(value, unit):
    return MotionQuantity(value, unit)


@pytest.mark.parametrize("ratio,inverted", [(12, False), (37.5, True), (96, False)])
def test_shared_profile_changes_reach_command_and_measured_feedback(ratio, inverted):
    from mapping_fixture import profile_values

    from catbot_description import ACTION_NAMES, foundation_config, load_profile

    description = load_profile(profile_values())
    description["transmissions"]["test_rotary"] = {
        "motor_turns_per_actuator_turn": ratio,
        "inverted": inverted,
        "trajectory_velocity": {"value": 2, "unit": "motor_turns_per_second"},
        "trajectory_acceleration": {
            "value": 3,
            "unit": "motor_turns_per_second_squared",
        },
    }
    joint = description["joints"][ACTION_NAMES[0]]
    joint.update(transmission="test_rotary", limits_deg=[-30, 45])
    description = load_profile(description)
    buses = {j["mc"]["bus"]: {} for j in description["joints"].values()}
    hardware = foundation_config({"can_bus": buses}, description)
    parsed = motion_profile_actions.parse_motion_profile(
        hardware["actuator_motion_profile"][joint["actuator_name"]],
        _identifier="varied",
    )
    actuator, motor = make_actuator("varied")
    actuator.profile = parsed
    expected_turns = (-1 if inverted else 1) * ratio / 24
    assert actuator_actions.position_to_motor_turns(actuator, 15) == pytest.approx(
        expected_turns
    )
    motor.current_position = expected_turns
    assert actuator_actions.get_current_position(actuator) == pytest.approx(15)
    with pytest.raises(ValueError):
        actuator_actions.validate_target_position(actuator, 46)


@pytest.mark.parametrize("pitch_mm,zero_cm", [(4, 0.5), (8, -0.2)])
def test_calibrated_linkage_reaches_both_conversion_paths(pitch_mm, zero_cm):
    import math

    from mapping_fixture import profile_values

    from catbot_description import ACTION_NAMES, foundation_config, load_profile

    description = load_profile(profile_values())
    description["transmissions"]["test_screw"] = {
        "inverted": False,
        "trajectory_velocity": {"value": 2, "unit": "motor_turns_per_second"},
        "trajectory_acceleration": {
            "value": 3,
            "unit": "motor_turns_per_second_squared",
        },
        "ballscrew_linkage": {
            "L1": 2,
            "L2": 4,
            "A": 1,
            "B": 0.5,
            "ballscrew_travel_per_motor_turn": {
                "value": pitch_mm,
                "unit": "millimeters",
            },
            "x_offset": {"value": 0, "unit": "centimeters"},
        },
    }
    joint = description["joints"][ACTION_NAMES[0]]
    joint.update(transmission="test_screw", limits_deg=[-30, 45])
    description = load_profile(
        description, {"joints": {ACTION_NAMES[0]: {"screw_zero_offset_cm": zero_cm}}}
    )
    buses = {j["mc"]["bus"]: {} for j in description["joints"].values()}
    hardware = foundation_config({"can_bus": buses}, description)
    parsed = motion_profile_actions.parse_motion_profile(
        hardware["actuator_motion_profile"][joint["actuator_name"]],
        _identifier="calibrated",
    )
    actuator, motor = make_actuator("calibrated")
    actuator.profile = parsed
    expected_turns = (math.sqrt(13.75) - 1 - zero_cm) / (pitch_mm / 10)
    assert actuator_actions.position_to_motor_turns(actuator, 0) == pytest.approx(
        expected_turns
    )
    motor.current_position = expected_turns
    assert actuator_actions.get_current_position(actuator) == pytest.approx(0, abs=1e-8)


def profile(*, inverted=False, minimum=-40, maximum=40, velocity=1, acceleration=1):
    return ActuatorMotionProfile(
        motor_turns_per_actuator_turn=64,
        inverted=inverted,
        position_min=quantity(minimum, "degrees"),
        position_max=quantity(maximum, "degrees"),
        trajectory_velocity=quantity(velocity, "motor_turns_per_second"),
        trajectory_acceleration=quantity(
            acceleration, "motor_turns_per_second_squared"
        ),
    )


def make_actuator(
    name, *, inverted=False, minimum=-40, maximum=40, velocity=1, acceleration=1
):
    motor = SimpleNamespace(
        axisID=0,
        control_mode=ControlMode.POSITION_CONTROL,
        input_mode=InputMode.TRAP_TRAJ,
        position_min=None,
        position_max=None,
        current_position=None,
        current_velocity=None,
    )
    profile_name = f"{name}_profile"
    motor_actions.ctx.store[name] = motor
    motor_actions.ctx.stored_keys.add(name)
    motion_profile_actions.ctx.store[profile_name] = profile(
        inverted=inverted,
        minimum=minimum,
        maximum=maximum,
        velocity=velocity,
        acceleration=acceleration,
    )
    motion_profile_actions.ctx.stored_keys.add(profile_name)
    actuator = Actuator(motor=name, profile=profile_name)
    actuator_actions.ctx.store[name] = actuator
    actuator_actions.ctx.stored_keys.add(name)
    return actuator, motor


def make_knee_actuator(name="knee", *, x_offset=0.0):
    motor = SimpleNamespace(
        axisID=4,
        control_mode=ControlMode.POSITION_CONTROL,
        input_mode=InputMode.TRAP_TRAJ,
        position_min=None,
        position_max=None,
        current_position=None,
        current_velocity=None,
    )
    linkage = BallscrewLinkage(
        L1=7.235,
        L2=18.6452,
        A=11.869,
        B=7.95,
        ballscrew_travel_per_motor_turn=quantity(10, "millimeters"),
        x_offset=quantity(x_offset, "centimeters"),
    )
    knee_profile = ActuatorMotionProfile(
        motor_turns_per_actuator_turn=None,
        position_min=quantity(-55, "degrees"),
        position_max=quantity(55, "degrees"),
        trajectory_velocity=quantity(1, "motor_turns_per_second"),
        trajectory_acceleration=quantity(1, "motor_turns_per_second_squared"),
        ballscrew_linkage=linkage,
    )
    motor_actions.ctx.store[name] = motor
    motor_actions.ctx.stored_keys.add(name)
    motion_profile_actions.ctx.store["knee_profile"] = knee_profile
    motion_profile_actions.ctx.stored_keys.add("knee_profile")
    actuator = Actuator(motor=name, profile="knee_profile")
    return actuator, motor


def test_logical_position_limits_follow_profile_not_motor_direction():
    actuator, _ = make_actuator("axis", inverted=True, minimum=-27, maximum=41)
    assert actuator_actions.get_logical_position_limits(actuator) == (-27, 41)


@pytest.fixture(autouse=True)
def clear_component_stores():
    contexts = (
        actuator_actions.ctx,
        motion_profile_actions.ctx,
        motor_actions.ctx,
    )
    snapshots = [(dict(ctx.store), set(ctx.stored_keys)) for ctx in contexts]
    for ctx in contexts:
        ctx.store.clear()
        ctx.stored_keys.clear()
    yield
    for ctx, (store, keys) in zip(contexts, snapshots):
        ctx.store.clear()
        ctx.store.update(store)
        ctx.stored_keys.clear()
        ctx.stored_keys.update(keys)


@pytest.mark.parametrize("inverted,direction", [(False, 1), (True, -1)])
def test_bidirectional_position_and_velocity_conversion(inverted, direction):
    actuator, _ = make_actuator("joint", inverted=inverted)

    assert actuator_actions.position_to_motor_turns(actuator, 30) == pytest.approx(
        direction * 64 / 12
    )
    assert actuator_actions.position_to_motor_turns(actuator, -15) == pytest.approx(
        -direction * 64 / 24
    )
    assert actuator_actions.motor_turns_to_position(
        actuator, direction * 64 / 12
    ) == pytest.approx(30)
    assert actuator_actions.velocity_to_motor_turns(actuator, 15) == pytest.approx(
        direction * 64 / 24
    )
    assert actuator_actions.motor_turns_to_velocity(
        actuator, direction * 64 / 24
    ) == pytest.approx(15)


def test_inverted_asymmetric_bounds_are_sorted_on_raw_motor():
    _, motor = make_actuator("joint", inverted=True, minimum=-10, maximum=30)
    assert motor.position_min == pytest.approx(-64 / 12)
    assert motor.position_max == pytest.approx(64 / 36)


def test_knee_ballscrew_profile_maps_angles_and_caps_at_55_degrees():
    actuator, motor = make_knee_actuator()

    expected_turns = {
        -55: 12.3113908569,
        0: 6.7624856638,
        55: 0.4582607761,
    }
    for angle, turns in expected_turns.items():
        assert actuator_actions.position_to_motor_turns(
            actuator, angle
        ) == pytest.approx(turns)
        assert actuator_actions.motor_turns_to_position(
            actuator, turns
        ) == pytest.approx(angle, abs=1e-8)

    assert motor.position_min == pytest.approx(expected_turns[55])
    assert motor.position_max == pytest.approx(expected_turns[-55])
    with pytest.raises(ValueError):
        actuator_actions.validate_target_position(actuator, -55.001)
    with pytest.raises(ValueError):
        actuator_actions.validate_target_position(actuator, 55.001)


def test_knee_velocity_round_trip_uses_local_linkage_slope():
    actuator, _ = make_knee_actuator()
    position = actuator_actions.position_to_motor_turns(actuator, 20)
    raw_velocity = actuator_actions.velocity_to_motor_turns(
        actuator, 12.5, position_motor_turns=position
    )
    assert raw_velocity < 0
    assert actuator_actions.motor_turns_to_velocity(
        actuator, raw_velocity, position_motor_turns=position
    ) == pytest.approx(12.5)


def test_knee_x_offset_redefines_the_motor_zero_location():
    baseline, _ = make_knee_actuator("baseline", x_offset=0)
    baseline_turns = actuator_actions.position_to_motor_turns(baseline, 0)

    actuator_actions.ctx.store.clear()
    actuator_actions.ctx.stored_keys.clear()
    motion_profile_actions.ctx.store.clear()
    motion_profile_actions.ctx.stored_keys.clear()
    motor_actions.ctx.store.clear()
    motor_actions.ctx.stored_keys.clear()

    offset_actuator, offset_motor = make_knee_actuator("offset", x_offset=2.5)
    offset_turns = actuator_actions.position_to_motor_turns(offset_actuator, 0)

    assert offset_turns == pytest.approx(baseline_turns - 2.5)
    assert actuator_actions.motor_turns_to_position(
        offset_actuator, offset_turns
    ) == pytest.approx(0)
    assert offset_motor.position_min == pytest.approx(0.4582607761 - 2.5)
    assert offset_motor.position_max == pytest.approx(12.3113908569 - 2.5)


def test_boundaries_are_accepted_and_outside_targets_rejected():
    actuator, _ = make_actuator("joint")
    assert actuator_actions.validate_target_position(actuator, -40) == pytest.approx(
        -64 / 9
    )
    assert actuator_actions.validate_target_position(actuator, 40) == pytest.approx(
        64 / 9
    )
    with pytest.raises(ValueError):
        actuator_actions.validate_target_position(actuator, -40.001)
    with pytest.raises(ValueError):
        actuator_actions.validate_target_position(actuator, 40.001)


def test_trajectory_magnitudes_stay_positive_and_runtime_speeds_are_isolated():
    first, _ = make_actuator("first", inverted=True)
    second, _ = make_actuator("second", inverted=True)
    with patch.object(
        motor_actions, "set_trajectory_velocity", return_value=True
    ) as send:
        assert actuator_actions.set_trajectory_speed(first, 11.25) is True
    assert actuator_actions.get_trajectory_velocity_motor_turns(first) == pytest.approx(
        2
    )
    assert first.trajectory_velocity_motor_turns == pytest.approx(2)
    assert second.trajectory_velocity_motor_turns == 1
    assert send.call_args.args[1] == pytest.approx(2)

    with (
        patch.object(motor_actions, "set_controller_mode", return_value=True),
        patch.object(
            motor_actions, "set_trajectory_velocity", return_value=True
        ) as velocity,
        patch.object(motor_actions, "set_trajectory_accel", return_value=True) as accel,
    ):
        assert actuator_actions.configure_trajectory(second) is True
    assert velocity.call_args.args[1] == 1
    assert accel.call_args.args[1] == 1


def test_trajectory_cap_limits_speed_without_changing_retained_runtime():
    actuator, _ = make_actuator("capped", velocity=15, acceleration=30)
    with (
        patch.object(motor_actions, "set_controller_mode", return_value=True),
        patch.object(
            motor_actions, "set_trajectory_velocity", return_value=True
        ) as velocity,
        patch.object(motor_actions, "set_trajectory_accel", return_value=True) as accel,
    ):
        assert actuator_actions.configure_trajectory_capped(actuator, 10.0)
    assert velocity.call_args.args[1] == pytest.approx(10.0)
    assert accel.call_args.args[1] == pytest.approx(30)
    # The retained runtime values still hold the profile defaults, so the
    # cap is only what was sent to the drive for this calibration.
    assert actuator.trajectory_velocity_motor_turns == pytest.approx(15)
    assert actuator.trajectory_acceleration_motor_turns == pytest.approx(30)
    for value in (0, -1, float("nan"), float("inf")):
        with pytest.raises(ValueError):
            actuator_actions.configure_trajectory_capped(actuator, value)


def test_trajectory_cap_limits_acceleration_without_changing_retained_runtime():
    actuator, _ = make_actuator("accel_capped", velocity=15, acceleration=60)
    with (
        patch.object(motor_actions, "set_controller_mode", return_value=True),
        patch.object(
            motor_actions, "set_trajectory_velocity", return_value=True
        ) as velocity,
        patch.object(motor_actions, "set_trajectory_accel", return_value=True) as accel,
    ):
        assert actuator_actions.configure_trajectory_capped(actuator, 10.0, 20.0)
    assert velocity.call_args.args[1] == pytest.approx(10.0)
    # min(20 cap, 60 profile) is what reaches the drive.
    assert accel.call_args.args[1] == pytest.approx(20.0)
    # Retained runtime values are untouched, so trajectory_default restores
    # the profile defaults afterwards.
    assert actuator.trajectory_velocity_motor_turns == pytest.approx(15)
    assert actuator.trajectory_acceleration_motor_turns == pytest.approx(60)
    for value in (-1, float("nan"), float("inf")):
        with pytest.raises(ValueError):
            actuator_actions.configure_trajectory_capped(actuator, 10.0, value)


def test_trajectory_cap_never_raises_speed_above_profile_default():
    actuator, _ = make_actuator("low", velocity=5, acceleration=9)
    with (
        patch.object(motor_actions, "set_controller_mode", return_value=True),
        patch.object(
            motor_actions, "set_trajectory_velocity", return_value=True
        ) as velocity,
        patch.object(motor_actions, "set_trajectory_accel", return_value=True) as accel,
    ):
        assert actuator_actions.configure_trajectory_capped(actuator, 10.0, 20.0)
    assert velocity.call_args.args[1] == pytest.approx(5)
    # The accel cap likewise never raises an axis above its profile default.
    assert accel.call_args.args[1] == pytest.approx(9)


def test_trajectory_default_restores_profile_limits_and_retains_them():
    actuator, _ = make_actuator("restore", velocity=15, acceleration=30)
    actuator.trajectory_velocity_motor_turns = 10.0
    actuator.trajectory_acceleration_motor_turns = 12.0
    with (
        patch.object(motor_actions, "set_controller_mode", return_value=True),
        patch.object(
            motor_actions, "set_trajectory_velocity", return_value=True
        ) as velocity,
        patch.object(motor_actions, "set_trajectory_accel", return_value=True) as accel,
    ):
        assert actuator_actions.configure_trajectory_default(actuator)
    assert velocity.call_args.args[1] == pytest.approx(15)
    assert accel.call_args.args[1] == pytest.approx(30)
    assert actuator.trajectory_velocity_motor_turns == pytest.approx(15)
    assert actuator.trajectory_acceleration_motor_turns == pytest.approx(30)


def test_trajectory_default_restores_profile_60_acceleration_and_retains_it():
    actuator, _ = make_actuator("restore60", velocity=20, acceleration=60)
    actuator.trajectory_velocity_motor_turns = 10.0
    actuator.trajectory_acceleration_motor_turns = 20.0
    with (
        patch.object(motor_actions, "set_controller_mode", return_value=True),
        patch.object(
            motor_actions, "set_trajectory_velocity", return_value=True
        ) as velocity,
        patch.object(motor_actions, "set_trajectory_accel", return_value=True) as accel,
    ):
        assert actuator_actions.configure_trajectory_default(actuator)
    assert velocity.call_args.args[1] == pytest.approx(20)
    assert accel.call_args.args[1] == pytest.approx(60)
    assert actuator.trajectory_velocity_motor_turns == pytest.approx(20)
    assert actuator.trajectory_acceleration_motor_turns == pytest.approx(60)


def test_runtime_motor_acceleration_is_isolated_and_retained_when_rearming():
    first, _ = make_actuator("first", inverted=True)
    second, _ = make_actuator("second")
    knee, _ = make_knee_actuator()
    with patch.object(motor_actions, "send_message", return_value=True) as send:
        for actuator in (first, knee):
            assert actuator_actions.set_trajectory_acceleration(actuator, 0.5)
            assert send.call_args.args[1:] == (
                "Set_Traj_Accel_Limits",
                {"Traj_Accel_Limit": 0.5, "Traj_Decel_Limit": 0.5},
            )
            assert actuator.trajectory_acceleration_motor_turns == 0.5
            assert actuator_actions.configure_trajectory(actuator)
            assert send.call_args.args[1:] == (
                "Set_Traj_Accel_Limits",
                {"Traj_Accel_Limit": 0.5, "Traj_Decel_Limit": 0.5},
            )
        assert second.trajectory_acceleration_motor_turns == 1
        assert actuator_actions.configure_trajectory(second)
        assert send.call_args.args[2] == {
            "Traj_Accel_Limit": 1,
            "Traj_Decel_Limit": 1,
        }
    assert motion_profile_actions.get_profile(
        first.profile
    ).trajectory_acceleration == (quantity(1, "motor_turns_per_second_squared"))


def test_failed_or_invalid_acceleration_does_not_replace_retained_setting():
    actuator, _ = make_actuator("joint")
    with patch.object(motor_actions, "send_message", return_value=False) as send:
        assert not actuator_actions.set_trajectory_acceleration(actuator, 2)
        assert actuator.trajectory_acceleration_motor_turns == 1
        send.reset_mock()
        for value in (0, -1, float("nan"), float("inf"), -float("inf")):
            with pytest.raises(ValueError):
                actuator_actions.set_trajectory_acceleration(actuator, value)
        send.assert_not_called()
        assert actuator.trajectory_acceleration_motor_turns == 1


def test_profile_and_competing_raw_bounds_are_rejected():
    with pytest.raises(ValueError):
        ActuatorMotionProfile(
            motor_turns_per_actuator_turn=0,
            position_min=quantity(-1, "degrees"),
            position_max=quantity(1, "degrees"),
            trajectory_velocity=quantity(1, "motor_turns_per_second"),
            trajectory_acceleration=quantity(1, "motor_turns_per_second_squared"),
        )
    _, motor = make_actuator("valid")
    motor.position_min = -1
    motor.position_max = 1
    with pytest.raises(ValueError, match="raw position bounds"):
        Actuator(motor="valid", profile="valid_profile")


def test_configuration_parser_accepts_explicit_quantities():
    parsed = motion_profile_actions.parse_motion_profile(
        {
            "motor_turns_per_actuator_turn": 36,
            "position_min": {"value": -25, "unit": "degrees"},
            "position_max": {"value": 35, "unit": "degrees"},
            "trajectory_velocity": {
                "value": 1,
                "unit": "motor_turns_per_second",
            },
            "trajectory_acceleration": {
                "value": 1,
                "unit": "motor_turns_per_second_squared",
            },
        },
        _identifier="profile",
    )
    actuator, motor = make_actuator("parsed")
    actuator.profile = parsed
    assert actuator_actions.position_to_motor_turns(actuator, 30) == pytest.approx(3)
    motor.current_position = 3
    assert actuator_actions.get_current_position(actuator) == pytest.approx(30)
    with pytest.raises(ValueError):
        actuator_actions.validate_target_position(actuator, 36)


def test_configuration_parser_accepts_knee_ballscrew_profile():
    parsed = motion_profile_actions.parse_motion_profile(
        {
            "position_min": {"value": -55, "unit": "degrees"},
            "position_max": {"value": 55, "unit": "degrees"},
            "trajectory_velocity": {
                "value": 1,
                "unit": "motor_turns_per_second",
            },
            "trajectory_acceleration": {
                "value": 1,
                "unit": "motor_turns_per_second_squared",
            },
            "ballscrew_linkage": {
                "L1": 7.235,
                "L2": 18.6452,
                "A": 11.869,
                "B": 7.95,
                "ballscrew_travel_per_motor_turn": {
                    "value": 10,
                    "unit": "millimeters",
                },
                "x_offset": {"value": 2.5, "unit": "centimeters"},
            },
        },
        _identifier="knee",
    )
    assert parsed.motor_turns_per_actuator_turn is None
    actuator, _ = make_knee_actuator()
    actuator.profile = parsed
    # Independent linkage reference: at zero degrees the screw is 6.7625 cm out,
    # with one centimeter per motor turn and a 2.5 cm zero offset.
    assert actuator_actions.position_to_motor_turns(actuator, 0) == pytest.approx(
        4.2624856638
    )
    assert actuator_actions.motor_turns_to_position(
        actuator, 4.2624856638
    ) == pytest.approx(0, abs=1e-8)
