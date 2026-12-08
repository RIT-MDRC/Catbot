"""Configuration-driven joint mapping shared by inference and ROS consumers."""

import math

import pytest
import torch
from catbot_policy.mapping import actuator_to_joint_radians, joint_to_actuator_degrees
from catbot_policy.runtime import ActuatorMapping
from mapping_fixture import mapping_values


@pytest.mark.parametrize("sign,offset,expected", [(1, 12, 42), (-1, 12, -18)])
def test_scalar_and_tensor_mapping_use_configured_sign_and_offset(
    sign, offset, expected
):
    assert joint_to_actuator_degrees(math.pi / 6, sign, offset) == pytest.approx(
        expected
    )
    assert actuator_to_joint_radians(expected, sign, offset) == pytest.approx(
        math.pi / 6
    )
    mapping = mapping_values()
    mapping["signs"] = [sign] * 12
    mapping["offsets_degrees"] = [offset] * 12
    mapping["minimum_degrees"] = [-100] * 12
    mapping["maximum_degrees"] = [100] * 12
    converter = ActuatorMapping(mapping)
    assert converter.convert(torch.full((12,), math.pi / 6)) == pytest.approx(
        [expected] * 12
    )
    actual = actuator_to_joint_radians(
        torch.full((12,), float(expected)), converter.signs, converter.offsets
    )
    torch.testing.assert_close(actual, torch.full((12,), math.pi / 6))


def test_velocity_conversion_omits_position_offset():
    assert joint_to_actuator_degrees(math.pi / 2, -1) == pytest.approx(-90)
    assert actuator_to_joint_radians(-90, -1) == pytest.approx(math.pi / 2)


def test_description_and_policy_action_order_agree():
    from catbot_description.profile import ACTION_NAMES as description_actions
    from catbot_policy.protocol import ACTION_NAMES as policy_actions

    assert tuple(policy_actions) == description_actions
