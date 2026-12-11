"""Measured-pose startup validation; no hardware imports.

The policy commands joint angles only. Motor-space conversion lives at
the drive side (see AGENTS.md, "Angle and actuation boundary"). Startup
validation checks that the measured pose is representable; it does not
rate-limit policy targets.
"""

import math

from catbot_policy.mapping import actuator_to_joint_radians

POLICY_RANGE_TOLERANCE_RAD = 1e-6
ACTUATOR_RANGE_TOLERANCE_DEG = 1e-5


def joint_pose_reason(name, model_angle, degrees, control_range, actuator_range):
    """Reason one measured joint pose is unusable at startup, or "" if fine.

    The single implementation of the startup range checks: the policy
    runtime raises the reason as an error, and the supervisor reports
    the same reason to the operator through its status.
    """
    if not math.isfinite(model_angle) or not math.isfinite(degrees):
        return f"Invalid measured actuator angle: {name}"
    low, high = control_range
    if (
        model_angle < low - POLICY_RANGE_TOLERANCE_RAD
        or model_angle > high + POLICY_RANGE_TOLERANCE_RAD
    ):
        return f"Startup angle outside policy range: {name} ({degrees:.3f} degrees)"
    low, high = actuator_range
    if (
        degrees < low - ACTUATOR_RANGE_TOLERANCE_DEG
        or degrees > high + ACTUATOR_RANGE_TOLERANCE_DEG
    ):
        return f"Startup angle outside actuator range: {name} ({degrees:.3f} degrees)"
    return ""


def startup_pose_reason(contract, mapping, positions):
    """Require a measured pose reproducible by both policy and hardware ranges."""
    names = mapping["actuator_names"]
    if set(positions) != set(names):
        return "Startup measured actuator roster mismatch"
    for i, name in enumerate(names):
        value = positions[name]
        model_angle = actuator_to_joint_radians(
            value, mapping["signs"][i], mapping["offsets_degrees"][i]
        )
        reason = joint_pose_reason(
            name,
            model_angle,
            value,
            contract["control_ranges"][i],
            (mapping["minimum_degrees"][i], mapping["maximum_degrees"][i]),
        )
        if reason:
            return reason
    return ""
