"""Measured-pose startup with finite motor-travel limits; no hardware imports."""

import math


class StartupMotion:
    def __init__(self, description, names):
        joints = {j["actuator_name"]: j for j in description["joints"].values()}
        if set(joints) != set(names):
            raise ValueError("Startup robot actuator roster mismatch")
        self.axes = []
        for name in names:
            joint = joints[name]
            transmission = description["transmissions"][joint["transmission"]]
            speed = transmission["trajectory_velocity"]["value"]
            if (
                transmission["trajectory_velocity"]["unit"] != "motor_turns_per_second"
                or isinstance(speed, bool)
                or not math.isfinite(speed)
                or speed <= 0
            ):
                raise ValueError(f"Invalid startup speed for {name}")
            self.axes.append((joint, transmission, 0.5 * speed))
        self.active = True

    @staticmethod
    def motor_position(angle, joint, transmission):
        link = transmission.get("ballscrew_linkage")
        if link is None:
            return angle / 360 * transmission["motor_turns_per_actuator_turn"]
        radians = math.radians(angle)
        vertical = link["B"] - link["L1"] * math.cos(radians)
        x = (
            -link["A"]
            - link["L1"] * math.sin(radians)
            + math.sqrt(link["L2"] ** 2 - vertical**2)
        )
        offset = joint.get("screw_zero_offset_cm")
        if offset is None:
            offset = link["x_offset"]["value"]
        return (x - offset) / (link["ballscrew_travel_per_motor_turn"]["value"] / 10)

    def limit(self, previous, desired, dt):
        """Bound motor travel exactly, including the nonlinear knee assembly."""
        targets, clipped = [], False
        for old, new, (joint, transmission, speed) in zip(previous, desired, self.axes):
            origin = self.motor_position(old, joint, transmission)
            travel = abs(self.motor_position(new, joint, transmission) - origin)
            if travel <= speed * dt:
                targets.append(new)
                continue
            clipped = True
            # The validated profile selects a monotone, invertible assembly.
            lo, hi = 0.0, 1.0
            for _ in range(40):
                fraction = (lo + hi) / 2
                angle = old + fraction * (new - old)
                if (
                    abs(self.motor_position(angle, joint, transmission) - origin)
                    <= speed * dt
                ):
                    lo = fraction
                else:
                    hi = fraction
            targets.append(old + lo * (new - old))
        return targets, clipped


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
        model_angle = math.radians(
            (value - mapping["offsets_degrees"][i]) * mapping["signs"][i]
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
