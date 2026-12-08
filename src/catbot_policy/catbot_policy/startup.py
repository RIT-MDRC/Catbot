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


def startup_pose_reason(contract, mapping, positions):
    """Require a measured pose reproducible by both policy and hardware ranges."""
    names = mapping["actuator_names"]
    if set(positions) != set(names):
        return "Startup measured actuator roster mismatch"
    for i, name in enumerate(names):
        value = positions[name]
        if not math.isfinite(value):
            return f"Invalid measured actuator angle: {name}"
        low, high = contract["control_ranges"][i]
        model_angle = math.radians(
            (value - mapping["offsets_degrees"][i]) * mapping["signs"][i]
        )
        if not low - 1e-6 <= model_angle <= high + 1e-6:
            return f"Startup angle outside policy range: {name} ({value:.3f} degrees)"
        if (
            not mapping["minimum_degrees"][i] - 1e-5
            <= value
            <= mapping["maximum_degrees"][i] + 1e-5
        ):
            return f"Startup angle outside actuator range: {name} ({value:.3f} degrees)"
    return ""
