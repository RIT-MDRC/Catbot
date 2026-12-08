"""Joint radians and actuator logical degrees; no transmission or motor math.

These operations accept scalars or tensors. Callers own validation and bounds:
measured feedback must not be clamped, while commanded targets may be bounded.
Use a zero offset for angular velocities.
"""

import math


def joint_to_actuator_degrees(radians, sign, offset=0.0):
    return radians * (180.0 / math.pi) * sign + offset


def actuator_to_joint_radians(degrees, sign, offset=0.0):
    return ((degrees - offset) / sign) * (math.pi / 180.0)
