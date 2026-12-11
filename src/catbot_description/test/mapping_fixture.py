"""Controlled mapping inputs, independent of the robot's calibration."""

import json


def mapping_values():
    return {
        "actuator_names": [f"joint_{i}" for i in range(12)],
        "signs": [1] * 12,
        "offsets_degrees": [0, 0, 90] * 4,
        "minimum_degrees": [-40, -40, -55] * 4,
        "maximum_degrees": [40, 40, 55] * 4,
    }


def write_mapping(root):
    path = root / "mapping.json"
    path.write_text(json.dumps(mapping_values()))
    return path


def profile_values(mapping=None):
    """Explicit robot design for integration tests, independent of packaged data."""
    from catbot_description import ACTION_NAMES

    mapping = mapping or mapping_values()
    return {
        "schema_version": 1,
        "name": "integration fixture",
        "transmissions": {
            "fixture": {
                "inverted": False,
                "motor_turns_per_actuator_turn": 24,
                "trajectory_velocity": {"value": 2, "unit": "motor_turns_per_second"},
                "trajectory_acceleration": {
                    "value": 3,
                    "unit": "motor_turns_per_second_squared",
                },
            }
        },
        "joints": {
            action: {
                "actuator_name": mapping["actuator_names"][i],
                "model_sign": mapping["signs"][i],
                "model_offset_deg": mapping["offsets_degrees"][i],
                "limits_deg": [
                    mapping["minimum_degrees"][i],
                    mapping["maximum_degrees"][i],
                ],
                "transmission": "fixture",
                "mc": {
                    "bus": "fixture_bus",
                    "axisID": i,
                    "controller_reboot_axis": i // 2 * 2,
                    "control_mode": 2,
                    "input_mode": 1,
                },
            }
            for i, action in enumerate(ACTION_NAMES)
        },
        "sensors": {
            "body_to_camera_xyz": [0.0, 0.0, 0.0],
            "body_from_camera_wxyz": [1.0, 0.0, 0.0, 0.0],
            "body_from_imu_wxyz": [1.0, 0.0, 0.0, 0.0],
            "imu_includes_gravity": True,
        },
    }
