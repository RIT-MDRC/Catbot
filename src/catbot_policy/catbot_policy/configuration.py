"""Shared policy parameters and mapping validation, without ROS or PyTorch."""

import math
from pathlib import Path

from catbot_policy.artifacts import DEFAULT_ENTITY, DEFAULT_PROJECT, policy_directory
from catbot_policy.protocol import finite_values

POLICY_DEFAULTS = {
    "run_id": "",
    "checkpoint": "",
    "policy_entity": DEFAULT_ENTITY,
    "policy_project": DEFAULT_PROJECT,
    "policy_artifacts_directory": str(policy_directory()),
    "policy_bundle": "",
    "policy_device": "cpu",
    "policy_worker_environment": "auto",
    "policy_worker_sync": "auto",
    "policy_torch_compatibility": "auto",
    "mapping_file": "",
    "robot_profile": "",
    "robot_calibration": "",
    "robot_description": "",
    "simulation_mode": False,
    "feedback_timeout": 0.25,
    "command_timeout": 0.5,
    "policy_python": "auto",
    "policy_worker_project": str(Path(__file__).with_name("inference")),
    "policy_uv_executable": "uv",
    "policy_worker_timeout": 2.0,
    "policy_startup_timeout": 120.0,
}
POLICY_PARAMETERS = tuple(POLICY_DEFAULTS)


def model_mapping(contract):
    """Model-space projection for export verification, independent of any robot."""
    lower = [math.degrees(pair[0]) for pair in contract["control_ranges"]]
    upper = [math.degrees(pair[1]) for pair in contract["control_ranges"]]
    return {
        "actuator_names": list(contract["actions"]),
        "signs": [1] * len(lower),
        "offsets_degrees": [0] * len(lower),
        "minimum_degrees": [
            math.nextafter(lo, -math.inf) if lo == hi else lo
            for lo, hi in zip(lower, upper)
        ],
        "maximum_degrees": [
            math.nextafter(hi, math.inf) if lo == hi else hi
            for lo, hi in zip(lower, upper)
        ],
    }


def provider_model_matches(value, source_hash, geometry=None, model=None, world=None):
    """A configured model must retain its checkpoint lineage and policy interface."""
    if type(value.get("version")) is not int:
        return False
    if geometry is None and model is None:
        return (
            value.get("version") == 1
            and value.get("model_sha256") == source_hash
            and "geometry" not in value
            and "model" not in value
            and "world" not in value
        )
    effective_hash = value.get("model_sha256")
    return (
        value.get("version") == 2
        and value.get("source_model_sha256") == source_hash
        and value.get("geometry") == geometry
        and value.get("model") == model
        and value.get("world") == world
        and isinstance(effective_hash, str)
        and len(effective_hash) == 64
        and all(c in "0123456789abcdef" for c in effective_hash)
    )


def inference_python(device, requested="auto"):
    """Keep JetPack inference independent of the modern CPU/training interpreter."""
    if requested == "auto":
        return "3.10" if str(device).startswith("cuda") else "3.14"
    return requested


def validate_mapping(data):
    """Validate the common logical-degree mapping contract before use."""
    names = data["actuator_names"]
    if (
        not isinstance(names, list)
        or len(names) != 12
        or any(not isinstance(name, str) or not name.strip() for name in names)
        or len(set(names)) != 12
    ):
        raise ValueError("Mapping must contain 12 unique actuator names")
    for key in ("signs", "offsets_degrees", "minimum_degrees", "maximum_degrees"):
        finite_values(data[key], 12, key)
    if any(value not in (-1, 1) for value in data["signs"]):
        raise ValueError("Mapping signs must be +1 or -1")
    if any(
        lo >= hi for lo, hi in zip(data["minimum_degrees"], data["maximum_degrees"])
    ):
        raise ValueError("Mapping minimum must be below maximum")
