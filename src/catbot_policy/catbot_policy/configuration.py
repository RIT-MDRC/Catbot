"""Shared policy parameters and mapping validation, without ROS or PyTorch."""

from pathlib import Path

from catbot_description import profile
from catbot_policy.artifacts import DEFAULT_ENTITY, DEFAULT_PROJECT, policy_directory

validate_mapping = profile.validate_mapping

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
    "robot_description": "",
    "robot_profile": "",
    "robot_calibration": "",
    "startup_activation_rate_degrees_per_second": 30.0,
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


def inference_python(device, requested="auto"):
    """Keep JetPack inference independent of the modern CPU/training interpreter."""
    if requested == "auto":
        return "3.10" if str(device).startswith("cuda") else "3.14"
    return requested


# Numeric settings required by every bundle; optional keys retain legacy defaults.
REQUIRED_SETTINGS = (
    "action_smoothing",
    "trot_speed",
    "bound_speed",
    "gait_transition_seconds",
    "air_time_limit",
)
OPTIONAL_SETTINGS = ("startup_blend_steps",)
SETTINGS = REQUIRED_SETTINGS + OPTIONAL_SETTINGS
