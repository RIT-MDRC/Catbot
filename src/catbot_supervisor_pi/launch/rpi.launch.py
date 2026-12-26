"""Pi hosts Foundation and decisions; no inference or job worker starts here."""

import json
import os
from importlib.util import find_spec
from pathlib import Path

from catbot_description.validation import json_list, json_object, json_string
from catbot_supervisor_pi.rpi_configuration import RPI_DEFAULTS
from foundation.configuration import FOUNDATION_DEFAULTS, profile_hardware
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from catbot_description import default_mapping_path, resolve_mapping


def _axis_id(value: object, name: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise TypeError(f"{name} must be an integer")
    return value


def nodes(context: object) -> list[Node]:
    backend = LaunchConfiguration("supervisor_backend").perform(context)
    package, executable = {
        "python": ("catbot_supervisor_pi", "rpi"),
        "rust": ("catbot_supervisor_rs", "catbot_supervisor_rs"),
    }[backend]
    mapping_file = LaunchConfiguration("mapping_file").perform(context)
    description = LaunchConfiguration("robot_description").perform(context)
    mapping, profile = resolve_mapping(
        mapping_file="" if description else mapping_file, resolved=description
    )
    names = [
        json_string(name, "actuator_names")
        for name in json_list(mapping["actuator_names"], "actuator_names")
    ]
    spec = find_spec("foundation")
    if spec is None or spec.origin is None:
        raise RuntimeError("Build and source Foundation before launching")
    hardware_path = Path(
        LaunchConfiguration("hardware_config_file").perform(context)
        or Path(spec.origin).parent / "pinconfig.json"
    ).expanduser()
    custom_hardware = LaunchConfiguration("hardware_config_file").perform(context)
    hardware = (
        profile_hardware(
            json.loads(hardware_path.read_text()) if custom_hardware else {}, profile
        )
        if profile is not None
        else json.loads(hardware_path.read_text())
    )
    motors = json_object(hardware["odrive_motor"], "odrive_motor")
    motor_configs = [json_object(motors[name], "odrive_motor") for name in names]
    axis_ids = [_axis_id(motor["axis_id"], "axis_id") for motor in motor_configs]
    board_axes = [
        _axis_id(
            motor.get("controller_reboot_axis", axis & ~1), "controller_reboot_axis"
        )
        for motor, axis in zip(motor_configs, axis_ids, strict=True)
    ]
    protocol_config = LaunchConfiguration("protocol_config_file").perform(
        context
    ) or str(Path(spec.origin).parent / "hardware_protocol.json")
    python_path = os.pathsep.join(
        filter(None, [str(Path(spec.origin).parent), os.environ.get("PYTHONPATH", "")])
    )
    return [
        Node(
            package="foundation",
            executable="main",
            output="screen",
            additional_env={
                "PYTHONPATH": python_path,
                "CATBOT_PROTOCOL_CONFIG": protocol_config,
            },
            parameters=[
                {
                    **{
                        name: float(LaunchConfiguration(name).perform(context))
                        for name in FOUNDATION_DEFAULTS
                    },
                    "hardware_config_file": custom_hardware
                    if profile
                    else str(hardware_path),
                    "robot_description": ParameterValue(description, value_type=str),
                }
            ],
            on_exit=Shutdown(),
        ),
        Node(
            package=package,
            executable=executable,
            additional_env={"CATBOT_PROTOCOL_CONFIG": protocol_config},
            output="screen",
            parameters=[
                {
                    "actuator_names": names,
                    "actuator_axis_ids": axis_ids,
                    "controller_reboot_axes": board_axes,
                    **{
                        name: float(LaunchConfiguration(name).perform(context))
                        for name in RPI_DEFAULTS
                    },
                    "network_interface": LaunchConfiguration(
                        "network_interface"
                    ).perform(context),
                    "foundation_pid": int(
                        LaunchConfiguration("foundation_pid").perform(context)
                    ),
                }
            ],
            on_exit=Shutdown(),
        ),
    ]


def generate_launch_description() -> LaunchDescription:
    # The Pi workspace has no catbot_policy package (it lives in
    # catbot-orin); the shared legacy mapping is owned by catbot_description.
    default_mapping = str(default_mapping_path())
    return LaunchDescription([
        DeclareLaunchArgument(
            "supervisor_backend", default_value="python", choices=["python", "rust"]
        ),
        DeclareLaunchArgument("mapping_file", default_value=default_mapping),
        DeclareLaunchArgument("robot_description", default_value=""),
        DeclareLaunchArgument("network_interface", default_value="eth0"),
        DeclareLaunchArgument("foundation_pid", default_value="0"),
        *[
            DeclareLaunchArgument(name, default_value=str(value))
            for name, value in {**RPI_DEFAULTS, **FOUNDATION_DEFAULTS}.items()
        ],
        DeclareLaunchArgument("hardware_config_file", default_value=""),
        DeclareLaunchArgument("protocol_config_file", default_value=""),
        OpaqueFunction(function=nodes),
    ])
