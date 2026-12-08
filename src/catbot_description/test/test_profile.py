"""Profiles vary freely; expectations describe behavior, not deployment numbers."""

import copy
import json

import pytest

from catbot_description import (
    ACTION_NAMES,
    foundation_config,
    load_profile,
    profile_hash,
    resolve_mapping,
    resolve_profile,
    to_mapping,
)


@pytest.fixture
def design():
    return {
        "schema_version": 1,
        "name": "test robot",
        "transmissions": {
            "rotary": {
                "inverted": False,
                "motor_turns_per_actuator_turn": 24,
                "trajectory_velocity": {"value": 3, "unit": "motor_turns_per_second"},
                "trajectory_acceleration": {
                    "value": 5,
                    "unit": "motor_turns_per_second_squared",
                },
            },
        },
        "joints": {
            action: {
                "actuator_name": f"axis_{i}",
                "model_sign": 1 if i % 2 else -1,
                "model_offset_deg": 7,
                "limits_deg": [-30, 45],
                "transmission": "rotary",
                "mc": {
                    "bus": "test_can",
                    "axisID": i,
                    "controller_reboot_axis": i // 2 * 2,
                    "control_mode": 2,
                    "input_mode": 1,
                },
            }
            for i, action in enumerate(ACTION_NAMES)
        },
        "sensors": {
            "body_to_camera_xyz": [0.2, -0.1, 0.3],
            "body_from_camera_wxyz": [2, 0, 0, 0],
            "body_from_imu_wxyz": [1, 0, 0, 0],
            "imu_includes_gravity": False,
        },
    }


@pytest.mark.parametrize(
    "ratio,low,high,offset", [(12, -20, 55, -6), (90, -70, 35, 19), (36.5, -5, 80, 0)]
)
def test_configuration_projects_to_mapping_and_foundation(
    design, ratio, low, high, offset
):
    design["transmissions"]["rotary"]["motor_turns_per_actuator_turn"] = ratio
    for joint in design["joints"].values():
        joint.update(limits_deg=[low, high], model_offset_deg=offset)
    # JSON object order must never change policy action order.
    design["joints"] = dict(reversed(list(design["joints"].items())))
    profile = load_profile(design)
    mapping = to_mapping(profile)
    assert mapping["actuator_names"] == [f"axis_{i}" for i in range(12)]
    assert mapping["minimum_degrees"] == [low] * 12
    assert mapping["maximum_degrees"] == [high] * 12
    assert mapping["offsets_degrees"] == [offset] * 12
    hardware = foundation_config({"can_bus": {"test_can": {}}}, profile)
    motion = hardware["actuator_motion_profile"]["axis_0"]
    assert motion["motor_turns_per_actuator_turn"] == ratio
    assert motion["position_min"] == {"value": low, "unit": "degrees"}
    assert motion["position_max"] == {"value": high, "unit": "degrees"}
    assert hardware["actuator"]["axis_0"] == {"motor": "axis_0", "profile": "axis_0"}
    assert hardware["odrive_motor"]["axis_7"]["axisID"] == 7
    assert "position_min" not in design["transmissions"]["rotary"]


def test_calibration_resolves_once_and_survives_transport(design, tmp_path):
    path = tmp_path / "robot.json"
    path.write_text(json.dumps(design))
    calibration = {
        "joints": {ACTION_NAMES[0]: {"model_offset_deg": 13}},
        "sensors": {"body_to_camera_xyz": [0.7, 0.4, -0.2]},
    }
    profile = load_profile(path, calibration)
    transported = resolve_profile(resolved=json.dumps(profile))
    assert to_mapping(transported)["offsets_degrees"][0] == 13
    assert transported["sensors"]["body_to_camera_xyz"] == [0.7, 0.4, -0.2]
    assert transported["sensors"]["body_from_camera_wxyz"] == [1, 0, 0, 0]
    assert profile_hash(profile) == profile_hash(transported)
    assert design["joints"][ACTION_NAMES[0]]["model_offset_deg"] == 7
    changed = copy.deepcopy(profile)
    changed["joints"][ACTION_NAMES[0]]["model_offset_deg"] += 1
    assert profile_hash(changed) != profile_hash(profile)


@pytest.mark.parametrize(
    "change",
    [
        {"schema_version": 2},
        {"unexpected": 1},
        {"name": ""},
        {"joints": {}},
        {"transmissions": {}},
    ],
)
def test_invalid_structure_rejected(design, change):
    design.update(change)
    with pytest.raises(ValueError):
        load_profile(design)


@pytest.mark.parametrize(
    "field,value",
    [
        ("model_sign", 0),
        ("model_sign", True),
        ("model_offset_deg", float("nan")),
        ("limits_deg", [10, -10]),
        ("limits_deg", [1]),
        ("transmission", "missing"),
    ],
)
def test_invalid_joint_rejected(design, field, value):
    design["joints"][ACTION_NAMES[0]][field] = value
    with pytest.raises(ValueError):
        load_profile(design)


def test_duplicate_names_axes_and_unknown_calibration_rejected(design):
    duplicate = copy.deepcopy(design)
    duplicate["joints"][ACTION_NAMES[1]]["actuator_name"] = "axis_0"
    with pytest.raises(ValueError, match="unique"):
        load_profile(duplicate)
    duplicate = copy.deepcopy(design)
    duplicate["joints"][ACTION_NAMES[1]]["mc"]["axisID"] = 0
    with pytest.raises(ValueError, match="Duplicate"):
        load_profile(duplicate)
    for overlay in (
        {"joints": {ACTION_NAMES[0]: {"limits_deg": [-1, 1]}}},
        {"sensors": {"typo": [0, 0, 0]}},
        {"transmissions": {}},
    ):
        with pytest.raises(ValueError):
            load_profile(design, overlay)


def test_linkage_validation_checks_interior_of_range(design):
    rotary = design["transmissions"]["rotary"]
    rotary.pop("motor_turns_per_actuator_turn")
    rotary["ballscrew_linkage"] = {
        "L1": 2,
        "L2": 3,
        "A": 1,
        "B": 2,
        "ballscrew_travel_per_motor_turn": {"value": 4, "unit": "millimeters"},
        "x_offset": {"value": 0, "unit": "centimeters"},
    }
    load_profile(design)  # Reachable narrow range.
    design["joints"][ACTION_NAMES[0]]["limits_deg"] = [-200, 200]
    with pytest.raises(ValueError, match="linkage"):
        load_profile(design)


def test_selected_profile_is_valid_without_freezing_calibration(
    design, tmp_path, monkeypatch
):
    path = tmp_path / "deployed-orin-profile.json"
    path.write_text(json.dumps(design))
    monkeypatch.setenv("CATBOT_ROBOT_PROFILE", str(path))
    profile = load_profile()
    mapping = to_mapping(profile)
    assert len(set(mapping["actuator_names"])) == len(ACTION_NAMES)
    assert all(
        low < high
        for low, high in zip(mapping["minimum_degrees"], mapping["maximum_degrees"])
    )


@pytest.mark.parametrize("upper,lower", [(0.343, 0.265), (0.25, 0.30), (0.4, 0.2)])
def test_geometry_is_versioned_and_survives_transport(design, upper, lower):
    design.update(
        schema_version=2, geometry={"upper_length_m": upper, "lower_length_m": lower}
    )
    resolved = load_profile(design)
    assert resolve_profile(resolved=json.dumps(resolved))["geometry"] == {
        "upper_length_m": upper,
        "lower_length_m": lower,
    }


@pytest.mark.parametrize("value", [0, -0.1, True, float("inf")])
def test_invalid_geometry_is_rejected(design, value):
    design.update(
        schema_version=2, geometry={"upper_length_m": value, "lower_length_m": 0.2}
    )
    with pytest.raises(ValueError):
        load_profile(design)


def test_reachable_but_noninvertible_linkage_range_is_rejected(design):
    transmission = design["transmissions"]["rotary"]
    transmission.pop("motor_turns_per_actuator_turn")
    transmission["ballscrew_linkage"] = {
        "L1": 2,
        "L2": 4,
        "A": 1,
        "B": 0.5,
        "ballscrew_travel_per_motor_turn": {"value": 4, "unit": "millimeters"},
        "x_offset": {"value": 0, "unit": "centimeters"},
    }
    load_profile(design)
    design["joints"][ACTION_NAMES[0]]["limits_deg"] = [-89, 10]
    with pytest.raises(ValueError, match="invertible"):
        load_profile(design)


@pytest.mark.parametrize(
    "quaternion", [[0, 0, 0, 0], [1e308] * 4, [1, 0, 0], [True, 0, 0, 0]]
)
def test_invalid_sensor_rotation_fails_before_transport(design, quaternion):
    design["sensors"]["body_from_camera_wxyz"] = quaternion
    with pytest.raises(ValueError):
        load_profile(design)


def test_legacy_mapping_is_explicit_and_cannot_compete_with_profile(tmp_path, design):
    path = tmp_path / "mapping.json"
    path.write_text(json.dumps(to_mapping(load_profile(design))))
    mapping, profile = resolve_mapping(str(path))
    assert profile is None and mapping["offsets_degrees"] == [7] * 12
    with pytest.raises(ValueError, match="cannot override"):
        resolve_mapping(str(path), "default")
    with pytest.raises(ValueError, match="not both"):
        resolve_profile("default", resolved=json.dumps(design))
    with pytest.raises(ValueError, match="only"):
        foundation_config({"actuator": {}}, load_profile(design))
    with pytest.raises(ValueError, match="CAN bus"):
        foundation_config({"can_bus": {}}, load_profile(design))


def test_no_implicit_robot_is_defined_by_catbot(monkeypatch, tmp_path):
    monkeypatch.setenv("CATBOT_ROBOT_PROFILE", str(tmp_path / "not-deployed.json"))
    with pytest.raises(FileNotFoundError):
        load_profile()


def test_orin_supplies_io_and_model_characteristics(design):
    design.update(
        schema_version=2,
        geometry={
            "upper_length_m": 0.3,
            "lower_length_m": 0.2,
            "torso_size_m": [0.6, 0.3, 0.2],
            "torso_mass_kg": 11,
        },
    )
    design["foundation"] = {
        "can_bus": {
            "test_can": {
                "busConfig": {"channel": "fixture_can", "interface": "socketcan"}
            }
        }
    }
    design["transmissions"]["rotary"]["model"] = {
        "joint_stiffness_nm_per_rad": 31,
        "joint_damping_nms_per_rad": 1.2,
        "backlash_deg": 3,
    }
    profile = load_profile(design)
    hardware = foundation_config({"robot_profile": "default"}, profile)
    assert hardware["can_bus"]["test_can"]["busConfig"]["channel"] == "fixture_can"
    assert "model" not in hardware["actuator_motion_profile"]["axis_0"]
    with pytest.raises(ValueError, match="once"):
        foundation_config({"can_bus": {}}, profile)


def test_model_references_resolve_without_defaults(design):
    design.update(
        schema_version=3,
        model={"lower_length_m": 0.265, "foot_offset_m": {"ref": "lower_length_m"}},
    )
    profile = load_profile(design)
    assert profile["model"]["foot_offset_m"] == 0.265
    assert design["model"]["foot_offset_m"] == {"ref": "lower_length_m"}
    design["model"]["lower_length_m"] = {"ref": "foot_offset_m"}
    with pytest.raises(ValueError, match="cyclic"):
        load_profile(design)


@pytest.mark.parametrize(
    "change",
    [
        {"model_sign": True},
        {"model_sign": 0},
        {"model_offset_deg": float("inf")},
        {"limits_deg": [0, 0]},
        {"limits_deg": [float("nan"), 1]},
        {"actuator_name": " "},
        {"actuator_name": "axis_1"},
    ],
)
def test_profile_and_legacy_mapping_reject_same_invalid_joint(design, change):
    from catbot_description.profile import validate_mapping

    design["joints"][ACTION_NAMES[0]].update(change)
    with pytest.raises(ValueError):
        load_profile(design)
    with pytest.raises(ValueError):
        validate_mapping(to_mapping(design))
