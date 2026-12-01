"""One hardware definition, projected into each consumer's existing interface."""

import copy
import hashlib
import json
import math
from pathlib import Path

ACTION_NAMES = tuple(
    f"{leg}_{joint}"
    for leg in ("fl", "fr", "rl", "rr")
    for joint in ("hip_abduction", "hip_flexion", "knee")
)


def default_profile_path():
    return Path(__file__).with_name("profiles") / "default.json"


def _number(value, name, *, positive=False):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f"{name} must be finite numeric data")
    if positive and value <= 0:
        raise ValueError(f"{name} must be positive")
    return value


def _keys(value, expected, name):
    if not isinstance(value, dict) or value.keys() != set(expected):
        raise ValueError(f"Invalid {name} fields; expected {sorted(expected)}")


def _vector(value, size, name):
    if not isinstance(value, list) or len(value) != size:
        raise ValueError(f"{name} must contain {size} numbers")
    return [_number(v, name) for v in value]


def _merge(base, overlay):
    """Calibration may change known fields only; arrays replace atomically."""
    if not isinstance(overlay, dict):
        raise ValueError("Calibration must be an object")  # noqa: TRY004 - invalid configuration
    for key, value in overlay.items():
        if key not in base:
            raise ValueError(f"Unknown calibration field: {key}")
        if isinstance(base[key], dict):
            _merge(base[key], value)
        else:
            base[key] = copy.deepcopy(value)


def _read(source):
    return (
        copy.deepcopy(source)
        if isinstance(source, dict)
        else json.loads(Path(source).expanduser().read_text())
    )


def load_profile(source=None, calibration=None):
    """Read a profile or resolved object, apply calibration, and validate it."""
    try:
        return _load_profile(source, calibration)
    except (TypeError, KeyError, AttributeError, OverflowError) as error:
        raise ValueError("Malformed hardware profile") from error


def _load_profile(source=None, calibration=None):
    data = _read(default_profile_path() if source in (None, "", "default") else source)
    for joint in data.get("joints", {}).values():
        joint.setdefault("screw_zero_offset_cm", None)
    if calibration:
        overlay = _read(calibration)
        if not isinstance(overlay, dict) or not overlay.keys() <= {"joints", "sensors"}:
            raise ValueError("Calibration may contain only joints and sensors")
        # Keep wiring, transmissions and physical limits in the robot design.
        for joint, values in overlay.get("joints", {}).items():
            if not isinstance(values, dict) or not values.keys() <= {
                "model_offset_deg",
                "screw_zero_offset_cm",
            }:
                raise ValueError(f"Invalid joint calibration: {joint}")
        _merge(data, overlay)
    _keys(
        data,
        {"schema_version", "name", "joints", "transmissions", "sensors"}
        | ({"geometry"} if data.get("schema_version") == 2 else set()),
        "profile",
    )
    if type(data["schema_version"]) is not int or data["schema_version"] not in (1, 2):
        raise ValueError("Unsupported hardware profile schema_version")
    if data["schema_version"] == 2:
        _keys(data["geometry"], {"upper_length_m", "lower_length_m"}, "geometry")
        for key in data["geometry"]:
            data["geometry"][key] = float(
                _number(data["geometry"][key], key, positive=True)
            )
    if not isinstance(data["name"], str) or not data["name"].strip():
        raise ValueError("Profile name is required")
    _keys(data["joints"], ACTION_NAMES, "joints")
    if not isinstance(data["transmissions"], dict) or not data["transmissions"]:
        raise ValueError("Transmissions are required")
    for name, transmission in data["transmissions"].items():
        common = {"inverted", "trajectory_velocity", "trajectory_acceleration"}
        linkage = "ballscrew_linkage" in transmission
        _keys(
            transmission,
            common
            | ({"ballscrew_linkage"} if linkage else {"motor_turns_per_actuator_turn"}),
            name,
        )
        if type(transmission["inverted"]) is not bool:
            raise ValueError("Transmission inverted must be boolean")
        for key, unit in (
            ("trajectory_velocity", "motor_turns_per_second"),
            ("trajectory_acceleration", "motor_turns_per_second_squared"),
        ):
            _quantity(transmission[key], unit, key)
        if linkage:
            _validate_linkage(transmission["ballscrew_linkage"])
        else:
            _number(transmission["motor_turns_per_actuator_turn"], name, positive=True)
    names, axes = set(), set()
    for action, joint in data["joints"].items():
        _keys(
            joint,
            {
                "actuator_name",
                "model_sign",
                "model_offset_deg",
                "screw_zero_offset_cm",
                "limits_deg",
                "transmission",
                "mc",
            },
            action,
        )
        name = joint["actuator_name"]
        if not isinstance(name, str) or not name.strip() or name in names:
            raise ValueError("Actuator names must be unique nonempty strings")
        names.add(name)
        if type(joint["model_sign"]) not in (int, float) or joint["model_sign"] not in (
            -1,
            1,
        ):
            raise ValueError("Model sign must be +1 or -1")
        _number(joint["model_offset_deg"], "model_offset_deg")
        low, high = _vector(joint["limits_deg"], 2, "limits_deg")
        if low >= high:
            raise ValueError("Joint lower limit must be below upper limit")
        if joint["transmission"] not in data["transmissions"]:
            raise ValueError("Unknown transmission")
        transmission = data["transmissions"][joint["transmission"]]
        if joint["screw_zero_offset_cm"] is not None:
            _number(joint["screw_zero_offset_cm"], "screw_zero_offset_cm")
            if "ballscrew_linkage" not in transmission:
                raise ValueError("Screw zero offset requires a ballscrew transmission")
        if "ballscrew_linkage" in transmission:
            _reachable(transmission["ballscrew_linkage"], low, high)
        mc = joint["mc"]
        _keys(
            mc,
            {"bus", "axisID", "controller_reboot_axis", "control_mode", "input_mode"},
            "mc",
        )
        if not isinstance(mc["bus"], str) or not mc["bus"]:
            raise ValueError("MC bus is required")
        for key in ("axisID", "controller_reboot_axis", "control_mode", "input_mode"):
            if type(mc[key]) is not int or mc[key] < 0:
                raise ValueError(f"Invalid MC {key}")
        axis = (mc["bus"], mc["axisID"])
        if axis in axes:
            raise ValueError("Duplicate MC axis on bus")
        axes.add(axis)
    _keys(
        data["sensors"],
        {
            "body_to_camera_xyz",
            "body_from_camera_wxyz",
            "body_from_imu_wxyz",
            "imu_includes_gravity",
        },
        "sensors",
    )
    _vector(data["sensors"]["body_to_camera_xyz"], 3, "body_to_camera_xyz")
    for name in ("body_from_camera_wxyz", "body_from_imu_wxyz"):
        q = _vector(data["sensors"][name], 4, name)
        norm = math.hypot(*q)
        if not math.isfinite(norm) or norm < 1e-6:
            raise ValueError("Sensor quaternion must have a finite nonzero norm")
        if not math.isclose(norm, 1.0, rel_tol=0, abs_tol=1e-12):
            data["sensors"][name] = [v / norm for v in q]
    if type(data["sensors"]["imu_includes_gravity"]) is not bool:
        raise ValueError("imu_includes_gravity must be boolean")
    return data


def _quantity(value, unit, name):
    _keys(value, {"value", "unit"}, name)
    if value["unit"] != unit:
        raise ValueError(f"{name} requires {unit}")
    _number(value["value"], name, positive=True)


def _validate_linkage(link):
    _keys(
        link,
        {"L1", "L2", "A", "B", "ballscrew_travel_per_motor_turn", "x_offset"},
        "linkage",
    )
    for name in ("L1", "L2", "A", "B"):
        _number(link[name], name, positive=name in ("L1", "L2"))
    if link["B"] < 0:
        raise ValueError("Linkage B must be nonnegative")
    pitch = link["ballscrew_travel_per_motor_turn"]
    _quantity(pitch, "millimeters", "ballscrew_travel_per_motor_turn")
    offset = link["x_offset"]
    _keys(offset, {"value", "unit"}, "x_offset")
    if offset["unit"] != "centimeters":
        raise ValueError("x_offset requires centimeters")
    _number(offset["value"], "x_offset")


def _reachable(link, low, high):
    # Check extrema across the whole interval, including interior multiples of pi.
    angles = [math.radians(low), math.radians(high)]
    if high - low >= 360:
        angles += [0, math.pi]
    else:
        angles += [
            k * math.pi
            for k in range(
                math.ceil(angles[0] / math.pi), math.floor(angles[1] / math.pi) + 1
            )
        ]
    if any(abs(link["B"] - link["L1"] * math.cos(a)) >= link["L2"] for a in angles):
        raise ValueError("Unreachable or singular linkage within joint limits")
    # The inverse used for measured feedback selects one assembly branch.
    for degrees in (low, high):
        angle = math.radians(degrees)
        vertical = link["B"] - link["L1"] * math.cos(angle)
        root = math.sqrt(link["L2"] ** 2 - vertical**2)
        slope = (
            -link["L1"] * math.cos(angle)
            - vertical * link["L1"] * math.sin(angle) / root
        )
        if abs(slope) < 1e-9 * max(1, link["L1"]):
            raise ValueError("Singular knee linkage at joint limit")
        horizontal = -link["L1"] * math.sin(angle) + root
        distance = math.hypot(horizontal, link["B"])
        if not distance or not math.isfinite(distance):
            raise ValueError("Invalid knee linkage assembly")
        cosine = (link["L1"] ** 2 + distance**2 - link["L2"] ** 2) / (
            2 * link["L1"] * distance
        )
        if not math.isfinite(cosine) or abs(cosine) > 1 + 1e-10:
            raise ValueError("Unreachable knee linkage assembly")
        recovered = (
            math.degrees(
                math.atan2(link["B"], horizontal)
                + math.acos(max(-1.0, min(1.0, cosine)))
            )
            - 90
        )
        if not math.isclose(recovered, degrees, rel_tol=0, abs_tol=1e-6):
            raise ValueError("Joint limits exceed the invertible knee linkage range")


def profile_hash(profile):
    return hashlib.sha256(
        json.dumps(
            profile, sort_keys=True, separators=(",", ":"), allow_nan=False
        ).encode()
    ).hexdigest()


def to_mapping(profile):
    joints = [profile["joints"][name] for name in ACTION_NAMES]
    return {
        "actuator_names": [j["actuator_name"] for j in joints],
        "signs": [j["model_sign"] for j in joints],
        "offsets_degrees": [j["model_offset_deg"] for j in joints],
        "minimum_degrees": [j["limits_deg"][0] for j in joints],
        "maximum_degrees": [j["limits_deg"][1] for j in joints],
    }


def resolve_profile(profile="", calibration="", resolved=""):
    if resolved:
        if profile or calibration:
            raise ValueError(
                "Use resolved robot_description or profile/calibration, not both"
            )
        return load_profile(json.loads(resolved))
    return load_profile(profile, calibration)


def resolve_mapping(mapping_file="", profile="", calibration="", resolved=""):
    if mapping_file:
        if profile or calibration or resolved:
            raise ValueError("Legacy mapping_file cannot override a robot profile")
        return _read(mapping_file), None
    description = resolve_profile(profile, calibration, resolved)
    return to_mapping(description), description


def foundation_config(config, profile):
    """Project profile data into registered Foundation parsers, preserving order."""
    result = copy.deepcopy(config)
    result.pop("robot_profile", None)
    for key in ("actuator_motion_profile", "odrive_motor", "actuator"):
        if key in result:
            raise ValueError(
                f"Hardware {key} must be defined in the robot profile only"
            )
    profiles, motors, actuators = {}, {}, {}
    for joint in profile["joints"].values():
        name = joint["actuator_name"]
        if joint["mc"]["bus"] not in result.get("can_bus", {}):
            raise ValueError(f"Unknown CAN bus for {name}")
        motion = copy.deepcopy(profile["transmissions"][joint["transmission"]])
        if joint["screw_zero_offset_cm"] is not None:
            motion["ballscrew_linkage"]["x_offset"] = {
                "value": joint["screw_zero_offset_cm"],
                "unit": "centimeters",
            }
        motion["position_min"] = {"value": joint["limits_deg"][0], "unit": "degrees"}
        motion["position_max"] = {"value": joint["limits_deg"][1], "unit": "degrees"}
        profiles[name] = motion
        motors[name] = copy.deepcopy(joint["mc"])
        actuators[name] = {"motor": name, "profile": name}
    result.update(
        actuator_motion_profile=profiles, odrive_motor=motors, actuator=actuators
    )
    return result
