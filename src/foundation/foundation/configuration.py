"""Foundation-owned startup timing and freshness defaults."""

from catbot_description.validation import JsonObject, json_object

from catbot_description import HEARTBEAT_TIMEOUT_SECONDS, foundation_config

FOUNDATION_DEFAULTS = {
    "heartbeat_timeout_seconds": HEARTBEAT_TIMEOUT_SECONDS,
    "encoder_log_period_seconds": 1.0,
    "encoder_timeout_seconds": 0.25,
    "motor_arm_timeout_seconds": 0.5,
    "position_state_period_seconds": 0.02,
    "state_check_period_seconds": 0.05,
    "error_request_period_seconds": 1.0,
    "limits_publish_period_seconds": 1.0,
}


def profile_hardware(config: JsonObject, profile: JsonObject) -> JsonObject:
    """Adapt shared profile spelling to the Pi motor parser on a projected copy."""
    hardware = foundation_config(config, profile)
    for name, raw in json_object(hardware["odrive_motor"], "odrive_motor").items():
        motor = json_object(raw, name)
        if "axis_id" in motor:
            raise ValueError(f"Ambiguous axis for {name}")
        motor["axis_id"] = motor.pop("axisID")
    return hardware
