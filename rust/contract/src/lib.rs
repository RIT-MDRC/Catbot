//! Pi-side consumer of the pinned common description. No ROS or device I/O.
pub use catbot_description as description;

/// Decode a heartbeat log line without losing fields from newer writers.
/// # Errors
/// Fails when the line is not a JSON object.
pub fn decode_record(
    line: &str,
) -> Result<serde_json::Map<String, serde_json::Value>, serde_json::Error> {
    serde_json::from_str(line)
}

/// Match Foundation's legacy motor parser without modifying shared profile data.
/// # Errors
/// Rejects invalid hardware projections and missing or ambiguous axis identifiers.
pub fn profile_hardware(
    config: &serde_json::Value,
    profile: &serde_json::Value,
) -> description::Result<serde_json::Value> {
    let mut hardware = description::foundation_config(config, profile)?;
    let invalid = || description::Error::Invalid("odrive_motor axis".to_owned());
    let motors = hardware["odrive_motor"]
        .as_object_mut()
        .ok_or_else(invalid)?;
    for motor in motors.values_mut() {
        let fields = motor.as_object_mut().ok_or_else(invalid)?;
        if fields.contains_key("axis_id") {
            return Err(invalid());
        }
        let axis = fields
            .shift_remove("axisID")
            .filter(serde_json::Value::is_u64)
            .ok_or_else(invalid)?;
        fields.insert("axis_id".to_owned(), axis);
    }
    Ok(hardware)
}
