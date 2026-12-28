//! Shared build and startup validation. No ROS, threads, or device access.
mod motion;
pub use motion::Motion;
use pi_contract::description::{self, protocol};
use serde::Deserialize;
use serde_json::Value;
use std::{
    collections::{HashMap, HashSet},
    path::{Path, PathBuf},
};

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error(transparent)]
    Description(#[from] description::Error),
    #[error("cannot read {0}: {1}")]
    Read(PathBuf, #[source] std::io::Error),
    #[error("invalid {0}: {1}")]
    Parse(String, #[source] serde_json::Error),
    #[error("invalid Foundation setting: {0}")]
    Invalid(String),
}
type Result<T> = std::result::Result<T, Error>;

#[derive(Debug)]
pub struct Config {
    pub dbc: PathBuf,
    pub axes: Vec<Axis>,
    pub profiles: HashMap<String, Motion>,
}
#[derive(Debug)]
pub struct Axis {
    pub name: String,
    pub motor: String,
    pub channel: String,
    pub id: u8,
    pub reboot_axis: Option<u8>,
    pub profile: String,
    pub control_mode: u8,
    pub input_mode: u8,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Motor {
    axis_id: u8,
    bus: String,
    controller_reboot_axis: Option<u8>,
    control_mode: u8,
    input_mode: u8,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Actuator {
    motor: String,
    profile: String,
}

fn read(path: &Path) -> Result<Value> {
    let bytes = std::fs::read(path).map_err(|e| Error::Read(path.to_owned(), e))?;
    serde_json::from_slice(&bytes).map_err(|e| Error::Parse(path.display().to_string(), e))
}

fn group<'a>(root: &'a Value, key: &str) -> Result<&'a serde_json::Map<String, Value>> {
    root[key]
        .as_object()
        .filter(|g| !g.is_empty() && g.keys().all(|n| !n.trim().is_empty()))
        .ok_or_else(|| Error::Invalid(key.into()))
}

fn parse<T: serde::de::DeserializeOwned>(name: &str, data: &Value) -> Result<T> {
    serde_json::from_value(data.clone()).map_err(|e| Error::Parse(name.into(), e))
}

/// Load a legacy hardware file or project a robot profile over extra I/O.
/// # Errors
/// Invalid files, ambiguous mappings and unsupported settings fail before device I/O.
pub fn load(hardware: &Path, protocol_path: &Path, profile: Option<&Path>) -> Result<Config> {
    let protocol = protocol::load_protocol(protocol_path)?;
    let dbc = protocol["dbc_file"]
        .as_str()
        .ok_or_else(|| Error::Invalid("dbc_file".into()))?;
    let mut data = read(hardware)?;
    if let Some(path) = profile {
        let resolved = description::load_profile(read(path)?, None)?;
        data = pi_contract::profile_hardware(&data, &resolved)?;
    }
    let mut profiles = HashMap::new();
    for (name, value) in group(&data, "actuator_motion_profile")? {
        let motion: Motion = parse(name, value)?;
        motion
            .validate()
            .map_err(|e| Error::Invalid(format!("{name}.{e}")))?;
        profiles.insert(name.clone(), motion);
    }
    let axes = resolve_axes(&data, &protocol, &profiles)?;
    Ok(Config {
        dbc: dbc.into(),
        axes,
        profiles,
    })
}

fn resolve_axes(
    data: &Value,
    protocol: &Value,
    profiles: &HashMap<String, Motion>,
) -> Result<Vec<Axis>> {
    let root = data
        .as_object()
        .ok_or_else(|| Error::Invalid("hardware".into()))?;
    for key in root.keys() {
        if !matches!(
            key.as_str(),
            "can_bus" | "actuator_motion_profile" | "odrive_motor" | "actuator"
        ) {
            return Err(Error::Invalid(format!("unsupported device group {key}")));
        }
    }
    let buses = group(data, "can_bus")?;
    let motors = group(data, "odrive_motor")?;
    let mut ids = HashSet::new();
    let mut axes = Vec::new();
    let mut assigned = HashSet::new();
    for (name, value) in group(data, "actuator")? {
        let binding: Actuator = parse(name, value)?;
        let motor: Motor = parse(
            &binding.motor,
            motors
                .get(&binding.motor)
                .ok_or_else(|| Error::Invalid(format!("{name}.motor")))?,
        )?;
        let bus = &buses
            .get(&motor.bus)
            .ok_or_else(|| Error::Invalid(format!("{name}.bus")))?["bus_config"];
        let channel = bus["channel"]
            .as_str()
            .filter(|s| {
                !s.trim().is_empty() && !s.contains('\0') && bus["interface"] == "socketcan"
            })
            .ok_or_else(|| Error::Invalid(format!("{name}.bus_config")))?;
        if !profiles.contains_key(&binding.profile) || !assigned.insert(binding.motor.clone()) {
            return Err(Error::Invalid(format!("{name}.binding")));
        }
        if u64::from(motor.axis_id)
            >= (2048_u64 >> protocol["can_command_bits"].as_u64().unwrap_or_default())
            || !ids.insert((channel, motor.axis_id))
        {
            return Err(Error::Invalid(format!("{name}.axis_id")));
        }
        for (group_name, code) in [
            ("ControlMode", motor.control_mode),
            ("InputMode", motor.input_mode),
        ] {
            if !group(protocol, group_name)?.values().any(|v| v == code) {
                return Err(Error::Invalid(format!("{name}.{group_name}")));
            }
        }
        axes.push(Axis {
            name: name.clone(),
            motor: binding.motor,
            channel: channel.into(),
            id: motor.axis_id,
            reboot_axis: motor.controller_reboot_axis,
            profile: binding.profile,
            control_mode: motor.control_mode,
            input_mode: motor.input_mode,
        });
    }
    if assigned.len() != motors.len() {
        return Err(Error::Invalid("unassigned motor".into()));
    }
    for a in &axes {
        if a.reboot_axis
            .is_some_and(|id| !ids.contains(&(a.channel.as_str(), id)))
        {
            return Err(Error::Invalid(format!("{}.controller_reboot_axis", a.name)));
        }
    }
    Ok(axes)
}
