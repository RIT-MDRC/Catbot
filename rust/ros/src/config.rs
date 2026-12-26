use super::*;
use std::sync::Arc;
pub struct Config {
    pub names: Vec<String>,
    pub ids: Vec<u8>,
    pub boards: Vec<u8>,
    pub s: Settings,
    pub drag: MandatoryParameter<f64>,
    pub interface: String,
    pub pid: u32,
    // rclrs undeclares parameters when the owning handles are dropped.
    _handles: Vec<Box<dyn std::any::Any + Send + Sync>>,
}
impl Config {
    pub fn read(node: &Node) -> Result<Self, Box<dyn std::error::Error>> {
        let mut handles: Vec<Box<dyn std::any::Any + Send + Sync>> = Vec::new();
        macro_rules! param {
            ($name:expr,$v:expr) => {{
                let h = node.declare_parameter($name).default($v).read_only()?;
                let value = h.get();
                handles.push(Box::new(h));
                value
            }};
        }
        let axes: Arc<[Arc<str>]> =
            param!("actuator_names", Arc::<[Arc<str>]>::from([Arc::from("")]));
        let names: Vec<_> = axes.iter().map(ToString::to_string).collect();
        let ids: Arc<[i64]> = param!(
            "actuator_axis_ids",
            Arc::<[i64]>::from((0..names.len() as i64).collect::<Vec<_>>())
        );
        let boards: Arc<[i64]> = param!(
            "controller_reboot_axes",
            Arc::<[i64]>::from(ids.iter().map(|v| v & !1).collect::<Vec<_>>())
        );
        if names.len() != ids.len()
            || boards.len() != ids.len()
            || ids
                .iter()
                .enumerate()
                .any(|(i, id)| !(0..64).contains(id) || ids[..i].contains(id))
            || boards.iter().any(|b| !ids.contains(b))
        {
            return Err("Invalid CAN roster or board representatives".into());
        }
        let interface = param!("network_interface", Arc::<str>::from("eth0")).to_string();
        if interface.is_empty()
            || interface.contains('/')
            || matches!(interface.as_str(), "." | "..")
        {
            return Err("Expected a network interface name".into());
        }
        let pid = u32::try_from(param!("foundation_pid", 0_i64))?;
        let drag = node
            .declare_parameter("manual_drag_timeout")
            .default(0.5_f64)
            .validate(|v| {
                if v.is_finite() && *v > 0. {
                    Ok(())
                } else {
                    Err("manual_drag_timeout must be positive and finite".into())
                }
            })
            .mandatory()?;
        let mut invalid = None;
        let s = Settings::from_fn(|name, v| {
            if name == "manual_drag_timeout" {
                return drag.get();
            }
            match node.declare_parameter(name).default(v).read_only() {
                Ok(h) => {
                    let value = h.get();
                    handles.push(Box::new(h));
                    if !value.is_finite()
                        || value <= 0.
                        || Duration::try_from_secs_f64(value).is_err()
                    {
                        invalid = Some(name);
                    }
                    value
                }
                Err(_) => {
                    invalid = Some(name);
                    v
                }
            }
        });
        if let Some(name) = invalid {
            return Err(format!("invalid parameter {name}").into());
        }
        if s.min_cpu_headroom_percent > 100.
            || s.tick_period_seconds < 1e-6
            || s.probe_period_seconds < 1e-6
            || s.health_period_seconds < 1e-6
        {
            return Err("Invalid Pi health/body limits".into());
        }
        Ok(Self {
            names,
            ids: ids.iter().map(|v| *v as u8).collect(),
            boards: boards.iter().map(|v| *v as u8).collect(),
            s,
            drag,
            interface,
            pid,
            _handles: handles,
        })
    }
}
