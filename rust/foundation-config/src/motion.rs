use serde::Deserialize;

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Motion {
    pub motor_turns_per_actuator_turn: Option<f64>,
    pub ballscrew_linkage: Option<Linkage>,
    #[serde(default)]
    pub inverted: bool,
    pub position_min: Quantity,
    pub position_max: Quantity,
    pub trajectory_velocity: Quantity,
    pub trajectory_acceleration: Quantity,
}
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Quantity {
    pub value: f64,
    pub unit: String,
}
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Linkage {
    #[serde(rename = "L1")]
    pub l1: f64,
    #[serde(rename = "L2")]
    pub l2: f64,
    #[serde(rename = "A")]
    pub a: f64,
    #[serde(rename = "B")]
    pub b: f64,
    pub ballscrew_travel_per_motor_turn: Quantity,
    pub x_offset: Option<Quantity>,
}

impl Quantity {
    fn length(&self) -> bool {
        matches!(self.unit.as_str(), "centimeters" | "millimeters")
    }
    fn degrees(&self, ratio: Option<f64>) -> Option<f64> {
        let degrees = match self.unit.as_str() {
            "degrees" => self.value,
            "actuator_turns" => self.value * 360.0,
            "motor_turns" => self.value * 360.0 / ratio?,
            _ => return None,
        };
        degrees.is_finite().then_some(degrees)
    }
    fn valid_rate(&self, suffix: &str, ratio: Option<f64>) -> bool {
        let value = match self.unit.strip_suffix(suffix) {
            Some("motor_turns") => self.value,
            Some("actuator_turns") => self.value * ratio.unwrap_or_default(),
            Some("degrees") => self.value * ratio.unwrap_or_default() / 360.0,
            _ => return false,
        };
        value.is_finite() && value > 0.0
    }
}

impl Motion {
    pub(super) fn validate(&self) -> Result<(), &'static str> {
        let ratio = self.motor_turns_per_actuator_turn;
        let min = self.position_min.degrees(ratio).ok_or("position_min")?;
        let max = self.position_max.degrees(ratio).ok_or("position_max")?;
        if min >= max {
            return Err("position limits");
        }
        match (&self.ballscrew_linkage, ratio) {
            (None, Some(r)) if r > 0.0 => {}
            (Some(link), None) => {
                let pitch = &link.ballscrew_travel_per_motor_turn;
                if link.l1 <= 0.0
                    || link.l2 <= 0.0
                    || link.b < 0.0
                    || !pitch.length()
                    || pitch.value <= 0.0
                    || link.x_offset.as_ref().is_some_and(|x| !x.length())
                {
                    return Err("ballscrew_linkage");
                }
                for angle in [min, max] {
                    let delta = link.b - link.l1 * angle.to_radians().cos();
                    let radicand = link.l2.powi(2) - delta.powi(2);
                    if !radicand.is_finite() || radicand < -1e-10 {
                        return Err("unreachable knee angle");
                    }
                }
            }
            _ => return Err("transmission"),
        }
        if !self.trajectory_velocity.valid_rate("_per_second", ratio) {
            return Err("trajectory_velocity");
        }
        if !self
            .trajectory_acceleration
            .valid_rate("_per_second_squared", ratio)
        {
            return Err("trajectory_acceleration");
        }
        Ok(())
    }
}
