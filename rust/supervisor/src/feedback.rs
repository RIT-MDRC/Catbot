//! Receipt-time checks shared by the policy, manual and maintenance paths.
use std::collections::BTreeMap;

#[derive(Debug, Clone, PartialEq)]
pub enum Fault {
    MissingHealth,
    StaleHealth,
    Health(String),
    Network,
    Temperature,
    StaleBody,
    Roster,
    Heartbeat(String),
    Controller(String),
    Disarmed(String),
    StaleAngles,
    Angle(String),
    Hold(String),
}

impl Fault {
    #[must_use]
    pub fn status(&self) -> String {
        match self {
            Self::MissingHealth => "Pi health not sampled".into(),
            Self::StaleHealth => "Pi health sample stale".into(),
            Self::Health(errors) => format!("Pi health unavailable: {errors}"),
            Self::Network => "Pi network interface is not up".into(),
            Self::Temperature => "Pi temperature exceeds limit or is unknown".into(),
            Self::StaleBody => "Foundation state stream stale".into(),
            Self::Roster => "Foundation requires the complete actuator state roster".into(),
            Self::Heartbeat(s) => format!("Foundation actuator heartbeat unavailable: {s}"),
            Self::Controller(s) => format!("Foundation actuator fault: {s}"),
            Self::Disarmed(s) => format!("Foundation actuator not ready: {s}"),
            Self::StaleAngles => "Measured actuator angle stream stale".into(),
            Self::Angle(s) => format!("Invalid measured actuator angle: {s}"),
            Self::Hold(s) => format!("Startup hold differs from measured angle: {s}"),
        }
    }
    pub(crate) fn transient(&self) -> bool {
        matches!(
            self,
            Self::MissingHealth
                | Self::StaleHealth
                | Self::StaleBody
                | Self::Roster
                | Self::Heartbeat(_)
                | Self::StaleAngles
        ) || matches!(self, Self::Disarmed(s) if s.contains("waiting for fresh valid encoder/position feedback"))
    }
}

#[derive(Clone, Debug)]
pub struct Health {
    pub at: f64,
    pub network_up: bool,
    pub temperature: Option<f64>,
    pub errors: Vec<String>,
}

#[derive(Clone, Debug, Default)]
pub struct Axis {
    pub heartbeat: bool,
    pub ready: bool,
    pub state: u8,
    /// Axis, motor, encoder, sensorless and controller in wire order.
    pub errors: [(u64, Vec<String>); 5],
}
impl Axis {
    #[must_use]
    pub fn faulted(&self) -> bool {
        self.errors.iter().any(|(mask, _)| *mask != 0)
    }
    pub(crate) fn check(&self, name: &str) -> Result<(), Fault> {
        if self.heartbeat && !self.faulted() {
            return Ok(());
        }
        let mut fields = vec![
            format!("axis_state={}", self.state),
            format!(
                "heartbeat_available={}",
                if self.heartbeat { "True" } else { "False" }
            ),
        ];
        for (label, (mask, messages)) in ["axis", "motor", "encoder", "sensorless", "controller"]
            .into_iter()
            .zip(&self.errors)
        {
            let decoded = if *mask == 0 {
                "NONE".into()
            } else if messages.is_empty() {
                "UNDECODED".into()
            } else {
                messages.join(", ")
            };
            fields.push(format!("{label}_error_flags={mask} [{decoded}]"));
        }
        let detail = format!("{name} ({})", fields.join(", "));
        Err(if self.heartbeat {
            Fault::Controller(detail)
        } else {
            Fault::Heartbeat(detail)
        })
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Position {
    pub valid: bool,
    pub degrees: f64,
    pub velocity: f64,
}
impl Position {
    #[must_use]
    pub fn settled(self, target: f64, position_tolerance: f64, velocity_tolerance: f64) -> bool {
        self.valid
            && self.degrees.is_finite()
            && self.velocity.is_finite()
            && target.is_finite()
            && (self.degrees - target).abs() <= position_tolerance
            && self.velocity.abs() <= velocity_tolerance
    }
}

#[derive(Clone, Debug, Default)]
pub struct Feedback {
    pub health: Option<Health>,
    pub body_at: Option<f64>,
    pub body: BTreeMap<String, Axis>,
    pub positions_at: Option<f64>,
    pub positions: BTreeMap<String, Position>,
}

#[derive(Clone, Copy, Debug)]
pub struct Thresholds {
    pub health_period: f64,
    pub max_temperature: f64,
    pub body_timeout: f64,
    pub position_tolerance: f64,
    pub velocity_tolerance: f64,
}
impl Default for Thresholds {
    fn default() -> Self {
        Self {
            health_period: 1.,
            max_temperature: 80.,
            body_timeout: 0.5,
            position_tolerance: 1.,
            velocity_tolerance: 1.,
        }
    }
}
impl Thresholds {
    pub(crate) fn valid(self) -> bool {
        [
            self.health_period,
            self.max_temperature,
            self.body_timeout,
            self.position_tolerance,
            self.velocity_tolerance,
        ]
        .iter()
        .all(|v| v.is_finite() && *v > 0.)
    }
}

pub(crate) fn fresh(at: Option<f64>, now: f64, limit: f64) -> bool {
    at.is_some_and(|t| (0.0..=limit).contains(&(now - t)))
}

impl Feedback {
    /// # Errors
    /// Returns the first blocking Pi health or Foundation freshness fault.
    pub fn system(&self, now: f64, t: Thresholds) -> Result<(), Fault> {
        let s = self.health.as_ref().ok_or(Fault::MissingHealth)?;
        if !fresh(Some(s.at), now, 3. * t.health_period) {
            return Err(Fault::StaleHealth);
        }
        let errors: Vec<_> = s
            .errors
            .iter()
            .filter(|e| !e.starts_with("cpu:") && !e.starts_with("foundation:"))
            .map(String::as_str)
            .collect();
        if !errors.is_empty() {
            return Err(Fault::Health(errors.join("; ")));
        }
        if !s.network_up {
            return Err(Fault::Network);
        }
        if !s
            .temperature
            .is_some_and(|v| v.is_finite() && v < t.max_temperature)
        {
            return Err(Fault::Temperature);
        }
        if self.body.is_empty() || !fresh(self.body_at, now, t.body_timeout) {
            return Err(Fault::StaleBody);
        }
        Ok(())
    }

    /// # Errors
    /// Requires complete feedback and, for motion, armed axes.
    pub fn local(
        &self,
        names: &[String],
        now: f64,
        t: Thresholds,
        armed: bool,
    ) -> Result<(), Fault> {
        self.system(now, t)?;
        if names.is_empty() || self.body.len() != names.len() {
            return Err(Fault::Roster);
        }
        let mut blocked = Vec::new();
        for name in names {
            let axis = self.body.get(name).ok_or(Fault::Roster)?;
            axis.check(name)?;
            if armed && (!axis.ready || axis.state != 8) {
                let detail=match axis.state{
                    1=>"IDLE/disarmed (state 1), no controller faults; motion requires closed-loop control (state 8). Arm before starting policy motion".into(),
                    8=>"closed loop (state 8), no controller faults; waiting for fresh valid encoder/position feedback".into(),
                    state=>format!("controller state {state}; motion requires closed-loop control (state 8)"),
                };
                blocked.push(format!("{name} ({detail})"));
            }
        }
        if !blocked.is_empty() {
            return Err(Fault::Disarmed(blocked.join("; ")));
        }
        if !fresh(self.positions_at, now, t.body_timeout) || self.positions.len() != names.len() {
            return Err(Fault::StaleAngles);
        }
        for name in names {
            if !self
                .positions
                .get(name)
                .is_some_and(|p| p.valid && p.degrees.is_finite())
            {
                return Err(Fault::Angle(name.clone()));
            }
        }
        Ok(())
    }
}

#[derive(Debug, Default)]
pub struct HeartbeatRecovery {
    kind: Option<Source>,
    since: Option<f64>,
}
#[derive(Debug, PartialEq)]
enum Source {
    Motor,
    Orin,
}
impl HeartbeatRecovery {
    pub fn start(&mut self, reason: &str) {
        self.since = None;
        self.kind = match reason {
            "Orin heartbeat lost"
            | "Link or Foundation lost during script: Orin heartbeat lost" => Some(Source::Orin),
            s if s.starts_with("Foundation actuator heartbeat unavailable:") => Some(Source::Motor),
            _ => None,
        };
    }
    /// One-shot permission to request Foundation recovery, never to start motion.
    pub fn eligible(
        &mut self,
        now: f64,
        stable: f64,
        stopped_and_healthy: bool,
        link_ok: bool,
        faulted: bool,
    ) -> bool {
        if faulted {
            self.kind = None;
        }
        if self.kind.is_none()
            || !stopped_and_healthy
            || (self.kind == Some(Source::Orin) && !link_ok)
            || !now.is_finite()
            || !stable.is_finite()
            || stable <= 0.
        {
            self.since = None;
            return false;
        }
        if now - *self.since.get_or_insert(now) < stable {
            return false;
        }
        *self = Self::default();
        true
    }
}
