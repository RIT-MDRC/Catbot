//! Per-client replay protection persists across emergency cancellation.
use crate::{
    Mode,
    feedback::{Feedback, Thresholds, fresh},
};
use std::collections::BTreeMap;

#[derive(Debug)]
pub struct Request<'a> {
    pub client: &'a str,
    pub sequence: u64,
    pub axis: &'a str,
    pub position: f64,
    pub streaming: bool,
}
#[derive(Debug)]
struct Target {
    position: f64,
    at: f64,
    streaming: bool,
}
#[derive(Debug)]
pub struct Manual {
    seen: BTreeMap<(String, String), u64>,
    targets: BTreeMap<String, Target>,
    drag: f64,
    move_timeout: f64,
    limits_timeout: f64,
    limits: BTreeMap<String, (f64, f64)>,
    limits_at: Option<f64>,
}
impl Default for Manual {
    fn default() -> Self {
        Self {
            seen: BTreeMap::new(),
            targets: BTreeMap::new(),
            drag: 0.5,
            move_timeout: 15.,
            limits_timeout: 3.,
            limits: BTreeMap::new(),
            limits_at: None,
        }
    }
}
impl Manual {
    pub(crate) fn configure(&mut self, s: &crate::settings::Settings) {
        self.drag = s.manual_drag_timeout;
        self.move_timeout = s.manual_move_timeout_seconds;
        self.limits_timeout = s.manual_limits_timeout_seconds;
    }
    /// # Errors
    /// Rejects invalid live updates without changing the current timeout.
    pub fn set_drag_timeout(&mut self, value: f64) -> Result<(), &'static str> {
        if !value.is_finite() || value <= 0. {
            return Err("manual_drag_timeout must be positive and finite");
        }
        self.drag = value;
        Ok(())
    }
    pub fn limits(&mut self, now: f64, limits: BTreeMap<String, (f64, f64)>) {
        self.limits_at = Some(now);
        self.limits = limits;
    }
    #[must_use]
    pub fn active(&self) -> bool {
        !self.targets.is_empty()
    }
    pub fn cancel(&mut self) {
        self.targets.clear();
    }
    /// # Errors
    /// A rejected command must never be dispatched or retried with the same identity.
    pub fn accept(
        &mut self,
        r: &Request<'_>,
        now: f64,
        mode: Mode,
        available: bool,
        feedback: &Feedback,
        t: Thresholds,
    ) -> Result<(), String> {
        if r.client.is_empty()
            || r.client.chars().count() > 128
            || r.axis.is_empty()
            || r.sequence == 0
        {
            return Err("Invalid manual command identity".into());
        }
        let last = self
            .seen
            .entry((r.client.into(), r.axis.into()))
            .or_default();
        if r.sequence <= *last {
            return Err("Manual command out of order".into());
        }
        *last = r.sequence;
        if !matches!(mode, Mode::Idle | Mode::Holding | Mode::Ready) {
            return Err("manual control unavailable during policy or script".into());
        }
        feedback.system(now, t).map_err(|e| e.status())?;
        let axis = feedback
            .body
            .get(r.axis)
            .ok_or("actuator feedback unavailable")?;
        let position = feedback
            .positions
            .get(r.axis)
            .ok_or("actuator feedback unavailable")?;
        axis.check(r.axis).map_err(|e| e.status())?;
        if !fresh(feedback.positions_at, now, t.body_timeout)
            || !position.valid
            || !position.degrees.is_finite()
        {
            return Err("actuator feedback stale".into());
        }
        if !matches!(axis.state, 1 | 8) {
            return Err("actuator busy".into());
        }
        let &(lo, hi) = self
            .limits
            .get(r.axis)
            .filter(|_| fresh(self.limits_at, now, self.limits_timeout))
            .ok_or("actuator limits unavailable")?;
        if !available {
            return Err("Foundation move interface unavailable".into());
        }
        if ![lo, hi, r.position].iter().all(|v| v.is_finite()) {
            return Err("manual values must be finite".into());
        }
        if lo >= hi || !(lo..=hi).contains(&r.position) {
            return Err("manual target outside configured limits".into());
        }
        self.targets.insert(
            r.axis.into(),
            Target {
                position: r.position,
                at: now,
                streaming: r.streaming,
            },
        );
        Ok(())
    }
    pub fn tick(&mut self, now: f64, f: &Feedback, t: Thresholds) -> Vec<String> {
        let mut expired = Vec::new();
        self.targets.retain(|axis, target| {
            if now - target.at >= self.move_timeout {
                expired.push(axis.clone());
                return false;
            }
            (target.streaming && fresh(Some(target.at), now, self.drag))
                || !fresh(f.positions_at, now, t.body_timeout)
                || !f.positions.get(axis).is_some_and(|p| {
                    p.settled(target.position, t.position_tolerance, t.velocity_tolerance)
                })
        });
        expired
    }
}
