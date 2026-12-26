//! Pi-side policy gate. Receipt times are monotonic seconds supplied by the caller.
//! ROS wall time is used only for the action stamp sanity check.

use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Mode {
    #[default]
    Boot,
    Idle,
    Ready,
    Holding,
    Running,
    Degraded,
    Emergency,
    Shutdown,
}

impl Mode {
    #[must_use]
    pub const fn status(self) -> &'static str {
        match self {
            Self::Boot => "boot",
            Self::Idle => "idle",
            Self::Ready => "ready",
            Self::Holding => "holding",
            Self::Running => "running",
            Self::Degraded => "degraded",
            Self::Emergency => "emergency",
            Self::Shutdown => "shutdown",
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Limits {
    pub action_age: f64,
    pub heartbeat_age: f64,
    pub max_rtt: f64,
    pub max_jitter: f64,
    pub freshness_window: f64,
}

impl Default for Limits {
    fn default() -> Self {
        Self {
            action_age: 0.5,
            heartbeat_age: 1.,
            max_rtt: 0.15,
            max_jitter: 0.05,
            freshness_window: 1.,
        }
    }
}

#[derive(Debug)]
pub struct Action<'a> {
    pub session: &'a str,
    pub sequence: u64,
    pub stamp: f64,
    pub names: &'a [&'a str],
    pub positions: &'a [f64],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Failure {
    Wait,
    Link,
    Stream,
    Hard,
}

#[derive(Default, Debug)]
struct Peer {
    session: String,
    sequence: u64,
    heartbeat: Option<f64>,
    degraded: Option<String>,
    echo: Option<(f64, f64)>,
    jitter: f64,
}

#[derive(Debug)]
pub struct ActionGate {
    limits: Limits,
    mode: Mode,
    reason: String,
    last_rejection: String,
    boot: Option<f64>,
    probe_id: u64,
    probes: BTreeMap<u64, f64>,
    peer: Peer,
    echo_seen: bool,
    sequence: Option<u64>,
    stamp: Option<f64>,
    receipt: Option<f64>,
    latch: Option<(f64, Failure)>,
}

impl Default for ActionGate {
    fn default() -> Self {
        Self {
            limits: Limits::default(),
            mode: Mode::Boot,
            reason: "boot".into(),
            last_rejection: String::new(),
            boot: None,
            probe_id: 0,
            probes: BTreeMap::new(),
            peer: Peer::default(),
            echo_seen: false,
            sequence: None,
            stamp: None,
            receipt: None,
            latch: None,
        }
    }
}

impl ActionGate {
    /// # Errors
    /// Rejects non-positive or non-finite thresholds.
    pub fn new(limits: Limits) -> Result<Self, &'static str> {
        if [
            limits.action_age,
            limits.heartbeat_age,
            limits.max_rtt,
            limits.max_jitter,
            limits.freshness_window,
        ]
        .iter()
        .any(|v| !v.is_finite() || *v <= 0.)
        {
            return Err("Link limits must be positive and finite");
        }
        Ok(Self {
            limits,
            ..Self::default()
        })
    }

    #[must_use]
    pub const fn mode(&self) -> Mode {
        self.mode
    }
    #[must_use]
    pub fn reason(&self) -> &str {
        &self.reason
    }
    #[must_use]
    pub fn last_rejection(&self) -> &str {
        &self.last_rejection
    }

    pub fn probe(&mut self, now: f64) -> u64 {
        self.boot.get_or_insert(now);
        self.probe_id += 1;
        self.probes
            .retain(|_, sent| now - *sent <= self.limits.heartbeat_age);
        self.probes.insert(self.probe_id, now);
        self.probe_id
    }

    fn reject(&mut self, now: f64, kind: Failure, reason: &str) -> bool {
        self.last_rejection.clear();
        self.last_rejection.push_str(reason);
        if !matches!(self.mode, Mode::Emergency | Mode::Shutdown | Mode::Holding) {
            self.last_rejection.clone_into(&mut self.reason);
        }
        if matches!(self.mode, Mode::Running | Mode::Ready) {
            match kind {
                Failure::Wait => return false,
                Failure::Hard => self.latch = None,
                Failure::Link | Failure::Stream => {
                    // Stop forwarding immediately. Only the mode change is debounced.
                    let (since, stream) = self.latch.get_or_insert((now, kind));
                    *stream = kind;
                    if now - *since < self.limits.freshness_window {
                        return false;
                    }
                }
            }
            self.mode = Mode::Degraded;
        }
        false
    }

    pub fn heartbeat(
        &mut self,
        session: &str,
        sequence: u64,
        degraded: bool,
        probe_id: u64,
        now: f64,
        detail: &str,
    ) -> bool {
        self.boot.get_or_insert(now);
        if session.is_empty() || sequence == 0 {
            return self.reject(now, Failure::Hard, "missing Orin session");
        }
        if !self.peer.session.is_empty() && self.peer.session != session {
            if matches!(
                self.mode,
                Mode::Ready | Mode::Running | Mode::Degraded | Mode::Emergency
            ) {
                return self.reject(
                    now,
                    Failure::Hard,
                    "Orin session changed; explicit recovery required",
                );
            }
            self.peer = Peer::default();
            self.sequence = None;
            self.receipt = None;
            self.stamp = None;
        }
        if sequence <= self.peer.sequence {
            return self.reject(now, Failure::Hard, "replayed Orin heartbeat");
        }
        session.clone_into(&mut self.peer.session);
        self.peer.sequence = sequence;
        self.peer.heartbeat = Some(now);
        self.peer.degraded = degraded.then(|| detail.trim().to_owned());
        if let Some(sent) = self.probes.remove(&probe_id) {
            self.echo_seen = true;
            let sample = now - sent;
            if let Some((_, previous)) = self.peer.echo {
                self.peer.jitter = 0.8 * self.peer.jitter + 0.2 * (sample - previous).abs();
            }
            self.peer.echo = Some((now, sample));
        }
        self.check(now, false)
    }

    fn link(&self, now: f64) -> Result<(), (Failure, String)> {
        let waiting = matches!(self.mode, Mode::Boot | Mode::Idle)
            || self.boot.is_some_and(|start| now - start <= 15.);
        let fresh = |at| (0.0..=self.limits.heartbeat_age).contains(&(now - at));
        if self.peer.heartbeat.is_none() && waiting {
            return Err((Failure::Wait, "waiting for first Orin heartbeat".into()));
        }
        if !self.peer.heartbeat.is_some_and(fresh) {
            return Err((Failure::Link, "Orin heartbeat lost".into()));
        }
        if let Some(detail) = &self.peer.degraded {
            let soft = [
                "policy action stream unavailable",
                "Pi unavailable",
                "Pi hardware readiness",
                "clock exchange",
                "Pi clock skew",
                "invalid clock exchange",
            ]
            .iter()
            .any(|prefix| detail.starts_with(prefix));
            let reason = if detail.is_empty() {
                "Orin reported degraded".into()
            } else {
                format!("Orin reported degraded: {detail}")
            };
            return Err((if soft { Failure::Link } else { Failure::Hard }, reason));
        }
        if !self.echo_seen && waiting {
            return Err((Failure::Wait, "waiting for first Orin probe echo".into()));
        }
        let Some((_, rtt)) = self.peer.echo.filter(|(at, _)| fresh(*at)) else {
            return Err((Failure::Link, "Orin probe echo lost".into()));
        };
        if rtt > self.limits.max_rtt || self.peer.jitter > self.limits.max_jitter {
            return Err((Failure::Link, "Orin RTT or jitter exceeds limit".into()));
        }
        Ok(())
    }

    pub fn check(&mut self, now: f64, require_action: bool) -> bool {
        self.boot.get_or_insert(now);
        if let Err((kind, reason)) = self.link(now) {
            return self.reject(now, kind, &reason);
        }
        let fresh = self
            .receipt
            .is_some_and(|at| (0.0..=self.limits.action_age).contains(&(now - at)));
        if fresh || matches!(self.latch, Some((_, Failure::Link))) {
            self.latch = None;
        }
        if require_action && !fresh {
            return self.reject(now, Failure::Stream, "Orin action stream stale");
        }
        if !matches!(self.mode, Mode::Emergency | Mode::Shutdown) {
            if matches!(self.mode, Mode::Ready | Mode::Running) && !fresh {
                "Orin action stream stale".clone_into(&mut self.reason);
            } else if self.latch.is_none() {
                "healthy".clone_into(&mut self.reason);
            }
        }
        true
    }

    /// Returns true only for actions eligible for forwarding. A valid idle
    /// action seeds freshness but is never itself forwarded.
    pub fn action(&mut self, action: &Action<'_>, wall_now: f64, now: f64) -> bool {
        if matches!(self.mode, Mode::Emergency | Mode::Shutdown | Mode::Degraded)
            || !self.check(now, false)
        {
            return false;
        }
        let seq = action.sequence;
        let rejection = if action.session != self.peer.session {
            "action session mismatch"
        } else if seq == 0 {
            "invalid action sequence"
        } else if self.sequence.is_some_and(|last| {
            seq <= last || (!matches!(self.mode, Mode::Boot | Mode::Idle) && seq - last != 1)
        }) {
            if self.mode == Mode::Holding {
                self.receipt = None;
            }
            "action out of sequence"
        } else if !(-0.5..=0.5).contains(&(wall_now - action.stamp)) {
            "stale action or unsynchronized ROS clocks"
        } else if self.stamp.is_some_and(|last| action.stamp < last) {
            "action timestamp regressed"
        } else if action.names.is_empty()
            || action.names.len() != action.positions.len()
            || action
                .names
                .iter()
                .enumerate()
                .any(|(i, name)| action.names[..i].contains(name))
            || action.positions.iter().any(|p| !p.is_finite())
        {
            "malformed policy action"
        } else {
            self.sequence = Some(seq);
            self.receipt = Some(now);
            self.stamp = Some(action.stamp);
            self.latch = None;
            "healthy".clone_into(&mut self.reason);
            return self.mode == Mode::Running;
        };
        self.reject(now, Failure::Hard, rejection)
    }

    /// Called only after the supervisor has verified hardware readiness.
    pub fn ready(&mut self) -> bool {
        if !matches!(self.mode, Mode::Boot | Mode::Idle) {
            return false;
        }
        self.mode = Mode::Ready;
        true
    }

    pub fn start(&mut self, now: f64) -> bool {
        if !matches!(self.mode, Mode::Ready | Mode::Holding) || !self.check(now, true) {
            return false;
        }
        self.mode = Mode::Running;
        true
    }

    pub fn emergency(&mut self, reason: &str) {
        self.mode = Mode::Emergency;
        reason.clone_into(&mut self.reason);
    }

    pub fn recover(&mut self) -> bool {
        if self.mode != Mode::Emergency {
            return false;
        }
        *self = Self {
            limits: self.limits,
            probe_id: self.probe_id,
            mode: Mode::Idle,
            reason: "recovered; explicit startup required".into(),
            ..Self::default()
        };
        true
    }
}

pub mod adapter;
pub mod feedback;
pub mod manual;
pub mod policy;
pub mod scripts;

pub mod settings;
