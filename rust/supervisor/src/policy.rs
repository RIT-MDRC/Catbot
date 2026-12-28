//! Single-owner Pi policy state. The adapter supplies receipt times, service
//! completions and feedback. Only an affirmative acknowledgement permits output.
use crate::{
    Action, ActionGate, Limits, Mode,
    feedback::{Fault, Feedback, HeartbeatRecovery, Thresholds, fresh},
    manual::Manual,
};

#[derive(Debug, Default, PartialEq, Eq)]
pub enum Process {
    #[default]
    Absent,
    Present,
}

#[derive(Debug, Default)]
pub struct Report {
    pub process: Process,
    pub bundle_id: String,
    pub preflight: bool,
    pub ready: bool,
    pub verified: bool,
    pub load_error: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ack<'a> {
    pub session: &'a str,
    pub sequence: u64,
    pub forwarded: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Stage {
    Link,
    Job,
    Hold,
}
#[derive(Debug)]
struct Pending {
    previous: String,
    stage: Stage,
    deadline: f64,
    end: f64,
    detail: String,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Restart(u64);

#[derive(Debug)]
pub struct Supervisor {
    names: Vec<String>,
    gate: ActionGate,
    thresholds: Thresholds,
    report: Report,
    pending: Option<Pending>,
    generation: u64,
    startup_error: String,
    recovery: HeartbeatRecovery,
    manual: Manual,
    runner: crate::scripts::Runner,
    script: String,
    settings: crate::settings::Settings,
    hold: bool,
    epoch: u64,
}
impl Supervisor {
    /// # Errors
    /// Requires distinct configured names and valid timing thresholds.
    pub fn new(
        names: Vec<String>,
        limits: Limits,
        thresholds: Thresholds,
    ) -> Result<Self, &'static str> {
        if names.is_empty()
            || names
                .iter()
                .enumerate()
                .any(|(i, n)| n.is_empty() || names[..i].contains(n))
        {
            return Err("Invalid actuator roster");
        }
        if !thresholds.valid() {
            return Err("Invalid supervisor thresholds");
        }
        let mut gate = ActionGate::new(limits)?;
        gate.mode = Mode::Idle;
        Ok(Self {
            names,
            gate,
            thresholds,
            report: Report::default(),
            pending: None,
            generation: 0,
            startup_error: String::new(),
            recovery: HeartbeatRecovery::default(),
            manual: Manual::default(),
            runner: crate::scripts::Runner::default(),
            script: String::new(),
            settings: crate::settings::Settings::default(),
            hold: false,
            epoch: 0,
        })
    }
    #[must_use]
    pub const fn gate(&self) -> &ActionGate {
        &self.gate
    }
    #[must_use]
    pub fn startup_error(&self) -> &str {
        &self.startup_error
    }
    pub fn probe(&mut self, now: f64) -> u64 {
        self.gate.probe(now)
    }
    /// Mirror the probe sequence published by the Python owner in shadow mode.
    pub fn observe_probe(&mut self, id: u64, now: f64) {
        if id == 0 || id <= self.gate.probe_id {
            return;
        }
        self.gate.probe_id = id - 1;
        self.gate.probe(now);
    }
    #[must_use]
    pub fn session(&self) -> &str {
        &self.gate.peer.session
    }
    #[must_use]
    pub fn sequences(&self) -> (u64, u64) {
        (
            self.gate.peer.sequence,
            self.gate.sequence.unwrap_or_default(),
        )
    }
    #[must_use]
    pub fn report(&self, now: f64) -> Option<&Report> {
        fresh(
            self.gate.peer.heartbeat,
            now,
            self.gate.limits.heartbeat_age,
        )
        .then_some(&self.report)
    }
    pub fn heartbeat(&mut self, heartbeat: Heartbeat<'_>, now: f64) {
        let same = self.gate.peer.session == heartbeat.session;
        let newer = !same || heartbeat.sequence > self.gate.peer.sequence;
        self.gate.heartbeat(
            heartbeat.session,
            heartbeat.sequence,
            heartbeat.degraded,
            heartbeat.probe,
            now,
            heartbeat.reason,
        );
        if newer
            && self.gate.peer.session == heartbeat.session
            && self.gate.peer.sequence == heartbeat.sequence
            && heartbeat.sequence > 0
        {
            self.report = heartbeat.report;
        }
        self.promote_degraded();
    }
    fn promote_degraded(&mut self) {
        if self.gate.mode == Mode::Degraded {
            self.emergency(&self.gate.reason.clone());
        }
    }
    pub fn emergency(&mut self, reason: &str) {
        self.trip(reason, false);
    }
    fn trip(&mut self, reason: &str, hold: bool) {
        self.hold = hold && (self.gate.mode != Mode::Emergency || self.hold);
        self.epoch += 1;
        if self.pending.take().is_some() {
            reason.clone_into(&mut self.startup_error);
        }
        self.manual.cancel();
        self.retry_stop();
        self.recovery.start(reason);
        self.gate.emergency(reason);
    }
    pub fn retry_stop(&mut self) {
        if self.gate.mode == Mode::Shutdown {
            self.hold = false;
        }
        self.runner
            .start(crate::scripts::stop_plan(self.hold).configure(&self.settings));
        "emergency".clone_into(&mut self.script);
    }
    /// # Errors
    /// Rejects missing or invalid thresholds before creating any ROS endpoints.
    pub fn boot(
        names: Vec<String>,
        s: crate::settings::Settings,
        probe_seed: u64,
    ) -> Result<Self, &'static str> {
        let mut this = Self::new(
            names,
            Limits {
                action_age: s.action_age,
                heartbeat_age: s.heartbeat_age,
                max_rtt: s.max_rtt,
                max_jitter: s.max_jitter,
                freshness_window: s.freshness_latch_seconds,
            },
            Thresholds {
                health_period: s.health_period_seconds,
                max_temperature: s.max_temperature_c,
                body_timeout: s.body_timeout,
                position_tolerance: s.position_tolerance_degrees,
                velocity_tolerance: s.velocity_tolerance_degrees_s,
            },
        )?;
        this.gate.mode = Mode::Boot;
        this.gate.probe_id = probe_seed;
        this.manual.configure(&s);
        this.runner.start(crate::scripts::boot_plan().configure(&s));
        this.script = "boot".into();
        this.settings = s;
        Ok(this)
    }
    #[must_use]
    pub const fn epoch(&self) -> u64 {
        self.epoch
    }
    #[must_use]
    pub const fn holding_healthy(&self) -> bool {
        self.hold
    }
    #[must_use]
    pub const fn enabling(&self) -> bool {
        self.pending.is_some()
    }
    #[must_use]
    pub fn script_status(&self) -> (&str, u32, &str) {
        (
            &self.script,
            self.runner.index(),
            self.runner.error().unwrap_or_default(),
        )
    }
    #[must_use]
    pub fn link_metrics(&self) -> (Option<f64>, f64) {
        (
            self.gate.peer.echo.map(|(_, rtt)| rtt),
            self.gate.peer.jitter,
        )
    }
    /// # Errors
    /// Reports the first current hardware readiness fault.
    pub fn readiness(&self, now: f64, f: &Feedback) -> Result<(), Fault> {
        f.local(&self.names, now, self.thresholds, true)
    }
    /// Call only after the matching Foundation recovery has completed.
    pub fn recovered(&mut self) -> bool {
        if self.runner.restoring() || !self.gate.recover() {
            return false;
        }
        self.script.clear();
        self.hold = false;
        self.runner.cancel();
        self.report = Report::default();
        self.recovery = HeartbeatRecovery::default();
        true
    }
    pub fn recovery_due(
        &mut self,
        now: f64,
        f: &Feedback,
        service_ready_and_idle: bool,
        stable: f64,
    ) -> bool {
        let stopped = self.gate.mode == Mode::Emergency
            && service_ready_and_idle
            && f.local(&self.names, now, self.thresholds, false).is_ok()
            && f.body
                .values()
                .all(|a| a.state == 1 || (self.hold && a.state == 8 && a.ready));
        let link = stopped && self.gate.check(now, false);
        self.recovery.eligible(
            now,
            stable,
            stopped,
            link,
            f.body.values().any(crate::feedback::Axis::faulted),
        )
    }
    /// # Errors
    /// Rejects concurrent motion and hard local faults. Transient startup
    /// gaps may converge during the bounded link stage.
    pub fn enable(&mut self, now: f64, f: &Feedback) -> Result<(), String> {
        if self.manual.active() || self.runner.active() {
            return Err("Manual movement or script active; wait until complete".into());
        }
        if !matches!(self.gate.mode, Mode::Idle | Mode::Holding | Mode::Ready) {
            return Err("Policy enable requires idle, ready or holding mode".into());
        }
        if !now.is_finite() {
            return Err("Invalid monotonic time".into());
        }
        if let Some(e) = f
            .local(&self.names, now, self.thresholds, true)
            .err()
            .filter(|e| !e.transient())
        {
            return Err(e.status());
        }
        self.generation += 1;
        self.startup_error.clear();
        self.pending = Some(Pending {
            previous: self.gate.peer.session.clone(),
            stage: Stage::Link,
            deadline: now
                + self
                    .settings
                    .policy_link_timeout_seconds
                    .min(self.settings.policy_startup_timeout_seconds),
            end: now + self.settings.policy_startup_timeout_seconds,
            detail: String::new(),
        });
        self.gate.mode = Mode::Boot;
        self.gate.reason = "preparing policy enable; forwarding disabled".into();
        Ok(())
    }
    fn fail(&mut self, reason: String) {
        self.startup_error = reason;
        self.pending = None;
        self.gate.mode = Mode::Holding;
        self.gate.reason = "policy enable failed; forwarding closed, holding locally".into();
    }
    fn expired(&mut self, now: f64) -> bool {
        let Some(p) = &self.pending else { return false };
        if now < p.deadline {
            return false;
        }
        let waiting = match p.stage {
            Stage::Link => "link stage waiting for Orin link convergence",
            Stage::Job => "job stage waiting for Orin policy restart to be accepted",
            Stage::Hold => "hold stage waiting for fresh measured-pose action",
        };
        let detail = if p.detail.is_empty() {
            self.gate.last_rejection()
        } else {
            &p.detail
        };
        self.fail(format!("Policy enable timed out in {waiting}: {detail}"));
        true
    }
    /// Returns a single dispatch token. Completion must echo this token.
    pub fn tick(&mut self, now: f64, f: &Feedback, jobs_ready: bool) -> Option<Restart> {
        for name in self.manual.tick(now, f, self.thresholds) {
            eprintln!("Manual move timed out: {name}");
        }
        if self.expired(now) {
            return None;
        }
        if let Some(p) = &mut self.pending {
            if let Err(e) = f.local(&self.names, now, self.thresholds, true) {
                if p.stage == Stage::Link && e.transient() {
                    p.detail = e.status();
                } else {
                    self.fail(e.status());
                }
                return None;
            }
            if self.gate.peer.session != p.previous
                && fresh(
                    self.gate.peer.heartbeat,
                    now,
                    self.gate.limits.heartbeat_age,
                )
                && !self.report.ready
                && !matches!(
                    self.report.load_error.as_str(),
                    "" | "loading" | "waiting for provider contract"
                )
            {
                self.fail(self.report.load_error.clone());
                return None;
            }
            if p.stage != Stage::Link {
                return None;
            }
            p.detail = if !self.gate.check(now, false) {
                self.gate.last_rejection.clone()
            } else if !self.report.preflight {
                "waiting for Orin preflight to pass".into()
            } else if !jobs_ready {
                "waiting for Orin job service".into()
            } else {
                p.stage = Stage::Job;
                p.detail.clear();
                p.deadline = p.end.min(now + self.settings.policy_job_timeout_seconds);
                return Some(Restart(self.generation));
            };
        } else if matches!(self.gate.mode, Mode::Ready | Mode::Running | Mode::Holding) {
            if let Err(e) = f.local(&self.names, now, self.thresholds, true) {
                // The Python holding path checks homing feedback before readiness.
                let reason = if self.gate.mode == Mode::Holding && e == Fault::StaleBody {
                    "Homing requires fresh Foundation state".into()
                } else {
                    e.status()
                };
                self.trip(&reason, f.system(now, self.thresholds).is_ok());
            } else if self.gate.mode != Mode::Holding {
                self.gate.check(now, true);
                self.promote_degraded();
            }
        }
        None
    }
    pub fn reply(&mut self, token: Restart, now: f64, result: Result<(), String>) -> bool {
        if token.0 != self.generation
            || !self.pending.as_ref().is_some_and(|p| p.stage == Stage::Job)
            || self.expired(now)
        {
            return false;
        }
        if let Err(reason) = result {
            self.fail(reason);
            return true;
        }
        if let Some(p) = &mut self.pending {
            p.stage = Stage::Hold;
            p.deadline = p.end;
        }
        true
    }
    pub fn action<'a>(
        &mut self,
        a: &Action<'a>,
        startup_hold: bool,
        wall: f64,
        now: f64,
        f: &Feedback,
    ) -> Ack<'a> {
        Ack {
            session: a.session,
            sequence: a.sequence,
            forwarded: self.forward(a, startup_hold, wall, now, f),
        }
    }
    fn forward(&mut self, a: &Action<'_>, hold: bool, wall: f64, now: f64, f: &Feedback) -> bool {
        if self.expired(now) {
            return false;
        }
        if self.names.len() != a.names.len()
            || !self.names.iter().all(|n| a.names.contains(&n.as_str()))
        {
            if matches!(self.gate.mode, Mode::Running | Mode::Ready) {
                self.emergency("Policy actuator roster mismatch");
            }
            return false;
        }
        let activate = hold
            && self
                .pending
                .as_ref()
                .is_some_and(|p| p.stage == Stage::Hold && p.previous != a.session)
            && a.session == self.gate.peer.session
            && self.report.ready
            && self.report.verified;
        // Idle actions seed freshness but action() deliberately returns false.
        // A changed sequence proves this exact hold was accepted, even if two
        // callbacks share one clock sample.
        let previous = self.gate.sequence;
        let running = self.gate.action(a, wall, now);
        self.promote_degraded();
        if !running
            && (!activate
                || previous == self.gate.sequence
                || self.gate.sequence != Some(a.sequence))
        {
            return false;
        }
        if let Err(e) = f.local(&self.names, now, self.thresholds, true) {
            self.trip(&e.status(), f.system(now, self.thresholds).is_ok());
            return false;
        }
        if activate {
            for (&name, &value) in a.names.iter().zip(a.positions) {
                if !f.positions.get(name).is_some_and(|p| {
                    (p.degrees - value).abs() <= self.thresholds.position_tolerance
                }) {
                    self.fail(Fault::Hold(name.into()).status());
                    return false;
                }
            }
            if !self.gate.ready() || !self.gate.start(now) {
                self.fail(self.gate.reason.clone());
                return false;
            }
            self.pending = None;
        }
        true
    }
    /// Close the local gate before attempting any remote stop.
    pub fn stop_policy(&mut self) {
        if self.pending.is_some() {
            self.fail("Policy enable cancelled by operator stop".into());
        }
        if matches!(self.gate.mode, Mode::Running | Mode::Ready) {
            self.gate.mode = Mode::Holding;
            self.gate.reason = "policy stop requested; holding locally".into();
        }
    }
    /// # Errors
    /// Only running motion or an outstanding enable can be idled.
    pub fn idle(&mut self) -> Result<&'static str, &'static str> {
        if self.pending.is_some() {
            self.fail("Policy enable cancelled by operator idle".into());
            return Ok("pending policy enable cancelled; holding");
        }
        if self.gate.mode != Mode::Running {
            return Err("Idle requires running; emergency or shutdown disarms");
        }
        self.gate.mode = Mode::Ready;
        Ok("ready; holding last target")
    }
    /// # Errors
    /// Only shutdown may preempt a running script. Emergency has a dedicated API.
    pub fn script(&mut self, name: &str, now: f64, f: &Feedback) -> Result<(), String> {
        if self.pending.is_some() {
            return Err("Policy enable is in progress".into());
        }
        if self.manual.active() && name != "shutdown" {
            return Err("Manual movement active; wait until settled".into());
        }
        if name == "emergency" {
            return Err("Unknown script; emergency uses its dedicated service".into());
        }
        if name == "startup" && self.gate.mode != Mode::Idle {
            return Err("Startup requires idle mode".into());
        }
        let names: Vec<_> = self.names.iter().map(String::as_str).collect();
        let steps = crate::scripts::plan(name, &names)?;
        if name == "home_robot" || name.starts_with("zero_") {
            f.local(
                &self.names,
                now,
                self.thresholds,
                name.starts_with("zero_") && name != "zero_all",
            )
            .map_err(|e| e.status())?;
        }
        if name == "shutdown" {
            self.gate.mode = Mode::Shutdown;
            self.gate.reason = "shutdown requested".into();
            self.manual.cancel();
        } else {
            if self.runner.active()
                || !matches!(self.gate.mode, Mode::Idle | Mode::Holding | Mode::Ready)
            {
                return Err(
                    "Scripts require idle, ready or holding mode and no active script".into(),
                );
            }
            self.gate.mode = Mode::Boot;
        }
        self.runner.start(steps.configure(&self.settings));
        name.clone_into(&mut self.script);
        Ok(())
    }
    /// Record short calibration and homing transitions between control ticks.
    pub fn observe_body(&mut self, now: f64, f: &Feedback) {
        self.runner.observe(now, f, self.thresholds);
    }
    /// Poll once per tick. Service completions must echo the dispatch ID.
    pub fn script_tick(&mut self, now: f64, f: &Feedback) -> Option<crate::scripts::Dispatch> {
        use crate::scripts::Operation;
        let local_script = !matches!(
            self.script.as_str(),
            "" | "boot" | "emergency" | "shutdown" | "startup" | "restart_policy"
        );
        if let Some(reason) = (local_script || (self.gate.mode == Mode::Emergency && self.hold))
            .then(|| f.system(now, self.thresholds).err())
            .flatten()
        {
            self.emergency(&reason.status());
        }
        if self.script.is_empty() {
            return None;
        }
        if let Some(e) = matches!(self.script.as_str(), "home_robot" | "zero_all")
            .then(|| f.local(&self.names, now, self.thresholds, false).err())
            .flatten()
        {
            self.trip(&e.status(), f.system(now, self.thresholds).is_ok());
        }
        self.runner.observe(now, f, self.thresholds);
        let dispatch = self.runner.tick(now);
        let report = fresh(
            self.gate.peer.heartbeat,
            now,
            self.gate.limits.heartbeat_age,
        )
        .then_some(&self.report);
        if self
            .runner
            .wait(now, f, self.thresholds, &self.names, report, &mut self.gate)
        {
            return None;
        }
        if let Some(d) = dispatch.as_ref().filter(|d| {
            matches!(
                d.step.op,
                Operation::State(_) | Operation::Position { .. } | Operation::Cap { .. }
            )
        }) {
            let blocked =
                if d.step.op == Operation::State(8) && f.body.values().any(|a| a.state == 11) {
                    Some("Cannot arm while an actuator is homing or feedback is stale".into())
                } else {
                    f.system(now, self.thresholds).err().map(|e| e.status())
                };
            if let Some(reason) = blocked {
                self.runner.complete(d.id, now, Err(reason));
                return None;
            }
        }
        if self.runner.active() {
            return dispatch;
        }
        let name = std::mem::take(&mut self.script);
        if let Some(e) = self.runner.error().map(str::to_owned) {
            if self.gate.mode != Mode::Emergency {
                self.emergency(&e);
            }
        } else if name == "boot" {
            self.gate.mode = Mode::Idle;
        } else if name == "shutdown" {
            self.gate.reason = "shutdown complete".into();
        } else if name != "emergency" {
            if let Err(e) = f.local(&self.names, now, self.thresholds, true) {
                self.trip(&e.status(), f.system(now, self.thresholds).is_ok());
            } else if matches!(name.as_str(), "startup" | "restart_policy") {
                if self.gate.check(now, true) {
                    self.gate.mode = Mode::Ready;
                } else {
                    self.emergency(&self.gate.reason.clone());
                }
            } else {
                self.gate.mode = Mode::Holding;
                self.gate.reason =
                    format!("{name} complete; local hold, policy forwarding disabled");
            }
        }
        None
    }
    /// Retry service discovery without extending the original deadline.
    pub fn defer_dispatch(&mut self, id: u64) {
        self.runner.defer(id);
    }
    pub fn script_reply(&mut self, id: u64, now: f64, result: Result<(), String>) -> bool {
        self.runner.complete(id, now, result)
    }
    /// # Errors
    /// Refuses unconfigured axes and commands while the gate is closed.
    pub fn manual(
        &mut self,
        request: &crate::manual::Request<'_>,
        now: f64,
        available: bool,
        f: &Feedback,
    ) -> Result<(), String> {
        self.manual.record(request)?;
        if self.runner.active()
            || !matches!(self.gate.mode, Mode::Idle | Mode::Holding | Mode::Ready)
        {
            return Err("manual control unavailable during policy or script".into());
        }
        f.system(now, self.thresholds).map_err(|e| e.status())?;
        if !self.names.iter().any(|n| n == request.axis) {
            return Err("actuator feedback unavailable".into());
        }
        self.manual
            .accept(request, now, available, f, self.thresholds)
    }
    pub fn manual_limits(
        &mut self,
        now: f64,
        limits: std::collections::BTreeMap<String, (f64, f64)>,
    ) {
        if limits.len() == self.names.len()
            && self.names.iter().all(|name| {
                limits
                    .get(name)
                    .is_some_and(|(lo, hi)| lo.is_finite() && hi.is_finite() && lo < hi)
            })
        {
            self.manual.limits(now, limits);
        } else {
            self.manual.limits(now, std::collections::BTreeMap::new());
        }
    }
    /// # Errors
    /// Invalid live parameter updates leave the previous value intact.
    pub fn set_drag_timeout(&mut self, value: f64) -> Result<(), &'static str> {
        self.manual.set_drag_timeout(value)
    }
}

#[derive(Debug)]
pub struct Heartbeat<'a> {
    pub session: &'a str,
    pub sequence: u64,
    pub probe: u64,
    pub degraded: bool,
    pub reason: &'a str,
    pub report: Report,
}

/// Dispatch without waiting for capacity on the 50 Hz control thread.
/// A missing worker must close the pending enable immediately.
pub fn dispatch_restart(
    supervisor: &mut Supervisor,
    token: Restart,
    now: f64,
    sender: &std::sync::mpsc::SyncSender<Restart>,
) -> bool {
    if token.0 != supervisor.generation
        || !supervisor
            .pending
            .as_ref()
            .is_some_and(|p| p.stage == Stage::Job)
        || supervisor.expired(now)
    {
        return false;
    }
    let message = match sender.try_send(token) {
        Ok(()) => return true,
        Err(std::sync::mpsc::TrySendError::Full(_)) => "Orin policy restart queue full",
        Err(std::sync::mpsc::TrySendError::Disconnected(_)) => "Orin job service unavailable",
    };
    supervisor.reply(token, now, Err(message.into()));
    false
}
