//! Built-in maintenance plans and nonblocking, generation-bound dispatch.
//! The caller must enforce service availability and motion interlocks before
//! executing a dispatch. A wait may only complete on fresh feedback.
use crate::feedback::{Feedback, Thresholds, fresh};
use std::collections::{BTreeSet, VecDeque};

const LEGS: &[&str] = &["flk", "frk", "blk", "brk", "flf", "frf", "blf", "brf"];
const ABD: &[&str] = &["fla", "fra", "bla", "bra"];
#[derive(Clone, Debug, PartialEq)]
pub enum Operation {
    Motor(&'static str),
    State(u8),
    WaitState(u8),
    Cycle(u8),
    Ready,
    Clear,
    FaultStop,
    Position { degrees: f64, armed: bool },
    Settled(f64),
    Cap { speed: f64, acceleration: f64 },
    Restore,
    Delay,
    Prompt(String),
    Job(&'static str),
    Health,
    Stopped,
    Preflight,
    PolicyReady,
    Link,
}
#[derive(Clone, Debug, PartialEq)]
pub struct Step {
    pub op: Operation,
    pub axes: Vec<String>,
    pub timeout: f64,
}
#[derive(Debug, Default)]
pub struct Plan(Vec<Step>);
impl Plan {
    #[must_use]
    pub fn steps(&self) -> &[Step] {
        &self.0
    }
    fn push(&mut self, op: Operation, axes: &[&str], timeout: f64) {
        self.0.push(Step {
            op,
            axes: axes.iter().map(|s| (*s).to_owned()).collect(),
            timeout,
        });
    }
    pub(crate) fn configure(mut self, s: &crate::settings::Settings) -> Self {
        for step in &mut self.0 {
            step.timeout = match &mut step.op {
                Operation::WaitState(1) if !step.axes.is_empty() => s.homing_timeout_seconds,
                Operation::WaitState(_) => s.state_transition_timeout_seconds,
                Operation::Ready if step.timeout > 3. => s.zero_ready_timeout_seconds,
                Operation::Ready => s.arm_timeout_seconds,
                Operation::Clear => s.clear_errors_timeout_seconds,
                Operation::Cycle(3) => s.calibration_timeout_seconds,
                Operation::Cycle(_) => s.homing_timeout_seconds,
                Operation::Prompt(_) => s.operator_timeout_seconds,
                Operation::Job("start" | "restart") => s.job_restart_timeout_seconds,
                Operation::Job("stop") | Operation::Stopped => s.policy_stop_timeout_seconds,
                Operation::Health => s.health_wait_timeout_seconds,
                Operation::Link | Operation::PolicyReady | Operation::Preflight => {
                    s.policy_startup_timeout_seconds
                }
                Operation::Cap {
                    speed,
                    acceleration,
                } => {
                    *speed = s.calibration_speed_cap_motor_turns_s;
                    *acceleration = s.calibration_accel_cap_motor_turns_s2;
                    s.script_step_timeout_seconds
                }
                Operation::Position { degrees, .. } => {
                    if *degrees != 0. {
                        *degrees = s.front_flexion_clearance_degrees;
                    }
                    s.script_step_timeout_seconds
                }
                Operation::Settled(degrees) => {
                    if *degrees != 0. {
                        *degrees = s.front_flexion_clearance_degrees;
                    }
                    s.position_move_timeout_seconds
                }
                Operation::Delay => s.homing_delay_seconds,
                _ => s.script_step_timeout_seconds,
            }
        }
        self
    }
    fn idle(&mut self) {
        self.push(Operation::Motor("idle"), &[], 3.);
        self.push(Operation::WaitState(1), &[], 3.);
    }
    fn clear(&mut self) {
        self.push(Operation::Motor("clear_errors"), &[], 3.);
        self.push(Operation::Clear, &[], 3.);
    }
    fn arm(&mut self, axes: &[&str]) {
        for &a in axes {
            self.push(Operation::State(8), &[a], 3.);
            self.push(Operation::Ready, &[a], 3.);
        }
    }
    fn individual(&mut self, axes: &[&str], state: u8, prompt: bool) {
        for &a in axes {
            if prompt {
                self.push(Operation::Prompt(format!("Support the robot and check clearance for {a}. Confirm to request controller state {state}; this can move the motor.")),&[],120.);
            }
            self.push(Operation::State(state), &[a], 3.);
            self.push(Operation::WaitState(state), &[a], 3.);
            self.push(Operation::WaitState(1), &[a], 30.);
        }
    }
    fn move_to(&mut self, axes: &[&str], degrees: f64) {
        self.push(
            Operation::Position {
                degrees,
                armed: false,
            },
            axes,
            3.,
        );
        self.push(Operation::Settled(degrees), axes, 15.);
    }
    fn home_group(&mut self, axes: &[&str]) {
        self.push(Operation::State(11), axes, 3.);
        self.push(Operation::Cycle(11), axes, 30.);
        self.arm(axes);
    }
    fn robot(&mut self, axes: &[&str], calibrate: bool) -> Result<(), &'static str> {
        if axes.len() != 12 || !LEGS.iter().chain(ABD).all(|n| axes.contains(n)) {
            return Err(if calibrate {
                "Robot calibration requires the complete standard 12-actuator roster"
            } else {
                "home_robot requires the complete standard 12-actuator roster"
            });
        }
        if calibrate {
            self.push(
                Operation::Cap {
                    speed: 10.,
                    acceleration: 20.,
                },
                axes,
                3.,
            );
        }
        self.idle();
        if calibrate {
            self.clear();
            self.push(Operation::State(3), axes, 3.);
            self.push(Operation::Cycle(3), axes, 60.);
            self.arm(ABD);
        }
        self.home_group(LEGS);
        if calibrate {
            self.home_group(&ABD[2..]);
        } else {
            self.push(Operation::Delay, &[], 15.);
        }
        self.move_to(&["flf", "frf"], 30.);
        if calibrate {
            self.home_group(&ABD[..2]);
            self.move_to(axes, 0.);
            self.push(Operation::Restore, axes, 3.);
        } else {
            self.push(Operation::Delay, &[], 15.);
            self.push(Operation::Prompt("Confirm that the front legs are clear before abduction/adduction homing. Confirming allows the motors to move.".into()),&[],120.);
            self.push(Operation::Delay, &[], 15.);
            for &axis in ABD {
                self.individual(&[axis], 11, false);
                self.arm(&[axis]);
            }
            self.push(Operation::Delay, &[], 15.);
        }
        Ok(())
    }
}

/// Build the Python built-ins with the default operational settings.
/// # Errors
/// Refuses unknown scripts and incomplete or ambiguous rosters.
pub fn plan(name: &str, axes: &[&str]) -> Result<Plan, &'static str> {
    if axes.is_empty()
        || axes
            .iter()
            .enumerate()
            .any(|(i, n)| n.is_empty() || axes[..i].contains(n))
    {
        return Err("Invalid actuator roster");
    }
    let mut p = Plan::default();
    match name {
        "emergency" => return Ok(emergency_plan()),
        "shutdown" => {
            p.idle();
            p.push(Operation::Job("stop"), &[], 8.);
            p.push(Operation::Stopped, &[], 8.);
        }
        "startup" | "restart_policy" => {
            p.push(Operation::Health, &[], 5.);
            if name == "startup" {
                p.push(Operation::Stopped, &[], 8.);
            }
            p.push(Operation::Preflight, &[], 120.);
            if name == "restart_policy" {
                p.idle();
            }
            p.idle();
            p.clear();
            if name == "startup" {
                p.individual(axes, 4, false);
            }
            p.arm(axes);
            if name == "startup" {
                p.push(Operation::Job("start"), &[], 8.);
            } else {
                p.push(Operation::Job("restart"), &[], 8.);
            }
            p.push(Operation::PolicyReady, &[], 120.);
            p.push(Operation::Link, &[], 120.);
        }
        "home" | "sample_home" | "sample_calibrate" | "clear_errors" => {
            if name == "clear_errors" {
                p.push(Operation::Job("stop"), &[], 8.);
                p.push(Operation::Stopped, &[], 8.);
            }
            p.idle();
            p.clear();
            if name != "clear_errors" {
                p.individual(
                    axes,
                    if name == "sample_calibrate" { 4 } else { 11 },
                    name.starts_with("sample_"),
                );
            }
            p.arm(axes);
            if name == "clear_errors" {
                p.push(Operation::Job("clear_errors"), &[], 3.);
            }
        }
        "home_robot" | "calibrate" | "full_calibrate" => p.robot(axes, name != "home_robot")?,
        "zero_all" => {
            p.push(
                Operation::Position {
                    degrees: 0.,
                    armed: false,
                },
                axes,
                3.,
            );
            p.push(Operation::Ready, axes, 5.);
            p.push(Operation::Settled(0.), axes, 15.);
        }
        _ => {
            let selected = name
                .strip_prefix("zero_")
                .filter(|a| axes.contains(a) && (LEGS.contains(a) || ABD.contains(a)))
                .ok_or("Unknown script; emergency uses its dedicated service")?;
            p.push(Operation::Ready, axes, 5.);
            p.push(
                Operation::Position {
                    degrees: 0.,
                    armed: true,
                },
                &[selected],
                3.,
            );
            p.push(Operation::Settled(0.), &[selected], 15.);
        }
    }
    Ok(p)
}

#[derive(Clone, Debug, PartialEq)]
pub struct Dispatch {
    pub id: u64,
    pub step: Step,
}
#[derive(Debug, Default)]
pub struct Runner {
    queue: VecDeque<Step>,
    id: u64,
    index: u32,
    deferred: bool,
    deadline: Option<f64>,
    error: Option<String>,
    started: BTreeSet<String>,
}
impl Runner {
    pub(crate) fn restoring(&self) -> bool {
        self.queue.iter().any(|s| s.op == Operation::Restore)
    }
    pub(crate) fn cancel(&mut self) {
        self.queue.clear();
        self.deadline = None;
        self.started.clear();
        self.error = None;
    }
    #[must_use]
    pub const fn index(&self) -> u32 {
        self.index
    }
    pub fn start(&mut self, plan: Plan) {
        self.index = 0;
        self.deferred = false;
        let carried = self
            .queue
            .drain(..)
            .filter(|s| s.op == Operation::Restore)
            .collect::<Vec<_>>();
        self.queue = plan.0.into();
        let own = self
            .queue
            .back()
            .is_some_and(|s| s.op == Operation::Restore)
            .then(|| self.queue.pop_back())
            .flatten();
        self.queue.extend(carried);
        self.queue.extend(own);
        self.error = None;
        self.deadline = None;
        self.started.clear();
    }
    #[must_use]
    pub fn active(&self) -> bool {
        !self.queue.is_empty()
    }
    #[must_use]
    pub fn error(&self) -> Option<&str> {
        if self.active() {
            None
        } else {
            self.error.as_deref()
        }
    }
    pub(crate) fn defer(&mut self, id: u64) {
        if id == self.id && self.deadline.is_some() {
            self.deferred = true;
        }
    }
    pub fn tick(&mut self, now: f64) -> Option<Dispatch> {
        let step = self.queue.front()?;
        if let Some(end) = self.deadline {
            if now >= end {
                if step.op == Operation::Delay {
                    self.advance();
                } else {
                    self.fail(format!("Script step timed out: {}", step.op.label()));
                }
            } else if std::mem::take(&mut self.deferred) {
                return Some(Dispatch {
                    id: self.id,
                    step: step.clone(),
                });
            }
            return None;
        }
        self.deferred = false;
        if matches!(step.op, Operation::State(_)) {
            self.started.clear();
        }
        self.deadline = Some(now + step.timeout);
        self.id += 1;
        if step.op == Operation::Delay {
            return None;
        }
        Some(Dispatch {
            id: self.id,
            step: step.clone(),
        })
    }
    fn advance(&mut self) {
        self.queue.pop_front();
        self.index = self.index.saturating_add(1);
        self.deadline = None;
    }
    fn fail(&mut self, reason: String) {
        let cleanup = self
            .queue
            .front()
            .is_some_and(|s| s.op == Operation::Restore);
        self.deadline = None;
        self.error = Some(if let Some(original) = self.error.take() {
            format!("{original}; cleanup failed: {reason}")
        } else {
            reason
        });
        self.queue
            .retain(|s| !cleanup && s.op == Operation::Restore);
    }
    /// Consume one matching completion. Preempted or duplicated callbacks are ignored.
    pub fn complete(&mut self, id: u64, now: f64, result: Result<(), String>) -> bool {
        if self.id != id
            || !self.deadline.is_some_and(|end| now < end)
            || self.queue.front().is_none_or(|s| {
                matches!(
                    s.op,
                    Operation::Delay
                        | Operation::Cycle(_)
                        | Operation::Settled(_)
                        | Operation::WaitState(_)
                        | Operation::Clear
                        | Operation::FaultStop
                        | Operation::Ready
                        | Operation::Health
                        | Operation::Stopped
                        | Operation::Preflight
                        | Operation::PolicyReady
                        | Operation::Link
                )
            })
        {
            return false;
        }
        if let Err(e) = result {
            self.fail(e);
        } else {
            self.advance();
        }
        true
    }
    /// Resolve waits inside the supervisor so a service reply cannot be
    /// mistaken for fresh motor feedback.
    pub(crate) fn wait(
        &mut self,
        now: f64,
        f: &Feedback,
        t: Thresholds,
        names: &[String],
        report: Option<&crate::policy::Report>,
        gate: &mut crate::ActionGate,
    ) -> bool {
        let Some(step) = self.queue.front() else {
            return false;
        };
        let selected = if step.axes.is_empty() {
            names
        } else {
            &step.axes
        };
        let body_ok = |predicate: fn(&crate::feedback::Axis) -> bool| {
            fresh(f.body_at, now, t.body_timeout)
                && !selected.is_empty()
                && selected
                    .iter()
                    .all(|n| f.body.get(n).is_some_and(predicate))
        };
        let done = match step.op {
            Operation::WaitState(state) => {
                fresh(f.body_at, now, t.body_timeout)
                    && !selected.is_empty()
                    && selected.iter().all(|n| {
                        f.body
                            .get(n)
                            .is_some_and(|a| a.heartbeat && a.state == state)
                    })
            }
            Operation::FaultStop => {
                body_ok(|a| a.heartbeat && (a.state == 1 || (a.state == 8 && a.ready)))
            }
            Operation::Clear => body_ok(|a| a.heartbeat && a.errors[0].0 == 0),
            Operation::Ready => body_ok(|a| a.heartbeat && a.state == 8 && a.ready && !a.faulted()),
            Operation::Health => matches!(
                f.system(now, t),
                Ok(()) | Err(crate::feedback::Fault::StaleBody)
            ),
            Operation::Stopped => {
                report.is_some_and(|r| r.process == crate::policy::Process::Absent)
            }
            Operation::Preflight => report.is_some_and(|r| r.preflight),
            Operation::PolicyReady => report
                .is_some_and(|r| r.preflight && r.ready && r.verified && r.bundle_id.len() == 64),
            Operation::Link => gate.check(now, true),
            Operation::Cycle(_) | Operation::Settled(_) => return true,
            _ => return false,
        };
        if done && self.deadline.is_some_and(|end| now < end) {
            self.advance();
        }
        true
    }
    /// Observe active states even while the service reply is outstanding.
    pub fn observe(&mut self, now: f64, f: &Feedback, t: Thresholds) {
        let Some(step) = self.queue.front() else {
            return;
        };
        if !self.deadline.is_some_and(|end| now < end) {
            return;
        }
        if let Operation::Settled(goal) = step.op {
            if fresh(f.positions_at, now, t.body_timeout)
                && step.axes.iter().all(|a| {
                    f.positions.get(a).is_some_and(|p| {
                        p.settled(goal, t.position_tolerance, t.velocity_tolerance)
                    })
                })
            {
                self.advance();
            }
            return;
        }
        let (Operation::Cycle(state) | Operation::State(state)) = step.op else {
            return;
        };
        if !fresh(f.body_at, now, t.body_timeout) {
            return;
        }
        let mut idle = true;
        for name in &step.axes {
            let Some(a) = f.body.get(name) else {
                self.fail("Foundation requires the complete actuator state roster".into());
                return;
            };
            if let Err(e) = a.check(name) {
                self.fail(e.status());
                return;
            }
            if a.state == state || (state == 3 && matches!(a.state, 4 | 6 | 7 | 12 | 13)) {
                self.started.insert(name.clone());
            }
            idle &= a.state == 1;
        }
        if matches!(step.op, Operation::Cycle(_))
            && idle
            && step.axes.iter().all(|a| self.started.contains(a))
        {
            self.started.clear();
            self.advance();
        }
    }
}
impl Operation {
    fn label(&self) -> String {
        match self {
            Self::Motor(op) => format!("motor {op}"),
            Self::Job(op) => format!("job_{op} policy"),
            Self::State(_) => "motor state".into(),
            Self::WaitState(_) => "wait_state ".into(),
            Self::Cycle(_) => "wait_cycle ".into(),
            Self::Ready => "wait_ready ".into(),
            Self::FaultStop => "wait_fault_stop ".into(),
            Self::Clear => "wait_clear ".into(),
            Self::Position { armed: true, .. } => "position_armed ".into(),
            Self::Position { .. } => "position ".into(),
            Self::Settled(_) => "wait_position ".into(),
            Self::Cap { .. } => "motor trajectory_cap".into(),
            Self::Restore => "motor trajectory_default".into(),
            Self::Delay => "delay ".into(),
            Self::Prompt(text) => format!("wait_operator {text}"),
            Self::Health => "wait_health ".into(),
            Self::Stopped => "wait_policy_stopped ".into(),
            Self::Preflight => "wait_preflight ".into(),
            Self::PolicyReady => "wait_policy_ready ".into(),
            Self::Link => "wait_link ".into(),
        }
    }
}

pub(crate) fn emergency_plan() -> Plan {
    let mut p = Plan::default();
    p.push(Operation::Motor("emergency"), &[], 3.);
    p.push(Operation::WaitState(1), &[], 3.);
    p
}

pub(crate) fn stop_plan(hold: bool) -> Plan {
    if !hold {
        return emergency_plan();
    }
    let mut p = Plan::default();
    p.push(Operation::Motor("fault_stop"), &[], 3.);
    p.push(Operation::FaultStop, &[], 3.);
    p
}
pub(crate) fn boot_plan() -> Plan {
    let mut p = Plan::default();
    p.idle();
    p
}
#[must_use]
pub fn registry() -> Vec<String> {
    let mut names: Vec<_> = [
        "startup",
        "shutdown",
        "restart_policy",
        "home",
        "calibrate",
        "full_calibrate",
        "clear_errors",
        "sample_home",
        "sample_calibrate",
        "home_robot",
        "zero_all",
    ]
    .into_iter()
    .map(String::from)
    .collect();
    names.extend(LEGS.iter().chain(ABD).map(|axis| format!("zero_{axis}")));
    names.sort();
    names
}
