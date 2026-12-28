use super::*;
use pi_supervisor::adapter::{deliver, readiness_reason};
pub enum Job {
    Enable(Restart),
    Script(u64),
}
pub enum Reply {
    Job(Job, Result<(), String>),
    Motor(u64, Result<(), String>),
    Recover(u64, bool, Result<(), String>),
    Reboot(u64, RebootControllers_Response),
}
pub struct Recovery {
    epoch: u64,
    end: f64,
    clear: Option<f64>,
}
pub struct Reboot {
    id: u64,
    end: f64,
    done: oneshot::Sender<RebootControllers_Response>,
    result: Option<RebootControllers_Response>,
}
impl Ports {
    pub fn job(&self, operation: &str, job: Job) -> Result<(), String> {
        let tx = self.tx.clone();
        self.jobs
            .call_then(
                SupervisorJob_Request {
                    name: "policy".into(),
                    start: operation == "start",
                    operation: operation.into(),
                },
                move |r: SupervisorJob_Response| {
                    deliver(
                        &tx,
                        Reply::Job(job, if r.success { Ok(()) } else { Err(r.message) }),
                        |e| eprintln!("Orin job: {e}"),
                    );
                },
            )
            .map(drop)
            .map_err(|e| e.to_string())
    }
    pub fn stop(&self) -> bool {
        self.jobs.service_is_ready().unwrap_or(false)
            && self
                .jobs
                .call_then(
                    SupervisorJob_Request {
                        name: "policy".into(),
                        ..Default::default()
                    },
                    |_: SupervisorJob_Response| {},
                )
                .is_ok()
    }
    fn motor(
        &self,
        r: MotorCommand_Request,
        id: u64,
        recovery: Option<bool>,
    ) -> Result<(), String> {
        let tx = self.tx.clone();
        self.motor
            .call_then(r, move |reply: MotorCommand_Response| {
                let result = if reply.success {
                    Ok(())
                } else {
                    Err(reply.message)
                };
                deliver(
                    &tx,
                    match recovery {
                        Some(clear) => Reply::Recover(id, clear, result),
                        None => Reply::Motor(id, result),
                    },
                    |e| eprintln!("motor request {id}: {e}"),
                );
            })
            .map(drop)
            .map_err(|e| e.to_string())
    }
}
impl State {
    fn stopped(&self, t: f64) -> bool {
        self.f
            .body_at
            .is_some_and(|at| (0.0..=self.cfg.s.body_timeout).contains(&(t - at)))
            && self.f.body.len() == self.cfg.names.len()
            && self.f.body.values().all(|a| {
                a.heartbeat
                    && (a.state == 1
                        || (self.core.holding_healthy() && a.state == 8 && a.ready && !a.faulted()))
            })
    }
    fn missing(&self, t: f64) -> Vec<u8> {
        let fresh = self
            .f
            .body_at
            .is_some_and(|at| (0.0..=self.cfg.s.body_timeout).contains(&(t - at)));
        let mut missing: Vec<_> = self
            .cfg
            .ids
            .iter()
            .copied()
            .filter(|id| {
                !fresh
                    || !self
                        .seen
                        .get(id)
                        .is_some_and(|at| *at > self.since.get(id).copied().unwrap_or(-1.))
            })
            .collect();
        missing.sort_unstable();
        missing
    }
    pub fn begin_reboot(
        &mut self,
        p: &Ports,
        m: RebootControllers_Request,
        done: oneshot::Sender<RebootControllers_Response>,
    ) {
        let idle = self.core.gate().mode() == Mode::Idle
            && self.stopped(now())
            && self.core.script_status().0.is_empty();
        let operator = self.core.gate().mode() == Mode::Emergency
            && self.core.gate().reason() == "operator emergency";
        let error = if m.all_controllers != m.actuator_names.is_empty()
            || !m.actuator_names.iter().all(|n| self.cfg.names.contains(n))
        {
            Some("Select known actuator names or all_controllers")
        } else if !(idle || operator) || self.reboot.is_some() || self.recovery.is_some() {
            Some("Requires disarmed or operator emergency with no recovery or reboot in progress")
        } else if !p.reboot.service_is_ready().unwrap_or(false) {
            Some("Invalid reconnect timeout or Foundation unavailable")
        } else {
            None
        };
        if let Some(e) = error {
            let _ = done.send(RebootControllers_Response {
                message: e.into(),
                ..Default::default()
            });
            return;
        }
        if idle {
            self.core.emergency("operator emergency");
        }
        self.request += 1;
        let id = self.request;
        let tx = p.tx.clone();
        match p
            .reboot
            .call_then(m, move |result: RebootControllers_Response| {
                deliver(&tx, Reply::Reboot(id, result), |e| {
                    eprintln!("reboot request {id}: {e}")
                });
            }) {
            Ok(_) => {
                self.reboot = Some(Reboot {
                    id,
                    end: now() + self.cfg.s.controller_reconnect_timeout,
                    done,
                    result: None,
                })
            }
            Err(e) => {
                let _ = done.send(RebootControllers_Response {
                    message: e.to_string(),
                    ..Default::default()
                });
            }
        }
    }
    fn poll_reboot(&mut self, t: f64) {
        let Some(mut pending) = self.reboot.take() else {
            return;
        };
        let missing = self.missing(t);
        if let Some(r) = &mut pending.result {
            r.reconnected_boards = r
                .sent_boards
                .iter()
                .copied()
                .filter(|b| {
                    !self
                        .cfg
                        .boards
                        .iter()
                        .zip(&self.cfg.ids)
                        .any(|(board, id)| board == b && missing.contains(id))
                })
                .collect();
            if r.sent_boards.len() == r.reconnected_boards.len() {
                r.message.push_str("; heartbeat monitoring complete");
                let _ = pending.done.send(pending.result.unwrap_or_default());
                return;
            }
        }
        if t >= pending.end {
            let _ = pending.done.send(RebootControllers_Response {
                success: false,
                message: "Timed out waiting for Foundation or controller heartbeats".into(),
                ..pending.result.unwrap_or_default()
            });
        } else {
            self.reboot = Some(pending);
        }
    }
    pub fn recover(&mut self, p: &Ports, automatic: bool) -> Trigger_Response {
        if self.core.gate().mode() != Mode::Emergency
            || !self.core.script_status().0.is_empty()
            || self.reboot.is_some()
            || self.recovery.is_some()
            || !self.stopped(now())
        {
            return trigger(
                false,
                "Recovery requires confirmed stopped axes and no pending recovery",
            );
        }
        if !p.motor.service_is_ready().unwrap_or(false) {
            return trigger(false, "Foundation motor service unavailable");
        }
        let epoch = self.core.epoch();
        let req = if automatic {
            MotorCommand_Request {
                operation: "recover".into(),
                ..Default::default()
            }
        } else {
            MotorCommand_Request {
                operation: "clear_errors".into(),
                actuator_names: self.cfg.names.clone(),
                ..Default::default()
            }
        };
        if let Err(e) = p.motor(req, epoch, Some(!automatic)) {
            return trigger(false, e);
        }
        self.recovery = Some(Recovery {
            epoch,
            end: now() + self.cfg.s.recovery_timeout_seconds,
            clear: None,
        });
        trigger(
            true,
            "recovery requested; clearing all motor errors; wait for idle status",
        )
    }
    pub fn receive(&mut self, r: Reply) {
        let t = now();
        match r {
            Reply::Job(Job::Enable(token), result) => {
                self.core.reply(token, t, result);
            }
            Reply::Motor(id, result) | Reply::Job(Job::Script(id), result) => {
                self.core.script_reply(id, t, result);
            }
            Reply::Recover(epoch, clear, result) => {
                if epoch != self.core.epoch()
                    || !self
                        .recovery
                        .as_ref()
                        .is_some_and(|r| r.epoch == epoch && t < r.end)
                {
                    return;
                }
                if let Err(e) = result {
                    self.core.emergency(&e);
                    self.recovery = None;
                } else if clear {
                    if let Some(r) = &mut self.recovery {
                        r.clear = Some(t);
                    }
                } else {
                    if !self.stopped(t)
                        || self.f.body.values().any(Axis::faulted)
                        || !self.core.recovered()
                    {
                        self.core
                            .emergency("Recovery lost stopped, fault-free feedback");
                    }
                    self.recovery = None;
                }
            }
            Reply::Reboot(id, result) => {
                if let Some(pending) = self.reboot.as_mut().filter(|r| r.id == id && t < r.end) {
                    for (axis, board) in self.cfg.ids.iter().zip(&self.cfg.boards) {
                        if result.sent_boards.contains(board) {
                            self.since.insert(*axis, t);
                        }
                    }
                    pending.result = Some(result);
                }
            }
        }
    }
    pub fn resolve(&mut self, p: &Ports) {
        if self.core.enabling() {
            return;
        }
        if let Some(tx) = self.run.take() {
            let success = self.core.gate().mode() == Mode::Running;
            if !success {
                p.stop();
            }
            let _ = tx.send(trigger(
                success,
                if success {
                    "running from measured hardware pose"
                } else {
                    self.core.startup_error()
                },
            ));
        }
    }
    fn dispatch(&mut self, d: Dispatch, p: &Ports, t: f64) -> Result<(), String> {
        let id = d.id;
        let ready = match d.step.op {
            Operation::Job(_) => p.jobs.service_is_ready().unwrap_or(false),
            Operation::Position { armed, .. } => if armed { &p.output } else { &p.moves }
                .get_subscription_count()
                .is_ok_and(|n| n > 0),
            Operation::Prompt(_) => true,
            _ => p.motor.service_is_ready().unwrap_or(false),
        };
        if !ready {
            self.core.defer_dispatch(id);
            return Ok(());
        }
        let axes = d.step.axes;
        let mut req = MotorCommand_Request {
            actuator_names: axes,
            ..Default::default()
        };
        let op = match d.step.op {
            Operation::State(state) => {
                req.state = state;
                "state"
            }
            Operation::Motor(op) => op,
            Operation::Restore => "trajectory_default",
            Operation::Cap {
                speed,
                acceleration,
            } => {
                req.value = speed;
                req.accel_value = acceleration;
                "trajectory_cap"
            }
            Operation::Job(op) => return p.job(op, Job::Script(id)),
            Operation::Prompt(text) => {
                self.prompt = Some((id, format!("{:016x}{id:016x}", (t * 1e9) as u64), text));
                return Ok(());
            }
            Operation::Position { degrees, armed } => {
                if !req.actuator_names.iter().all(|n| {
                    self.f.body.get(n).is_some_and(|a| {
                        a.heartbeat
                            && !a.faulted()
                            && matches!(a.state, 1 | 8)
                            && (!armed || (a.state == 8 && a.ready))
                    })
                }) {
                    return Err("Position move requires fresh idle or closed-loop axes".into());
                }
                let publisher = if armed { &p.output } else { &p.moves };
                if !publisher.get_subscription_count().is_ok_and(|n| n > 0) {
                    return Err("Foundation move interface unavailable".into());
                }
                publisher
                    .publish(ActuatorPositionCommand {
                        positions_degrees: vec![degrees; req.actuator_names.len()],
                        actuator_names: req.actuator_names,
                    })
                    .map_err(|e| e.to_string())?;
                self.f.positions_at = None;
                self.core.script_reply(id, t, Ok(()));
                return Ok(());
            }
            _ => return Err("Unexpected script dispatch".into()),
        };
        req.operation = op.into();
        p.motor(req, id, None)
    }
    pub fn maintain(&mut self, p: &Ports, t: f64) {
        self.poll_reboot(t);
        if self.epoch != self.core.epoch() {
            self.epoch = self.core.epoch();
            self.prompt = None;
            self.recovery = None;
            self.remote_at = f64::NEG_INFINITY;
            self.stop_at = t;
        }
        if self.core.gate().mode() == Mode::Emergency {
            if t - self.remote_at >= self.cfg.s.remote_stop_retry_seconds && p.stop() {
                self.remote_at = t;
            }
            if let Some(r) = &mut self.recovery {
                if t >= r.end {
                    self.recovery = None;
                    self.core.emergency("Foundation recovery timed out");
                } else if r
                    .clear
                    .is_some_and(|at| self.f.body_at.is_some_and(|b| b > at))
                    && !self.f.body.values().any(Axis::faulted)
                {
                    r.clear = None;
                    let epoch = r.epoch;
                    if !self.stopped(t)
                        || p.motor(
                            MotorCommand_Request {
                                operation: "recover".into(),
                                ..Default::default()
                            },
                            epoch,
                            Some(false),
                        )
                        .is_err()
                    {
                        self.recovery = None;
                        self.core.emergency("Recovery lost confirmed stopped axes");
                    }
                }
            } else if self.core.script_status().0.is_empty() {
                if !self.stopped(t) && t - self.stop_at >= self.cfg.s.emergency_retry_seconds {
                    self.core.retry_stop();
                    self.stop_at = t;
                }
                let available =
                    self.reboot.is_none() && p.motor.service_is_ready().unwrap_or(false);
                if self.core.recovery_due(
                    t,
                    &self.f,
                    available,
                    self.cfg.s.heartbeat_recovery_seconds,
                ) {
                    self.recover(p, true);
                }
            }
        }
        if let Some(d) = self.core.script_tick(t, &self.f) {
            let id = d.id;
            if let Err(e) = self.dispatch(d, p, t) {
                self.core.script_reply(id, t, Err(e));
            }
        }
        if self.core.script_status().0.is_empty() {
            self.prompt = None;
        }
    }
    pub fn status(&self, clock: &Clock, t: f64) -> SupervisorStatus {
        let (script, script_step, script_error) = self.core.script_status();
        let (heartbeat_sequence, action_sequence) = self.core.sequences();
        let (rtt, jitter) = self.core.link_metrics();
        let report = self.core.report(t);
        let reason = readiness_reason(self.core.readiness(t, &self.f).err().as_ref());
        let mut health = self.health.clone();
        if t - health.sample_monotonic_seconds > 3. * self.cfg.s.health_period_seconds {
            health = SupervisorHealth {
                sample_monotonic_seconds: health.sample_monotonic_seconds,
                ..Default::default()
            };
        }
        SupervisorStatus {
            stamp: stamp(clock),
            mode: self.core.gate().mode().status().into(),
            reason: self.core.gate().reason().into(),
            stop_behavior: if self.core.holding_healthy() {
                "hold_healthy"
            } else {
                "idle_all"
            }
            .into(),
            script: script.into(),
            script_step,
            script_error: script_error.into(),
            operator_prompt: self
                .prompt
                .as_ref()
                .map(|(_, id, text)| SupervisorOperatorPrompt {
                    id: id.clone(),
                    text: text.clone(),
                })
                .unwrap_or_default(),
            available_scripts: pi_supervisor::scripts::registry(),
            session: self.core.session().into(),
            action_sequence,
            heartbeat_sequence,
            orin_action_sequence: if report.is_some() { self.peer.0 } else { 0 },
            orin_policy_active: report.is_some() && self.peer.1,
            orin_preflight_passed: report.is_some_and(|r| r.preflight),
            orin_policy_ready: report.is_some_and(|r| r.ready),
            orin_policy_verified: report.is_some_and(|r| r.verified),
            orin_bundle_id: report.map(|r| r.bundle_id.clone()).unwrap_or_default(),
            rtt_available: report.is_some() && rtt.is_some(),
            rtt_ms: rtt.unwrap_or_default() * 1000.,
            jitter_ms: jitter * 1000.,
            health,
            missing_controller_heartbeat_axes: self.missing(t),
            hardware_ready: reason.is_empty(),
            hardware_readiness_reason: reason,
            policy_startup_error: self.core.startup_error().into(),
            actuator_positions: self.angles.clone(),
        }
    }
}
