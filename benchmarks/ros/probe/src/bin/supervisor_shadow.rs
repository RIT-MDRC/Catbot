//! Read-only shadow. This binary has no publisher or service client for live hardware.
use pi_supervisor::{
    feedback::{Axis, Feedback, Health, Position, Thresholds},
    policy::{Heartbeat, Process, Report, Supervisor},
    Action, Limits,
};
use rclrs::*;
use ros_env::{
    catbot_interfaces::msg::{
        ActuatorPositionCommand, BodyErrorState, BodyKinematicState, OrinHeartbeat, PolicyAction,
        PolicyActionAck, SupervisorStatus,
    },
    std_msgs::msg::UInt64,
    std_srvs::srv::{Trigger, Trigger_Request, Trigger_Response},
};
use std::{
    collections::VecDeque,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

struct Shadow {
    supervisor: Supervisor,
    feedback: Feedback,
    names: Vec<String>,
    start: Instant,
    sample: Option<f64>,
    reference: VecDeque<PolicyActionAck>,
    candidate: VecDeque<PolicyActionAck>,
}
impl Shadow {
    fn now(&self) -> f64 {
        self.start.elapsed().as_secs_f64()
    }
    fn compare(&mut self) {
        while !self.reference.is_empty() && !self.candidate.is_empty() {
            let left = self.reference.pop_front();
            let right = self.candidate.pop_front();
            if left != right {
                eprintln!("shadow ack mismatch: python={left:?} rust={right:?}");
            }
        }
        for queue in [&mut self.reference, &mut self.candidate] {
            if queue.len() > 128 {
                eprintln!("shadow unmatched ack: {:?}", queue.pop_front());
            }
        }
    }
}
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let names: Vec<String> = std::env::var("CATBOT_SHADOW_AXES")?
        .split(',')
        .map(String::from)
        .collect();
    let supervisor = Supervisor::new(names.clone(), Limits::default(), Thresholds::default())?;
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("pi_supervisor_shadow")?;
    let worker = node.create_worker(Shadow {
        supervisor,
        feedback: Feedback::default(),
        names,
        start: Instant::now(),
        sample: None,
        reference: VecDeque::new(),
        candidate: VecDeque::new(),
    });
    let _body = worker.create_subscription(
        "/body/state/error"
            .keep_last(1)
            .reliable()
            .transient_local(),
        |s: &mut Shadow, m: BodyErrorState| {
            let count = m.actuators.len();
            s.feedback.body = m
                .actuators
                .into_iter()
                .map(|a| {
                    (
                        a.actuator_name,
                        Axis {
                            heartbeat: a.heartbeat_available,
                            ready: a.ready,
                            state: a.axis_state,
                            errors: [
                                (a.axis_error_flags, a.axis_error_messages),
                                (a.motor_error_flags, a.motor_error_messages),
                                (a.encoder_error_flags, a.encoder_error_messages),
                                (a.sensorless_error_flags, a.sensorless_error_messages),
                                (a.controller_error_flags, a.controller_error_messages),
                            ],
                        },
                    )
                })
                .collect();
            if count != s.names.len() || !s.names.iter().all(|n| s.feedback.body.contains_key(n)) {
                s.feedback.body.clear();
                s.supervisor
                    .emergency("Foundation actuator roster mismatch");
            }
            s.feedback.body_at = Some(s.now());
        },
    )?;
    let _angles = worker.create_subscription(
        "/body/state/position".keep_last(1).best_effort(),
        |s: &mut Shadow, m: BodyKinematicState| {
            let count = m.actuators.len();
            s.feedback.positions = m
                .actuators
                .into_iter()
                .map(|a| {
                    (
                        a.actuator_name,
                        Position {
                            degrees: a.position_degrees,
                            velocity: a.velocity_degrees_per_second,
                            valid: a.valid,
                        },
                    )
                })
                .collect();
            s.feedback.positions_at = (count == s.names.len()
                && s.names.iter().all(|n| s.feedback.positions.contains_key(n)))
            .then(|| s.now());
        },
    )?;
    let _health = worker.create_subscription(
        "/rpi/supervisor/status"
            .keep_last(1)
            .reliable()
            .transient_local(),
        |s: &mut Shadow, m: SupervisorStatus| {
            let h = m.health;
            if !h.available {
                s.feedback.health = None;
            } else if h.sample_monotonic_seconds.is_finite()
                && s.sample.is_none_or(|at| at < h.sample_monotonic_seconds)
            {
                s.sample = Some(h.sample_monotonic_seconds);
                s.feedback.health = Some(Health {
                    at: s.now(),
                    network_up: h.interface_state == "up",
                    temperature: h.temperature_available.then_some(h.temperature_c),
                    errors: h.errors,
                });
            }
        },
    )?;
    let _probe = worker.create_subscription(
        "/orin/supervisor/probe".keep_last(1).reliable(),
        |s: &mut Shadow, m: UInt64| {
            s.supervisor.observe_probe(m.data, s.now());
        },
    )?;
    let _peer = worker.create_subscription(
        "/orin/supervisor/heartbeat".keep_last(1).reliable(),
        |s: &mut Shadow, m: OrinHeartbeat| {
            s.supervisor.heartbeat(
                Heartbeat {
                    session: &m.session,
                    sequence: m.sequence,
                    probe: m.probe_id,
                    degraded: m.degraded,
                    reason: &m.reason,
                    report: Report {
                        process: if m.policy_present {
                            Process::Present
                        } else {
                            Process::Absent
                        },
                        bundle_id: m.bundle_id,
                        preflight: m.preflight_passed,
                        ready: m.policy_ready,
                        verified: m.policy_verified,
                        load_error: m.load_error,
                    },
                },
                s.now(),
            );
        },
    )?;
    let _reference = worker.create_subscription(
        "/rpi/supervisor/action_ack".keep_last(1).reliable(),
        |s: &mut Shadow, m: PolicyActionAck| {
            s.reference.push_back(m);
            s.compare();
        },
    )?;
    let ack = node.create_publisher::<PolicyActionAck>(
        "/shadow/rpi/supervisor/action_ack".keep_last(1).reliable(),
    )?;
    let command = node.create_publisher::<ActuatorPositionCommand>(
        "/shadow/body/control/position".keep_last(1).reliable(),
    )?;
    let _action = worker.create_subscription(
        "/orin/policy/action".keep_last(1).reliable(),
        move |s: &mut Shadow, m: PolicyAction| {
            let names: Vec<_> = m
                .command
                .actuator_names
                .iter()
                .map(String::as_str)
                .collect();
            let a = Action {
                session: &m.session,
                sequence: m.sequence,
                stamp: f64::from(m.stamp.sec) + f64::from(m.stamp.nanosec) * 1e-9,
                names: &names,
                positions: &m.command.positions_degrees,
            };
            let wall = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map_or(f64::NAN, |t| t.as_secs_f64());
            let result = s
                .supervisor
                .action(&a, m.startup_hold, wall, s.now(), &s.feedback);
            let mut forwarded = result.forwarded;
            if forwarded {
                if let Err(e) = command.publish(m.command) {
                    eprintln!("shadow position: {e}");
                    forwarded = false;
                }
            }
            let decision = PolicyActionAck {
                session: m.session,
                sequence: m.sequence,
                forwarded,
            };
            if let Err(e) = ack.publish(&decision) {
                eprintln!("shadow ack: {e}");
            }
            s.candidate.push_back(decision);
            s.compare();
        },
    )?;
    let _run = worker.create_service::<Trigger, _>(
        "/shadow/rpi/supervisor/run",
        |s: &mut Shadow, _: Trigger_Request| match s.supervisor.enable(s.now(), &s.feedback) {
            Ok(()) => Trigger_Response {
                success: true,
                message: "shadow enable pending".into(),
            },
            Err(message) => Trigger_Response {
                success: false,
                message,
            },
        },
    )?;
    let _idle = worker.create_service::<Trigger, _>(
        "/shadow/rpi/supervisor/idle",
        |s: &mut Shadow, _: Trigger_Request| {
            let result = s.supervisor.idle();
            Trigger_Response {
                success: result.is_ok(),
                message: result.unwrap_or_else(|e| e).into(),
            }
        },
    )?;
    let _policy_stop = worker.create_service::<Trigger, _>(
        "/shadow/rpi/supervisor/policy_stop",
        |s: &mut Shadow, _: Trigger_Request| {
            s.supervisor.stop_policy();
            Trigger_Response {
                success: true,
                message: "shadow forwarding closed".into(),
            }
        },
    )?;
    let _stop = worker.create_service::<Trigger, _>(
        "/shadow/rpi/supervisor/emergency",
        |s: &mut Shadow, _: Trigger_Request| {
            s.supervisor.emergency("operator emergency");
            Trigger_Response {
                success: true,
                message: "shadow emergency".into(),
            }
        },
    )?;
    let status = node.create_publisher::<SupervisorStatus>(
        "/shadow/rpi/supervisor/status"
            .keep_last(1)
            .reliable()
            .transient_local(),
    )?;
    let (send, receive) = std::sync::mpsc::sync_channel(1);
    let _tick =
        worker.create_timer_repeating(Duration::from_millis(20), move |s: &mut Shadow| {
            let now = s.now();
            // Simulate a successful job dispatch. Never restart the actual Orin worker.
            if let Some(token) = s.supervisor.tick(now, &s.feedback, true) {
                pi_supervisor::policy::dispatch_restart(&mut s.supervisor, token, now, &send);
            }
            if let Ok(token) = receive.try_recv() {
                s.supervisor.reply(token, now, Ok(()));
            }
            let (heartbeat_sequence, action_sequence) = s.supervisor.sequences();
            let message = SupervisorStatus {
                mode: s.supervisor.gate().mode().status().into(),
                reason: s.supervisor.gate().reason().into(),
                session: s.supervisor.session().into(),
                heartbeat_sequence,
                action_sequence,
                ..Default::default()
            };
            if let Err(e) = status.publish(message) {
                eprintln!("shadow status: {e}");
            }
        })?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}
