//! The live adapter owns the only publishers for the selected supervisor backend.
mod config;
mod control;
mod health;
use config::Config;
use futures_channel::oneshot;
use pi_supervisor::{
    Action, Mode,
    feedback::{Axis, Feedback, Health, Position},
    manual::Request,
    policy::{Heartbeat, Process, Report, Restart, Supervisor},
    scripts::{Dispatch, Operation},
    settings::Settings,
};
use rclrs::*;
use ros_env::{
    builtin_interfaces::msg::Time as Stamp,
    catbot_interfaces::{msg::*, srv::*},
    std_msgs::msg::UInt64,
    std_srvs::srv::{Trigger, Trigger_Request, Trigger_Response},
};
use std::{collections::BTreeMap, time::Duration};
fn now() -> f64 {
    let t = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
    t.tv_sec as f64 + t.tv_nsec as f64 * 1e-9
}
fn stamp(clock: &Clock) -> Stamp {
    let ns = clock.now().nsec;
    Stamp {
        sec: ns.div_euclid(1_000_000_000) as i32,
        nanosec: ns.rem_euclid(1_000_000_000) as u32,
    }
}
fn trigger(success: bool, message: impl Into<String>) -> Trigger_Response {
    Trigger_Response {
        success,
        message: message.into(),
    }
}
struct State {
    cfg: Config,
    core: Supervisor,
    f: Feedback,
    health: SupervisorHealth,
    angles: Vec<ActuatorKinematicState>,
    seen: BTreeMap<u8, f64>,
    since: BTreeMap<u8, f64>,
    peer: (u64, bool),
    prompt: Option<(u64, String, String)>,
    run: Option<oneshot::Sender<Trigger_Response>>,
    recovery: Option<control::Recovery>,
    reboot: Option<control::Reboot>,
    remote_at: f64,
    stop_at: f64,
    epoch: u64,
    request: u64,
}
struct Ports {
    motor: Client<MotorCommand>,
    jobs: Client<SupervisorJob>,
    reboot: Client<RebootControllers>,
    output: Publisher<ActuatorPositionCommand>,
    moves: Publisher<ActuatorPositionCommand>,
    tx: std::sync::mpsc::SyncSender<control::Reply>,
}
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let exiting = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    for signal in [signal_hook::consts::SIGINT, signal_hook::consts::SIGTERM] {
        signal_hook::flag::register(signal, exiting.clone())?;
    }
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("rpi_supervisor")?;
    let cfg = Config::read(&node)?;
    let core = Supervisor::boot(cfg.names.clone(), cfg.s.clone(), (now() * 1e9) as u64)?;
    let samples = health::start(cfg.interface.clone(), cfg.pid, cfg.s.health_period_seconds);
    let tick = Duration::from_secs_f64(cfg.s.tick_period_seconds);
    let probe = Duration::from_secs_f64(cfg.s.probe_period_seconds);
    let (tx, rx) = std::sync::mpsc::sync_channel(32);
    let ports = std::sync::Arc::new(Ports {
        motor: node.create_client("/body/control/motor")?,
        jobs: node.create_client("/orin/supervisor/job")?,
        reboot: node.create_client("/body/control/reboot_controllers")?,
        output: node.create_publisher("/body/control/position".keep_last(1).reliable())?,
        moves: node.create_publisher("/body/control/move/position".keep_last(1).reliable())?,
        tx,
    });
    let worker = node.create_worker(State {
        cfg,
        core,
        f: Feedback::default(),
        health: SupervisorHealth::default(),
        angles: vec![],
        seen: BTreeMap::new(),
        since: BTreeMap::new(),
        peer: (0, false),
        prompt: None,
        run: None,
        recovery: None,
        reboot: None,
        remote_at: f64::NEG_INFINITY,
        stop_at: f64::NEG_INFINITY,
        epoch: 0,
        request: 0,
    });
    let _body = worker.create_subscription(
        "/body/state/error"
            .keep_last(1)
            .reliable()
            .transient_local(),
        |s: &mut State, m: BodyErrorState| {
            if m.actuators.len() != s.cfg.names.len()
                || !s.cfg.names.iter().zip(&s.cfg.ids).all(|(name, id)| {
                    m.actuators
                        .iter()
                        .any(|a| &a.actuator_name == name && &a.axis_id == id)
                })
            {
                s.f.body.clear();
                s.seen.clear();
                s.core.emergency("Foundation actuator roster mismatch");
                return;
            }
            s.seen.clear();
            s.f.body = m
                .actuators
                .into_iter()
                .map(|a| {
                    if a.heartbeat_available {
                        s.seen.insert(a.axis_id, a.heartbeat_monotonic_seconds);
                    }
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
            let received = now();
            s.f.body_at = Some(received);
            s.core.observe_body(received, &s.f);
        },
    )?;
    let _angles = worker.create_subscription(
        "/body/state/position".keep_last(1).best_effort(),
        |s: &mut State, m: BodyKinematicState| {
            s.angles = m.actuators;
            s.f.positions = s
                .angles
                .iter()
                .map(|a| {
                    (
                        a.actuator_name.clone(),
                        Position {
                            valid: a.valid,
                            degrees: a.position_degrees,
                            velocity: a.velocity_degrees_per_second,
                        },
                    )
                })
                .collect();
            if s.angles.len() != s.cfg.names.len()
                || !s
                    .cfg
                    .names
                    .iter()
                    .all(|name| s.f.positions.contains_key(name))
            {
                s.angles.clear();
                s.f.positions.clear();
                s.f.positions_at = None;
            } else {
                s.f.positions_at = Some(now());
            }
        },
    )?;
    let _limits = worker.create_subscription(
        "/body/state/limits".keep_last(1).reliable(),
        |s: &mut State, m: ros_env::std_msgs::msg::String| {
            s.core
                .manual_limits(now(), serde_json::from_str(&m.data).unwrap_or_default());
        },
    )?;
    let _peer = worker.create_subscription(
        "/orin/supervisor/heartbeat".keep_last(1).reliable(),
        |s: &mut State, m: OrinHeartbeat| {
            let previous = (s.core.session().to_owned(), s.core.sequences().0);
            s.core.heartbeat(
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
                now(),
            );
            if previous.0 != s.core.session() || previous.1 != s.core.sequences().0 {
                s.peer = (m.action_sequence, m.policy_active);
            }
        },
    )?;
    let reply =
        node.create_publisher::<ClockReply>("/rpi/supervisor/clock_reply".keep_last(1).reliable())?;
    let clock = node.get_clock();
    let _clock = worker.create_subscription(
        "/orin/supervisor/clock_probe".keep_last(1).reliable(),
        move |_: &mut State, m: ClockProbe| {
            if let Err(e) = reply.publish(ClockReply {
                id: m.id,
                origin_stamp: m.stamp,
                received_stamp: stamp(&clock),
                reply_stamp: stamp(&clock),
            }) {
                eprintln!("{e}");
            }
        },
    )?;
    let probes =
        node.create_publisher::<UInt64>("/orin/supervisor/probe".keep_last(1).reliable())?;
    let _probe = worker.create_timer_repeating(probe, move |s: &mut State| {
        if let Err(e) = probes.publish(UInt64 {
            data: s.core.probe(now()),
        }) {
            eprintln!("{e}");
        }
    })?;
    let ack = node.create_publisher::<PolicyActionAck>(
        "/rpi/supervisor/action_ack".keep_last(1).reliable(),
    )?;
    let p = ports.clone();
    let clock = node.get_clock();
    let _action = worker.create_subscription(
        "/orin/policy/action".keep_last(1).reliable(),
        move |s: &mut State, m: PolicyAction| {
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
            let mut forwarded = s
                .core
                .action(
                    &a,
                    m.startup_hold,
                    clock.now().nsec as f64 * 1e-9,
                    now(),
                    &s.f,
                )
                .forwarded;
            if forwarded && p.output.publish(m.command).is_err() {
                forwarded = false;
                s.core.emergency("Foundation position publication failed");
            }
            if let Err(e) = ack.publish(PolicyActionAck {
                session: m.session,
                sequence: m.sequence,
                forwarded,
            }) {
                eprintln!("{e}");
            }
            s.resolve(&p);
        },
    )?;
    let p = ports.clone();
    let _manual = worker.create_service::<ManualPosition, _>(
        "/rpi/supervisor/manual_position",
        move |s: &mut State, m: ManualPosition_Request| {
            let r = Request {
                client: &m.client_id,
                sequence: m.sequence,
                axis: &m.actuator_name,
                position: m.position_degrees,
                streaming: m.streaming,
            };
            let available = p.moves.get_subscription_count().is_ok_and(|n| n > 0);
            let result = s.core.manual(&r, now(), available, &s.f).and_then(|()| {
                p.moves
                    .publish(ActuatorPositionCommand {
                        actuator_names: vec![m.actuator_name],
                        positions_degrees: vec![m.position_degrees],
                    })
                    .map_err(|e| e.to_string())
            });
            ManualPosition_Response {
                success: result.is_ok(),
                message: result
                    .err()
                    .unwrap_or_else(|| "accepted by supervisor".into()),
            }
        },
    )?;
    let _script = worker.create_service::<RunScript, _>(
        "/rpi/supervisor/script",
        |s: &mut State, m: RunScript_Request| {
            let result = if s.recovery.is_some() || s.reboot.is_some() {
                Err("Recovery or reboot in progress".into())
            } else {
                s.core.script(&m.name, now(), &s.f)
            };
            if result.is_ok() {
                s.prompt = None;
            }
            RunScript_Response {
                success: result.is_ok(),
                message: result.err().unwrap_or_else(|| {
                    "accepted; inspect /rpi/supervisor/status for completion".into()
                }),
            }
        },
    )?;
    let _respond = worker.create_service::<RunScript, _>(
        "/rpi/supervisor/respond",
        |s: &mut State, m: RunScript_Request| {
            let Some((id, _, _)) = s.prompt.as_ref().filter(|(_, token, _)| *token == m.name)
            else {
                return RunScript_Response {
                    success: false,
                    message: "No matching operator prompt".into(),
                };
            };
            let success = s.core.script_reply(*id, now(), Ok(()));
            s.prompt = None;
            RunScript_Response {
                success,
                message: if success {
                    "operator confirmation accepted"
                } else {
                    "Operator prompt expired"
                }
                .into(),
            }
        },
    )?;
    let w = worker.clone();
    let _run = node.create_async_service::<Trigger, _>(
        "/rpi/supervisor/run",
        move |_: Trigger_Request| {
            let w = w.clone();
            async move {
                let (tx, rx) = oneshot::channel();
                drop(w.run(move |s: &mut State| {
                    if s.run.is_some() {
                        let _ = tx.send(trigger(false, "Policy enable is already in progress"));
                        return;
                    }
                    match s.core.enable(now(), &s.f) {
                        Ok(()) => s.run = Some(tx),
                        Err(e) => {
                            let _ = tx.send(trigger(false, e));
                        }
                    }
                }));
                rx.await
                    .unwrap_or_else(|_| trigger(false, "Supervisor stopped"))
            }
        },
    )?;
    let w = worker.clone();
    let p = ports.clone();
    let _reboot = node.create_async_service::<RebootControllers, _>(
        "/rpi/supervisor/reboot_controllers",
        move |m: RebootControllers_Request| {
            let w = w.clone();
            let p = p.clone();
            async move {
                let (tx, rx) = oneshot::channel();
                drop(w.run(move |s: &mut State| s.begin_reboot(&p, m, tx)));
                rx.await.unwrap_or_default()
            }
        },
    )?;
    let p = ports.clone();
    let _stop = worker.create_service::<Trigger, _>(
        "/rpi/supervisor/policy_stop",
        move |s: &mut State, _: Trigger_Request| {
            s.core.stop_policy();
            if p.stop() {
                trigger(true, "policy stop requested; inspect Orin status")
            } else {
                trigger(false, "Orin job service unavailable; forwarding closed")
            }
        },
    )?;
    let _idle = worker.create_service::<Trigger, _>(
        "/rpi/supervisor/idle",
        |s: &mut State, _: Trigger_Request| match s.core.idle() {
            Ok(msg) => trigger(true, msg),
            Err(msg) => trigger(false, msg),
        },
    )?;
    let p = ports.clone();
    let _emergency = worker.create_service::<Trigger, _>(
        "/rpi/supervisor/emergency",
        move |s: &mut State, _: Trigger_Request| {
            s.core.emergency("operator emergency");
            s.maintain(&p, now());
            trigger(true, "emergency latched")
        },
    )?;
    let p = ports.clone();
    let _recover = worker.create_service::<Trigger, _>(
        "/rpi/supervisor/recover",
        move |s: &mut State, _: Trigger_Request| s.recover(&p, false),
    )?;
    let status = node.create_publisher::<SupervisorStatus>(
        "/rpi/supervisor/status"
            .keep_last(1)
            .reliable()
            .transient_local(),
    )?;
    let clock = node.get_clock();
    let commands = executor.commands().clone();
    let mut shutdown_at = None;
    let mut last_warning = f64::NEG_INFINITY;
    let mut previous = Mode::Boot;
    let logger = node.logger().clone();
    let _tick = worker.create_timer_repeating(tick, move |s: &mut State| {
        if let Ok(h) = samples.try_recv() {
            s.f.health = Some(Health {
                at: h.sample_monotonic_seconds,
                network_up: h.interface_state == "up",
                temperature: h.temperature_available.then_some(h.temperature_c),
                errors: h.errors.clone(),
            });
            if (!h.system_cpu_headroom_available
                || h.system_cpu_headroom_percent < s.cfg.s.min_cpu_headroom_percent
                || !h.foundation_cpu_available)
                && now() - last_warning >= s.cfg.s.compute_warning_interval_seconds
            {
                log_warn!(
                    &logger,
                    "CPU telemetry incomplete or below headroom threshold: {:?}",
                    h.errors
                );
                last_warning = now();
            }
            s.health = h;
        }
        for r in rx.try_iter().take(32) {
            s.receive(r);
        }
        let time = now();
        if exiting.load(std::sync::atomic::Ordering::Relaxed) && shutdown_at.is_none() {
            s.core.emergency("RPi Supervisor exiting");
            shutdown_at = Some(time + s.cfg.s.shutdown_timeout_seconds);
        }
        if let Err(e) = s.core.set_drag_timeout(s.cfg.drag.get()) {
            eprintln!("{e}");
        }
        // DDS graph discovery is only needed while arranging a policy restart.
        let jobs_ready = s.core.enabling() && ports.jobs.service_is_ready().unwrap_or(false);
        if let Some(token) = s.core.tick(time, &s.f, jobs_ready) {
            if let Err(e) = ports.job("restart", control::Job::Enable(token)) {
                s.core.reply(token, time, Err(e));
            }
        }
        s.maintain(&ports, time);
        if shutdown_at
            .is_some_and(|deadline| time >= deadline || s.core.script_status().0.is_empty())
        {
            commands.halt_spinning();
        }
        s.resolve(&ports);
        let mode = s.core.gate().mode();
        if previous != mode {
            if mode == Mode::Emergency {
                log_error!(&logger, "Emergency: {}", s.core.gate().reason());
            } else {
                log_info!(
                    &logger,
                    "Supervisor mode {} -> {}",
                    previous.status(),
                    mode.status()
                );
            }
            previous = mode;
        }
        if let Err(e) = status.publish(s.status(&clock, time)) {
            eprintln!("{e}");
        }
    })?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}
