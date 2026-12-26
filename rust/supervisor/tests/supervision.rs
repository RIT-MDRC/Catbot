use pi_supervisor::{
    Action, Limits, Mode,
    feedback::{Axis, Fault, Feedback, Health, Position, Thresholds},
    manual::Request,
    policy::{Heartbeat, Report, Restart, Supervisor},
    scripts::{Operation, Runner, plan},
};

fn local(at: f64) -> Feedback {
    Feedback {
        health: Some(Health {
            at,
            network_up: true,
            temperature: Some(55.),
            errors: vec!["cpu: unavailable".into()],
        }),
        body_at: Some(at),
        positions_at: Some(at),
        body: [(
            "flk".into(),
            Axis {
                heartbeat: true,
                ready: true,
                state: 8,
                ..Axis::default()
            },
        )]
        .into(),
        positions: [(
            "flk".into(),
            Position {
                valid: true,
                degrees: 5.,
                velocity: 0.,
            },
        )]
        .into(),
    }
}
fn supervisor() -> Result<Supervisor, &'static str> {
    Supervisor::new(vec!["flk".into()], Limits::default(), Thresholds::default())
}
fn peer(s: &mut Supervisor, session: &str, seq: u64, now: f64) {
    let probe = s.probe(now);
    s.heartbeat(
        Heartbeat {
            session,
            sequence: seq,
            probe,
            degraded: false,
            reason: "",
            report: Report {
                preflight: true,
                ready: true,
                verified: true,
                ..Report::default()
            },
        },
        now,
    );
}
fn action(sequence: u64) -> Action<'static> {
    Action {
        session: "new",
        sequence,
        stamp: 5.,
        names: &["flk"],
        positions: &[5.],
    }
}
fn pending(s: &mut Supervisor) -> Result<Restart, String> {
    peer(s, "old", 1, 0.);
    s.enable(0., &local(0.))?;
    s.tick(0., &local(0.), true)
        .ok_or_else(|| "no restart".into())
}
fn running() -> Result<Supervisor, String> {
    let mut s = supervisor()?;
    let token = pending(&mut s)?;
    assert!(s.reply(token, 0.1, Ok(())));
    peer(&mut s, "new", 1, 0.2);
    assert!(!s.action(&action(1), false, 5., 0.2, &local(0.)).forwarded);
    assert!(!s.action(&action(1), true, 5., 0.2, &local(0.)).forwarded);
    assert!(s.action(&action(2), true, 5., 0.2, &local(0.)).forwarded);
    Ok(s)
}
#[test]
fn final_boundary_checks_and_ack_identity() -> Result<(), String> {
    for delta in [-0.000_001, 0., 0.000_001] {
        let mut s = running()?;
        let ack = s.action(&action(3), false, 5., 0.5 + delta, &local(0.));
        assert_eq!(
            (ack.session, ack.sequence, ack.forwarded),
            ("new", 3, delta <= 0.)
        );
        if delta > 0. {
            assert_eq!(s.gate().mode(), Mode::Emergency);
            assert_eq!(s.gate().reason(), "Foundation state stream stale");
        }
    }
    let mut s = running()?;
    let mut f = local(0.2);
    f.positions.clear();
    assert!(!s.action(&action(3), false, 5., 0.3, &f).forwarded);
    assert_eq!(s.gate().mode(), Mode::Emergency);
    assert!(!s.action(&action(4), false, 5., 0.4, &local(0.4)).forwarded);
    Ok(())
}
#[test]
fn rejected_hold_and_late_replies_cannot_open_gate() -> Result<(), String> {
    let mut s = supervisor()?;
    let token = pending(&mut s)?;
    s.emergency("operator");
    assert!(!s.reply(token, 0.1, Ok(())));
    assert!(s.recovered());
    let next = pending(&mut s)?;
    assert!(!s.reply(token, 0.1, Ok(())));
    assert!(s.reply(next, 0.1, Ok(())));
    assert!(!s.reply(next, 0.1, Ok(())));
    peer(&mut s, "new", 1, 0.2);
    let bad = Action {
        positions: &[6.1],
        ..action(1)
    };
    assert!(!s.action(&bad, true, 5., 0.2, &local(0.)).forwarded);
    assert_eq!(s.gate().mode(), Mode::Holding);
    assert_eq!(
        s.startup_error(),
        "Startup hold differs from measured angle: flk"
    );
    assert!(!s.action(&action(2), true, 5., 0.3, &local(0.)).forwarded);
    Ok(())
}
#[test]
fn missing_reply_expires_and_feedback_is_masked() -> Result<(), String> {
    let mut s = supervisor()?;
    let token = pending(&mut s)?;
    assert!(s.report(1.).is_some());
    assert!(s.report(1.000_001).is_none());
    assert!(!s.reply(token, 30., Ok(())));
    assert!(s.startup_error().contains("job stage"));
    assert_eq!(s.gate().mode(), Mode::Holding);
    Ok(())
}
#[test]
fn heartbeat_only_recovery_needs_continuous_stopped_feedback() -> Result<(), String> {
    let mut s = running()?;
    s.emergency("Orin heartbeat lost");
    for (i, now) in [1., 1.5, 2., 2.99, 3., 3.1].into_iter().enumerate() {
        let mut f = local(now);
        for a in f.body.values_mut() {
            a.state = 1;
            a.ready = false;
        }
        peer(
            &mut s,
            "new",
            u64::try_from(i).map_err(|e| e.to_string())? + 2,
            now,
        );
        assert_eq!(s.recovery_due(now, &f, i != 1, 1.), i == 4);
    }
    assert_eq!(s.gate().mode(), Mode::Emergency);
    assert!(s.recovered());
    assert!(!s.action(&action(3), false, 5., 3.2, &local(3.2)).forwarded);
    Ok(())
}
#[test]
fn health_thresholds_and_fault_diagnostics() -> Result<(), String> {
    let t = Thresholds::default();
    let mut f = local(3.);
    f.health = local(0.).health;
    assert_eq!(f.system(3., t), Ok(()));
    assert_eq!(f.system(3.000_001, t), Err(Fault::StaleHealth));
    f.health.as_mut().ok_or("missing")?.temperature = Some(80.);
    assert_eq!(f.system(3., t), Err(Fault::Temperature));
    let mut s = running()?;
    let mut f = local(0.3);
    f.body.get_mut("flk").ok_or("missing")?.errors[2] = (16, vec!["encoder".into()]);
    s.tick(0.3, &f, true);
    assert!(
        s.gate()
            .reason()
            .contains("encoder_error_flags=16 [encoder]")
    );
    assert_eq!(s.gate().mode(), Mode::Emergency);
    Ok(())
}
#[test]
fn manual_rejection_consumes_identity_and_drag_expires() -> Result<(), String> {
    let mut s = supervisor()?;
    s.manual_limits(0., [("flk".into(), (0., 6.))].into());
    let mut r = Request {
        client: "panel",
        axis: "flk",
        sequence: 1,
        position: 7.,
        streaming: true,
    };
    assert!(s.manual(&r, 0., true, &local(0.)).is_err());
    r.position = 5.;
    assert_eq!(
        s.manual(&r, 0., true, &local(0.)),
        Err("Manual command out of order".into())
    );
    r.sequence = 2;
    s.manual(&r, 0., true, &local(0.))?;
    assert!(s.set_drag_timeout(f64::NAN).is_err());
    s.tick(0.5, &local(0.5), true);
    assert!(s.enable(0.5, &local(0.5)).is_err());
    s.set_drag_timeout(0.1)?;
    s.tick(0.6, &local(0.6), true);
    s.enable(0.6, &local(0.6))?;
    Ok(())
}

const ALL: [&str; 12] = [
    "fla", "fra", "bla", "bra", "flf", "frf", "blf", "brf", "flk", "frk", "blk", "brk",
];
#[test]
fn homing_requires_clearance_before_abduction() -> Result<(), &'static str> {
    assert!(plan("home_robot", &["flk"]).is_err());
    let home = plan("home_robot", &ALL)?;
    let mut approved = false;
    let mut axes = Vec::new();
    for step in home.steps() {
        if matches!(step.op, Operation::Prompt(_)) {
            approved = true;
        }
        if step.op == Operation::State(11) && step.axes.len() == 1 {
            assert!(approved);
            axes.push(step.axes[0].as_str());
        }
        assert_ne!(step.op, Operation::Motor("clear_errors"));
    }
    assert_eq!(axes, ["fla", "fra", "bla", "bra"]);
    Ok(())
}
#[test]
fn calibration_cleanup_survives_preemption_timeout_and_late_result() -> Result<(), &'static str> {
    let mut r = Runner::default();
    r.start(plan("calibrate", &ALL)?);
    let cap = r.tick(0.).ok_or("cap")?;
    r.start(plan("emergency", &ALL)?);
    assert!(!r.complete(cap.id, 0.1, Ok(())));
    let stop = r.tick(0.1).ok_or("emergency")?;
    assert_eq!(stop.step.op, Operation::Motor("emergency"));
    assert!(r.tick(3.1).is_none());
    assert!(r.error().is_none());
    let restore = r.tick(3.2).ok_or("cleanup")?;
    assert_eq!(restore.step.op, Operation::Restore);
    assert!(!r.complete(stop.id, 3.3, Ok(())));
    assert!(r.complete(restore.id, 3.4, Err("disconnected".into())));
    assert_eq!(
        r.error(),
        Some("Script step timed out: motor emergency; cleanup failed: disconnected")
    );
    Ok(())
}

#[test]
fn emergency_interrupts_homing_and_invalidates_service_reply() -> Result<(), String> {
    let mut s = supervisor()?;
    let f = local(0.);
    s.script("home", 0., &f)?;
    let idle = s.script_tick(0., &f).ok_or("no idle")?;
    assert!(s.enable(0., &f).is_err());
    s.emergency("operator emergency");
    assert!(!s.script_reply(idle.id, 0.1, Ok(())));
    let stop = s.script_tick(0.1, &f).ok_or("no stop")?;
    assert_eq!(stop.step.op, Operation::Motor("emergency"));
    assert!(!s.script_reply(idle.id, 0.1, Ok(())));
    assert!(!s.action(&action(1), true, 5., 0.2, &f).forwarded);
    Ok(())
}
#[test]
fn stop_and_idle_close_forwarding_before_remote_completion() -> Result<(), String> {
    let mut s = running()?;
    s.idle()?;
    assert_eq!(s.gate().mode(), Mode::Ready);
    assert!(!s.action(&action(3), false, 5., 0.3, &local(0.)).forwarded);
    s.stop_policy();
    assert_eq!(s.gate().mode(), Mode::Holding);
    assert!(!s.action(&action(4), false, 5., 0.4, &local(0.)).forwarded);
    Ok(())
}

#[test]
fn stale_or_wrong_state_cannot_complete_a_wait() -> Result<(), String> {
    let mut s = supervisor()?;
    let f = local(0.);
    s.script("home", 0., &f)?;
    let idle = s.script_tick(0., &f).ok_or("idle")?;
    assert!(s.script_reply(idle.id, 0.1, Ok(())));
    assert!(s.script_tick(0.2, &f).is_none());
    let mut stopped = local(0.);
    stopped.body.get_mut("flk").ok_or("axis")?.state = 1;
    assert_eq!(
        s.script_tick(0.7, &stopped).ok_or("missing stop")?.step.op,
        Operation::Motor("emergency")
    );
    assert_eq!(s.gate().mode(), Mode::Emergency);
    stopped.body_at = Some(0.9);
    assert!(s.script_tick(0.9, &stopped).is_none());
    assert_eq!(s.gate().mode(), Mode::Emergency);
    Ok(())
}

#[test]
fn delayed_and_disconnected_restart_callbacks_are_nonblocking() -> Result<(), String> {
    use std::sync::mpsc::{TryRecvError, sync_channel};
    let mut s = supervisor()?;
    let (sender, receiver) = sync_channel(1);
    let token = pending(&mut s)?;
    assert_eq!(receiver.try_recv(), Err(TryRecvError::Empty));
    assert!(pi_supervisor::policy::dispatch_restart(
        &mut s, token, 0., &sender
    ));
    s.emergency("stop");
    assert!(!s.reply(receiver.try_recv().map_err(|e| e.to_string())?, 0.2, Ok(())));
    drop(receiver);
    assert_eq!(s.gate().mode(), Mode::Emergency);
    let mut other = supervisor()?;
    let request = pending(&mut other)?;
    assert!(!pi_supervisor::policy::dispatch_restart(
        &mut other, request, 0., &sender
    ));
    assert_eq!(other.gate().mode(), Mode::Holding);
    assert_eq!(other.startup_error(), "Orin job service unavailable");
    Ok(())
}

#[test]
fn service_discovery_retries_keep_original_budget() -> Result<(), String> {
    use pi_supervisor::settings::Settings;
    for ready in [false, true] {
        let mut s = Supervisor::boot(
            vec!["flk".into()],
            Settings {
                script_step_timeout_seconds: 1.,
                ..Settings::default()
            },
            100,
        )?;
        let mut f = local(0.);
        f.body.get_mut("flk").ok_or("missing")?.state = 1;
        let first = s.script_tick(0., &f).ok_or("boot idle")?;
        assert_eq!(first.step.op, Operation::Motor("idle"));
        s.defer_dispatch(first.id);
        let retry = s.script_tick(0.9, &f).ok_or("retry")?;
        assert_eq!(retry.id, first.id);
        if ready {
            assert!(s.script_reply(retry.id, 0.91, Ok(())));
            f.body_at = Some(0.95);
            s.script_tick(0.96, &f);
            s.script_tick(1., &f);
            assert_eq!(s.gate().mode(), Mode::Idle);
        } else {
            s.defer_dispatch(retry.id);
            s.script_tick(1., &f);
            assert_eq!(s.gate().mode(), Mode::Emergency);
            assert!(!s.script_reply(retry.id, 1.01, Ok(())));
        }
    }
    Ok(())
}

#[test]
fn local_telemetry_boundaries() {
    for delta in [-0.000_001, 0., 0.000_001] {
        for fault in [Fault::StaleBody, Fault::StaleAngles, Fault::StaleHealth] {
            let at = 3. + delta;
            let mut f = local(at);
            match fault {
                Fault::StaleBody => f.body_at = Some(2.5),
                Fault::StaleAngles => f.positions_at = Some(2.5),
                _ => {
                    if let Some(h) = &mut f.health {
                        h.at = 0.;
                    }
                }
            }
            assert_eq!(
                f.local(&["flk".into()], at, Thresholds::default(), true),
                if delta > 0. { Err(fault) } else { Ok(()) }
            );
        }
    }
}
