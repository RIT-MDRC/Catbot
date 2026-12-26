use pi_supervisor::{Action, ActionGate, Limits, Mode};

fn command(sequence: u64) -> Action<'static> {
    Action {
        session: "a",
        sequence,
        stamp: 10.,
        names: &["knee"],
        positions: &[0.25],
    }
}

fn running() -> ActionGate {
    let mut gate = ActionGate::default();
    let id = gate.probe(0.);
    assert!(gate.heartbeat("a", 1, false, id, 0., ""));
    assert!(!gate.action(&command(1), 10., 0.));
    assert!(gate.ready());
    assert!(gate.start(0.));
    assert!(gate.action(&command(2), 10., 0.));
    gate
}

#[test]
fn receipt_and_link_deadlines_are_inclusive() {
    for (delta, expected) in [(-0.000_001, true), (0., true), (0.000_001, false)] {
        assert_eq!(running().check(0.5 + delta, true), expected);
        assert_eq!(running().check(1. + delta, false), expected);
        let mut gate = running();
        assert_eq!(gate.heartbeat("a", 2, false, 0, 1. + delta, ""), expected);
        if !expected {
            assert_eq!(gate.reason(), "Orin probe echo lost");
        }
    }
}

#[test]
fn stop_immediately_and_degrade_only_on_persistent_loss() {
    let mut gate = running();
    assert!(!gate.action(&command(3), 10., 1.25));
    assert_eq!(gate.mode(), Mode::Running);
    assert!(!gate.check(2.249_999, true));
    assert_eq!(gate.mode(), Mode::Running);
    assert!(!gate.check(2.25, true));
    assert_eq!(gate.mode(), Mode::Degraded);
    let id = gate.probe(2.5);
    assert!(gate.heartbeat("a", 2, false, id, 2.5, ""));
    assert!(!gate.action(&command(3), 10., 2.5));
    assert!(!gate.start(2.5));
}

#[test]
fn heartbeat_cannot_reset_action_timeout() {
    let mut gate = running();
    assert!(!gate.check(0.75, true));
    let id = gate.probe(1.);
    assert!(gate.heartbeat("a", 2, false, id, 1., ""));
    assert!(!gate.check(1.75, true));
    assert_eq!(gate.mode(), Mode::Degraded);
}

#[test]
fn recovery_requires_new_echo_and_explicit_start() {
    let mut gate = running();
    assert!(!gate.heartbeat("b", 1, false, 1, 0.1, ""));
    assert_eq!(gate.mode(), Mode::Degraded);
    assert!(!gate.recover());
    gate.emergency("stop");
    assert!(!gate.action(&command(3), 10., 0.2));
    assert!(!gate.ready());
    assert_eq!(gate.reason(), "stop");
    assert!(gate.recover());
    assert!(!gate.heartbeat("b", 1, false, 1, 0.3, ""));
    let id = gate.probe(0.4);
    assert_ne!(id, 1);
    assert!(gate.heartbeat("b", 2, false, id, 0.4, ""));
    assert!(!gate.action(&command(3), 10., 0.4));
    assert!(!gate.action(
        &Action {
            session: "b",
            ..command(1)
        },
        10.,
        0.4
    ));
    assert!(!gate.start(0.4));
    assert!(gate.ready());
    assert!(gate.start(0.4));
    assert!(gate.action(
        &Action {
            session: "b",
            ..command(2)
        },
        10.,
        0.4
    ));
}

#[test]
fn hard_faults_never_wait_for_debounce() {
    for action in [
        command(2),
        command(4),
        Action {
            positions: &[f64::NAN],
            ..command(3)
        },
        Action {
            names: &["a", "a"],
            positions: &[1., 2.],
            ..command(3)
        },
        Action {
            stamp: 9.99,
            ..command(3)
        },
        Action {
            stamp: 10.51,
            ..command(3)
        },
    ] {
        let mut gate = running();
        assert!(!gate.action(&action, 10., 0.1));
        assert_eq!(gate.mode(), Mode::Degraded);
    }
}

#[test]
fn invalid_limits_are_rejected() {
    for value in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(
            ActionGate::new(Limits {
                max_jitter: value,
                ..Limits::default()
            })
            .is_err()
        );
    }
}
