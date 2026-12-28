//! Nonblocking handoff from ROS service callbacks to the control worker.
use crate::feedback::Fault;
use std::sync::mpsc::{SyncSender, TrySendError};

/// A failed handoff leaves the worker's original service deadline in force.
/// Diagnostics stay off the ROS wire.
pub fn deliver<T>(sender: &SyncSender<T>, reply: T, report: impl FnOnce(&'static str)) {
    match sender.try_send(reply) {
        Ok(()) => (),
        Err(TrySendError::Full(_)) => report("supervisor reply queue full"),
        Err(TrySendError::Disconnected(_)) => report("supervisor worker disconnected"),
    }
}

/// Keep local diagnostic context out of the compatibility field.
#[must_use]
pub fn readiness_reason(fault: Option<&Fault>) -> String {
    fault.map(Fault::status).unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::mpsc::sync_channel;

    #[test]
    fn delayed_full_and_closed() {
        let (tx, rx) = sync_channel(1);
        let mut diagnostics = Vec::new();
        deliver(&tx, 1, |m| diagnostics.push(m));
        deliver(&tx, 2, |m| diagnostics.push(m));
        assert_eq!(rx.try_recv(), Ok(1));
        assert!(rx.try_recv().is_err());
        drop(rx);
        deliver(&tx, 3, |m| diagnostics.push(m));
        assert_eq!(
            diagnostics,
            [
                "supervisor reply queue full",
                "supervisor worker disconnected"
            ]
        );
    }

    #[test]
    fn wire_reasons_are_stable() {
        assert_eq!(readiness_reason(None), "");
        for (fault, expected) in [
            (Fault::MissingHealth, "Pi health not sampled"),
            (Fault::StaleHealth, "Pi health sample stale"),
            (
                Fault::Health("sensor".into()),
                "Pi health unavailable: sensor",
            ),
            (Fault::Network, "Pi network interface is not up"),
            (
                Fault::Temperature,
                "Pi temperature exceeds limit or is unknown",
            ),
            (Fault::StaleBody, "Foundation state stream stale"),
            (
                Fault::Roster,
                "Foundation requires the complete actuator state roster",
            ),
            (
                Fault::Heartbeat("flk".into()),
                "Foundation actuator heartbeat unavailable: flk",
            ),
            (
                Fault::Controller("flk".into()),
                "Foundation actuator fault: flk",
            ),
            (
                Fault::Disarmed("flk".into()),
                "Foundation actuator not ready: flk",
            ),
            (Fault::StaleAngles, "Measured actuator angle stream stale"),
            (
                Fault::Angle("flk".into()),
                "Invalid measured actuator angle: flk",
            ),
            (
                Fault::Hold("flk".into()),
                "Startup hold differs from measured angle: flk",
            ),
        ] {
            assert_eq!(readiness_reason(Some(&fault)), expected);
        }
    }
}
