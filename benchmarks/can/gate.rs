//! Replay the same action gate events as the Python test, without ROS.
use pi_supervisor::{Action, ActionGate};
use std::io::{self, BufRead};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut gate = ActionGate::default();
    for line in io::stdin().lock().lines() {
        let line = line?;
        let mut words = line.split_whitespace();
        let op = words.next().ok_or("missing event")?;
        let now: f64 = words.next().ok_or("missing clock")?.parse()?;
        let accepted = match op {
            "link" => {
                let id = gate.probe(now);
                gate.heartbeat(
                    "session",
                    words.next().ok_or("heartbeat")?.parse()?,
                    false,
                    id,
                    now,
                    "",
                )
            }
            "enable" => gate.ready() && gate.start(now),
            "stop" => {
                gate.emergency("stop");
                false
            }
            "recover" => gate.recover(),
            "action" => {
                let sequence = words.next().ok_or("sequence")?.parse()?;
                let mut names = vec![];
                let mut positions = vec![];
                for pair in words {
                    let (name, value) = pair.split_once('=').ok_or("name=value")?;
                    names.push(name);
                    positions.push(value.parse()?);
                }
                gate.action(
                    &Action {
                        session: "session",
                        sequence,
                        stamp: now,
                        names: &names,
                        positions: &positions,
                    },
                    now,
                    now,
                )
            }
            _ => return Err("invalid gate event".into()),
        };
        println!("{} {}", u8::from(accepted), gate.mode().status());
    }
    Ok(())
}
