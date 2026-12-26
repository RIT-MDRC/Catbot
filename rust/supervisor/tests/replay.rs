use pi_supervisor::{Action, ActionGate, Limits};
use serde_json::{Value, from_value, json};

fn apply(
    gate: &mut ActionGate,
    method: &str,
    args: Value,
) -> Result<Value, Box<dyn std::error::Error>> {
    Ok(match method {
        "probe" => {
            let [now] = from_value(args)?;
            json!(gate.probe(now))
        }
        "check" => {
            let [now] = from_value(args)?;
            json!(gate.check(now, true))
        }
        "heartbeat" => {
            let mut args = args;
            if let Some(fields) = args.as_array_mut().filter(|a| a.len() == 5) {
                fields.push(json!(""));
            }
            let (session, seq, degraded, id, now, detail): (String, u64, bool, u64, f64, String) =
                from_value(args)?;
            json!(gate.heartbeat(&session, seq, degraded, id, now, &detail))
        }
        "action" => {
            let (session, sequence, stamp, wall, now, names, positions): (
                String,
                u64,
                f64,
                f64,
                f64,
                Vec<String>,
                Vec<f64>,
            ) = from_value(args)?;
            let names: Vec<_> = names.iter().map(String::as_str).collect();
            json!(gate.action(
                &Action {
                    session: &session,
                    sequence,
                    stamp,
                    names: &names,
                    positions: &positions
                },
                wall,
                now
            ))
        }
        "ready" => {
            assert!(gate.ready());
            Value::Null
        }
        "start" => {
            let [now] = from_value(args)?;
            assert!(gate.start(now));
            Value::Null
        }
        "emergency" => {
            let [reason]: [String; 1] = from_value(args)?;
            gate.emergency(&reason);
            Value::Null
        }
        "recover" => {
            assert_eq!(args, json!([]));
            assert!(gate.recover());
            Value::Null
        }
        _ => return Err(format!("unknown gate operation {method}").into()),
    })
}

#[test]
fn frozen_python_events() -> Result<(), Box<dyn std::error::Error>> {
    let fixture: Value =
        serde_json::from_str(include_str!("../../../tests/fixtures/contract.json"))?;
    let traces = fixture["pi_ros"]["traces"]
        .as_array()
        .ok_or("missing traces")?;
    replay(traces, false)
}

#[test]
fn freshness_boundaries() -> Result<(), Box<dyn std::error::Error>> {
    let traces: Vec<Value> =
        serde_json::from_str(include_str!("../../../tests/fixtures/pi-boundaries.json"))?;
    assert_eq!(traces.len(), 40);
    replay(&traces, true)
}

fn replay(traces: &[Value], include_ack: bool) -> Result<(), Box<dyn std::error::Error>> {
    assert!(!traces.is_empty());
    for trace in traces {
        let name = &trace["name"];
        let inputs: Vec<(String, Value)> = from_value(trace["inputs"].clone())?;
        let outputs: Vec<[Value; 4]> = from_value(trace["outputs"].clone())?;
        assert!(!inputs.is_empty(), "{name}");
        assert_eq!(inputs.len(), outputs.len(), "{name}: output count");
        let mut limits = Limits::default();
        if let Some(rtt) = trace.get("max_rtt") {
            limits.max_rtt = from_value(rtt.clone())?;
        }
        let mut gate = ActionGate::new(limits)?;
        for (i, ((method, args), expected)) in inputs.into_iter().zip(outputs).enumerate() {
            let identity =
                (include_ack && method == "action").then(|| (args[0].clone(), args[1].clone()));
            let result = apply(&mut gate, &method, args)
                .map_err(|e| format!("{name} event {i} {method}: {e}"))?;
            let result = if let Some((session, sequence)) = identity {
                json!([session, sequence, result])
            } else {
                result
            };
            let actual = [
                result,
                json!(gate.mode().status()),
                json!(gate.reason()),
                json!(gate.last_rejection()),
            ];
            for (j, field) in ["result", "mode", "reason", "last_rejection"]
                .iter()
                .enumerate()
            {
                assert_eq!(
                    actual[j], expected[j],
                    "{name} event {i} {method} field {field}"
                );
            }
        }
    }
    Ok(())
}
