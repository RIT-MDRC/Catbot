use pi_contract::description::{protocol, resolve_mapping};
use serde_json::Value;
use std::{
    error::Error,
    io::Write,
    path::Path,
    process::{Command, Stdio},
};

const FOUNDATION: &str = "../../src/foundation/foundation";

#[test]
fn pi_configuration_uses_pinned_description() -> Result<(), Box<dyn Error>> {
    let base = Path::new(FOUNDATION);
    let hardware: Value = serde_json::from_slice(&std::fs::read(base.join("pinconfig.json"))?)?;
    let protocol = protocol::load_protocol(&base.join("hardware_protocol.json"))?;
    let common: Value = serde_json::from_str(protocol::DEFAULT_PROTOCOL)?;
    for (key, value) in common.as_object().ok_or("invalid protocol")? {
        assert_eq!(protocol[key], *value, "protocol.{key}");
    }
    let (mapping, _) = resolve_mapping(
        "../../src/catbot_description/catbot_description/default_mapping.json",
        "",
        "",
        "",
    )?;
    let mut axes = std::collections::HashSet::new();
    for name in mapping["actuator_names"]
        .as_array()
        .ok_or("missing names")?
    {
        let name = name.as_str().ok_or("invalid name")?;
        let motor = &hardware["odrive_motor"][name];
        let bus = motor["bus"].as_str().ok_or("missing bus")?;
        assert!(hardware["can_bus"].get(bus).is_some());
        assert!(axes.insert((bus, motor["axis_id"].as_u64().ok_or("invalid axis")?)));
    }
    Ok(())
}

#[test]
fn heartbeat_jsonl_python_rust_python() -> Result<(), Box<dyn Error>> {
    let writer = Command::new("python3")
        .current_dir(FOUNDATION)
        .args([
            "-c",
            r"
import tempfile, pathlib, types
from heartbeat_diagnostics import HeartbeatDiagnostics
with tempfile.TemporaryDirectory() as root:
    path = pathlib.Path(root) / 'heartbeat.jsonl'
    journal = HeartbeatDiagnostics(path, dict, host=dict)
    try:
        for now in (0, 5):
            journal.observe(types.SimpleNamespace(actuators=[]), {}, now)
        journal.queue.join()
    finally:
        journal.close()
    print(path.read_text(), end='')
",
        ])
        .output()?;
    assert!(
        writer.status.success(),
        "{}",
        String::from_utf8_lossy(&writer.stderr)
    );
    let mut output = Vec::new();
    for line in std::str::from_utf8(&writer.stdout)?.lines() {
        let record = pi_contract::decode_record(line)?;
        serde_json::to_writer(&mut output, &record)?;
        output.push(b'\n');
    }
    let mut reader = Command::new("python3")
        .args([
            "-c",
            r"
import json, sys
lines = sys.stdin.readlines()
assert len(lines) == 4
assert list(map(json.loads, lines[:2])) == list(map(json.loads, lines[2:]))
",
        ])
        .stdin(Stdio::piped())
        .spawn()?;
    {
        let mut pipe = reader.stdin.take().ok_or("no stdin")?;
        pipe.write_all(&writer.stdout)?;
        pipe.write_all(&output)?;
    }
    assert!(reader.wait()?.success());
    Ok(())
}

#[test]
fn shared_profile_matches_python_pi_projection() -> Result<(), Box<dyn Error>> {
    let output = Command::new("python3")
        .env(
            "PYTHONPATH",
            "../../src/foundation:../../src/catbot_description:../../src/catbot_description/test",
        )
        .args([
            "-c",
            r#"
import json
from mapping_fixture import profile_values
from catbot_description import load_profile
from foundation.configuration import profile_hardware
p = load_profile(profile_values())
c = {"can_bus":{"fixture_bus":{}}}
print(json.dumps([c,p,profile_hardware(c,p)]))
"#,
        ])
        .output()?;
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let (config, profile, expected): (Value, Value, Value) =
        serde_json::from_slice(&output.stdout)?;
    assert_eq!(pi_contract::profile_hardware(&config, &profile)?, expected);
    Ok(())
}

#[test]
fn invalid_motor_identity_cannot_select_an_axis() {
    use serde_json::json;

    let config = json!({"can_bus":{"can0":{}}});
    for motor in [
        json!({"bus":"can0","axisID":3,"axis_id":4}),
        json!({"bus":"can0"}),
        json!({"bus":"can0","axisID":-1}),
        json!({"bus":"can0","axisID":true}),
    ] {
        let profile = json!({
            "transmissions":{"rotary":{}},
            "joints":{"knee":{"mc":motor,"actuator_name":"left","transmission":"rotary",
                              "limits_deg":[-10,10]}}
        });
        let error = pi_contract::profile_hardware(&config, &profile);
        assert!(
            matches!(error,Err(pi_contract::description::Error::Invalid(field)) if field=="odrive_motor axis")
        );
    }
}

#[test]
fn reject_truncated_or_non_object_log_records() {
    for line in [r#"{"version":1,"axes":["#, "null", "[]", "{}{}"] {
        assert!(pi_contract::decode_record(line).is_err());
    }
}
