use serde_json::{Value, json};
use std::{
    error::Error,
    fs,
    path::{Path, PathBuf},
    process::{Command, Output},
};

const BASE: &str = "../../src/foundation/foundation";
type Test = Result<(), Box<dyn Error>>;
struct Fixture(PathBuf);
impl Fixture {
    fn new(name: &str) -> Result<Self, std::io::Error> {
        let dir = std::env::temp_dir().join(format!("pi-foundation-{}-{name}", std::process::id()));
        fs::create_dir(&dir)?;
        Ok(Self(dir))
    }
    fn check(&self, config: &Value, profile: Option<&Value>) -> Result<Output, Box<dyn Error>> {
        let path = self.0.join("devices.json");
        fs::write(&path, serde_json::to_vec(config)?)?;
        let mut command = Command::new(env!("CARGO_BIN_EXE_pi_foundation"));
        command
            .arg(path)
            .arg(Path::new(BASE).join("hardware_protocol.json"));
        if let Some(profile) = profile {
            let file = self.0.join("profile.json");
            fs::write(&file, serde_json::to_vec(profile)?)?;
            command.arg(file);
        }
        Ok(command.output()?)
    }
}
impl Drop for Fixture {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn fixture() -> Value {
    json!({
      "can_bus":{"fixture_bus":{"bus_config":{"channel":"vcan9","interface":"socketcan"}}},
      "actuator_motion_profile":{"joint":{"motor_turns_per_actuator_turn":4,"position_min":{"value":-10,"unit":"degrees"},"position_max":{"value":1,"unit":"motor_turns"},"trajectory_velocity":{"value":1,"unit":"degrees_per_second"},"trajectory_acceleration":{"value":1,"unit":"motor_turns_per_second_squared"}}},
      "odrive_motor":{"left":{"bus":"fixture_bus","axis_id":3,"input_mode":1,"control_mode":2},"right":{"bus":"fixture_bus","axis_id":4,"input_mode":1,"control_mode":2}},
      "actuator":{"z":{"profile":"joint","motor":"right"},"a":{"profile":"joint","motor":"left"}}
    })
}

#[test]
fn edits_take_effect_without_recompile_and_preserve_order() -> Test {
    let f = Fixture::new("edit")?;
    let mut data = fixture();
    for axis in [4, 19] {
        data["odrive_motor"]["right"]["axis_id"] = json!(axis);
        let out = f.check(&data, None)?;
        assert!(
            out.status.success(),
            "{:?}",
            String::from_utf8_lossy(&out.stderr)
        );
        assert_eq!(
            String::from_utf8(out.stdout)?,
            format!("z vcan9 {axis} joint\na vcan9 3 joint\n")
        );
    }
    Ok(())
}

#[test]
fn rejected_overrides_return_no_partial_plan() -> Test {
    let f = Fixture::new("invalid")?;
    for (path, value) in [
        ("/odrive_motor/right/axis_id", json!(3)),
        ("/odrive_motor/right/axis_id", json!(64)),
        ("/odrive_motor/right/axis_id", json!(false)),
        ("/odrive_motor/right/input_mode", json!(255)),
        ("/odrive_motor/right/bus", json!("missing")),
        ("/actuator/a/profile", json!("missing")),
        ("/actuator/a/motor", json!("right")),
        (
            "/actuator_motion_profile/joint/position_min/value",
            json!(91),
        ),
        (
            "/actuator_motion_profile/joint/trajectory_velocity/value",
            json!(-1),
        ),
        (
            "/actuator_motion_profile/joint/trajectory_acceleration/unit",
            json!("degrees"),
        ),
        (
            "/actuator_motion_profile/joint/motor_turns_per_actuator_turn",
            json!(0),
        ),
    ] {
        let mut data = fixture();
        *data.pointer_mut(path).ok_or("missing fixture field")? = value;
        let out = f.check(&data, None)?;
        assert!(!out.status.success() && out.stdout.is_empty(), "{path}");
    }
    Ok(())
}

#[test]
fn profile_order_matches_python() -> Test {
    let f = Fixture::new("profile")?;
    let hardware = json!({"can_bus":fixture()["can_bus"]});
    let output = Command::new("python3")
        .env(
            "PYTHONPATH",
            "../../src/foundation:../../src/catbot_description:../../src/catbot_description/test",
        )
        .args([
            "-c",
            r#"
import json,sys
from foundation.configuration import profile_hardware
from mapping_fixture import profile_values
from catbot_description import load_profile
raw = profile_values()
hw = profile_hardware(json.loads(sys.argv[1]), load_profile(raw))
print(json.dumps([raw, [[name, m["axis_id"]] for name,m in hw["odrive_motor"].items()]]))
"#,
            &hardware.to_string(),
        ])
        .output()?;
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let (profile, expected): (Value, Vec<(String, u8)>) = serde_json::from_slice(&output.stdout)?;
    let out = f.check(&hardware, Some(&profile))?;
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let lines: Vec<_> = expected
        .iter()
        .map(|(name, id)| format!("{name} vcan9 {id} {name}"))
        .collect();
    assert_eq!(String::from_utf8(out.stdout)?.trim_end(), lines.join("\n"));
    Ok(())
}
