//! Native policy inference worker.
//!
//! A drop-in replacement for `catbot_policy.worker` (the Python worker):
//! same JSON-lines protocol (version 1), same bundle format, same
//! PolicyRuntime step semantics — observation assembly, action smoothing,
//! startup blend, gait state, acknowledgement-gated history commit — with
//! the actor executed by ONNX Runtime from the bundle's `policy.onnx`
//! instead of TorchScript. PolicyRuntime's validation is mirrored so a
//! bundle one worker accepts is accepted (and rejected) by the other;
//! the only intentional differences are that this worker requires the
//! ONNX policy file (re-export older bundles with deployment.py) and is
//! CPU-only.

use std::collections::BTreeMap;
use std::io::{BufRead, BufReader, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{channel, Receiver, RecvTimeoutError, Sender};
use std::time::{Duration, Instant};

use ort::session::Session;
use ort::value::Tensor;
use serde_json::{json, Value};
use sha2::{Digest, Sha256};

const VERSION: i64 = 1;
const MAX_LINE_BYTES: usize = 131_072;
const OBSERVATION_DIMENSION: usize = 90;

/// (name, size) in observation order; mirrors catbot_policy.protocol.
const OBSERVATION_FIELDS: [(&str, usize); 16] = [
    ("base_height_quaternion", 5),
    ("heading_linear_velocity", 3),
    ("base_angular_velocity", 3),
    ("joint_positions", 12),
    ("joint_velocities", 12),
    ("command", 3),
    ("previous_action", 12),
    ("previous_action_delta", 12),
    ("normalized_air_time", 4),
    ("previous_contact", 4),
    ("has_stance", 4),
    ("gait_sin", 1),
    ("gait_cos", 1),
    ("gait_blend", 1),
    ("motion_travel", 12),
    ("motion_progress", 1),
];

const ACTION_NAMES: [&str; 12] = [
    "fl_hip_abduction",
    "fl_hip_flexion",
    "fl_knee",
    "fr_hip_abduction",
    "fr_hip_flexion",
    "fr_knee",
    "rl_hip_abduction",
    "rl_hip_flexion",
    "rl_knee",
    "rr_hip_abduction",
    "rr_hip_flexion",
    "rr_knee",
];

type Failure = Box<dyn std::error::Error + Send + Sync>;

/// The node's side of one step: publish the action and report whether it
/// was published (history commits) or discarded (history untouched).
type Publish<'a> = dyn FnMut(&[String], &[f32; 12], f64) -> Result<bool, Failure> + 'a;

fn fail<T>(message: impl Into<String>) -> Result<T, Failure> {
    Err(message.into().into())
}

/// Seconds from CLOCK_MONOTONIC: the same clock Python's time.monotonic()
/// reads on Linux, so node-stamped feedback times compare directly.
fn monotonic_seconds() -> f64 {
    let mut time = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    unsafe {
        libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut time);
    }
    time.tv_sec as f64 + time.tv_nsec as f64 * 1e-9
}

fn cpu_seconds() -> f64 {
    let mut time = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    unsafe {
        libc::clock_gettime(libc::CLOCK_PROCESS_CPUTIME_ID, &mut time);
    }
    time.tv_sec as f64 + time.tv_nsec as f64 * 1e-9
}

fn peak_rss_kib() -> u64 {
    let mut usage: libc::rusage = unsafe { std::mem::zeroed() };
    unsafe {
        libc::getrusage(libc::RUSAGE_SELF, &mut usage);
    }
    usage.ru_maxrss.max(0) as u64
}

fn sha256_file(path: &Path) -> Result<String, Failure> {
    let bytes = std::fs::read(path)?;
    let mut hasher = Sha256::new();
    hasher.update(&bytes);
    Ok(format!("{:x}", hasher.finalize()))
}

fn is_hex_digest(value: &Value) -> bool {
    value
        .as_str()
        .is_some_and(|text| text.len() == 64 && text.bytes().all(|b| b.is_ascii_hexdigit()))
}

/// One finite JSON number as f32. Booleans count only where the Python
/// validators allow them (contact/stance fields), mapping to 1.0/0.0.
fn finite_f32(value: &Value, name: &str, allow_bool: bool) -> Result<f32, Failure> {
    match value {
        Value::Bool(flag) if allow_bool => Ok(if *flag { 1.0 } else { 0.0 }),
        Value::Number(number) => match number.as_f64() {
            Some(raw) if raw.is_finite() => Ok(raw as f32),
            _ => fail(format!("{name} must contain finite numeric values")),
        },
        _ => fail(format!("{name} must contain finite numeric values")),
    }
}

fn finite_list(
    value: &Value,
    size: usize,
    name: &str,
    allow_bool: bool,
) -> Result<Vec<f32>, Failure> {
    let items = value
        .as_array()
        .filter(|items| items.len() == size)
        .ok_or_else(|| format!("{name} must contain {size} values"))?;
    items
        .iter()
        .map(|item| finite_f32(item, name, allow_bool))
        .collect()
}

fn finite_f64(value: &Value, name: &str) -> Result<f64, Failure> {
    match value {
        Value::Number(number) => match number.as_f64() {
            Some(raw) if raw.is_finite() => Ok(raw),
            _ => fail(format!("Invalid {name}")),
        },
        _ => fail(format!("Invalid {name}")),
    }
}

// ---------------------------------------------------------------------------
// Actuator mapping (mirrors runtime.ActuatorMapping + validate_mapping)

struct Mapping {
    names: Vec<String>,
    signs: [f32; 12],
    offsets: [f32; 12],
    minimum: [f32; 12],
    maximum: [f32; 12],
    metadata: Value,
}

fn load_mapping(path: Option<&Path>) -> Result<Mapping, Failure> {
    let text = match path {
        Some(path) => std::fs::read_to_string(path)?,
        None => include_str!("../../catbot_policy/default_mapping.json").to_string(),
    };
    let data: Value = serde_json::from_str(&text)?;
    let object = data
        .as_object()
        .ok_or("Mapping must contain 12 unique actuator names")?;
    let names: Vec<String> = object
        .get("actuator_names")
        .and_then(Value::as_array)
        .filter(|names| names.len() == 12)
        .ok_or("Mapping must contain 12 unique actuator names")?
        .iter()
        .map(|name| {
            name.as_str()
                .filter(|name| !name.trim().is_empty())
                .map(str::to_string)
                .ok_or_else(|| "Mapping must contain 12 unique actuator names".into())
        })
        .collect::<Result<_, Failure>>()?;
    let mut unique = names.clone();
    unique.sort();
    unique.dedup();
    if unique.len() != 12 {
        return fail("Mapping must contain 12 unique actuator names");
    }
    let field = |key: &str| -> Result<[f32; 12], Failure> {
        let value = object
            .get(key)
            .ok_or(format!("Missing mapping field {key}"))?;
        finite_list(value, 12, key, false)?
            .try_into()
            .map_err(|_| format!("{key} must contain 12 values").into())
    };
    let signs = field("signs")?;
    if signs.iter().any(|value| *value != -1.0 && *value != 1.0) {
        return fail("Mapping signs must be +1 or -1");
    }
    let minimum = field("minimum_degrees")?;
    let maximum = field("maximum_degrees")?;
    if minimum
        .iter()
        .zip(maximum.iter())
        .any(|(low, high)| low >= high)
    {
        return fail("Mapping minimum must be below maximum");
    }
    Ok(Mapping {
        names,
        signs,
        offsets: field("offsets_degrees")?,
        minimum,
        maximum,
        metadata: data,
    })
}

impl Mapping {
    /// Model radians -> clamped hardware degrees (runtime convert()).
    fn convert(&self, radians: &[f32; 12]) -> [f32; 12] {
        let mut degrees = [0.0f32; 12];
        for index in 0..12 {
            let converted = radians[index].to_degrees() * self.signs[index] + self.offsets[index];
            degrees[index] = converted.clamp(self.minimum[index], self.maximum[index]);
        }
        degrees
    }
}

// ---------------------------------------------------------------------------
// Feedback snapshot (mirrors protocol.validate_feedback)

#[derive(Clone, Default)]
struct Feedback {
    base_height_quaternion: [f32; 5],
    heading_linear_velocity: [f32; 3],
    base_angular_velocity: [f32; 3],
    joint_positions: [f32; 12],
    joint_velocities: [f32; 12],
    normalized_air_time: [f32; 4],
    previous_contact: [f32; 4],
    has_stance: [f32; 4],
    motion_travel: [f32; 12],
    motion_progress: f32,
}

fn parse_feedback(value: &Value) -> Result<Feedback, Failure> {
    let object = value
        .as_object()
        .ok_or("Feedback must be a named snapshot")?;
    let list = |name: &str, size: usize| -> Result<Vec<f32>, Failure> {
        let raw = object
            .get(name)
            .ok_or(format!("Missing feedback field {name}"))?;
        finite_list(raw, size, name, false)
    };
    let flags = |name: &str| -> Result<Vec<f32>, Failure> {
        let raw = object
            .get(name)
            .ok_or(format!("Missing feedback field {name}"))?;
        finite_list(raw, 4, name, true)
    };
    let progress_raw = object
        .get("motion_progress")
        .ok_or("Missing feedback field motion_progress")?;
    Ok(Feedback {
        base_height_quaternion: list("base_height_quaternion", 5)?.try_into().unwrap(),
        heading_linear_velocity: list("heading_linear_velocity", 3)?.try_into().unwrap(),
        base_angular_velocity: list("base_angular_velocity", 3)?.try_into().unwrap(),
        joint_positions: list("joint_positions", 12)?.try_into().unwrap(),
        joint_velocities: list("joint_velocities", 12)?.try_into().unwrap(),
        normalized_air_time: list("normalized_air_time", 4)?.try_into().unwrap(),
        previous_contact: flags("previous_contact")?.try_into().unwrap(),
        has_stance: flags("has_stance")?.try_into().unwrap(),
        motion_travel: list("motion_travel", 12)?.try_into().unwrap(),
        motion_progress: finite_f32(progress_raw, "motion_progress", false)?,
    })
}

// ---------------------------------------------------------------------------
// Bundle metadata validation (mirrors runtime.validate_metadata, except the
// PyTorch version equality check: this worker has no PyTorch. The ONNX
// policy hash below is its equivalent integrity anchor.)

struct Settings {
    action_smoothing: f64,
    trot_speed: f64,
    bound_speed: f64,
    gait_transition_seconds: f64,
    startup_blend_steps: i64,
}

struct Contract {
    dt: f64,
    ranges: [[f32; 2]; 12],
}

fn canonical(value: &Value) -> String {
    // serde_json::Value maps are BTreeMaps, so serialization is already
    // key-sorted like the Python json.dumps(..., sort_keys=True) check.
    serde_json::to_string(value).unwrap_or_default()
}

fn validate_metadata(metadata: &Value) -> Result<(Contract, Settings), Failure> {
    let object = metadata
        .as_object()
        .ok_or("Malformed policy bundle metadata")?;
    let get = |key: &str| object.get(key).ok_or("Malformed policy bundle metadata");
    if get("schema_version")?.as_i64() != Some(1) {
        return fail("Unsupported policy bundle schema");
    }
    let version = get("torch_version")?
        .as_str()
        .filter(|text| !text.trim().is_empty())
        .ok_or("Invalid policy PyTorch version")?;
    let _ = version;
    for key in ["model_sha256", "policy_sha256"] {
        if !is_hex_digest(get(key)?) {
            return fail(format!("Invalid {key}"));
        }
    }
    let contract = get("policy_contract")?
        .as_object()
        .ok_or("Malformed policy bundle metadata")?;
    let cget = |key: &str| contract.get(key).ok_or("Malformed policy bundle metadata");
    let observations: Vec<Value> = OBSERVATION_FIELDS
        .iter()
        .map(|(name, size)| json!({"name": name, "size": size}))
        .collect();
    let expected: BTreeMap<&str, Value> = BTreeMap::from([
        ("version", json!(3)),
        ("observations", Value::Array(observations)),
        ("observation_dimension", json!(OBSERVATION_DIMENSION)),
        ("actions", json!(ACTION_NAMES)),
        (
            "joint_order",
            Value::Array(
                std::iter::once(json!("base_free"))
                    .chain(ACTION_NAMES.iter().map(|name| json!(name)))
                    .collect(),
            ),
        ),
        ("nq", json!(19)),
        ("nv", json!(18)),
        ("commands", json!(["forward_mps", "left_mps", "yaw_radps"])),
    ]);
    for (key, want) in expected {
        if canonical(cget(key)?) != canonical(&want) {
            return fail("Incompatible policy observation/action contract");
        }
    }
    let raw_ranges = cget("control_ranges")?
        .as_array()
        .filter(|ranges| ranges.len() == 12)
        .ok_or("Expected 12 actuator control ranges")?;
    let mut ranges = [[0.0f32; 2]; 12];
    for (index, limits) in raw_ranges.iter().enumerate() {
        let pair = finite_list(limits, 2, "control range", false)?;
        if pair[0] > pair[1] {
            return fail("Control ranges must be ordered");
        }
        ranges[index] = [pair[0], pair[1]];
    }
    let derived_locked: Vec<i64> = ranges
        .iter()
        .enumerate()
        .filter(|(_, pair)| pair[0] == pair[1])
        .map(|(index, _)| index as i64)
        .collect();
    let locked: Vec<i64> = cget("locked_channels")?
        .as_array()
        .ok_or("Locked channels do not match control ranges")?
        .iter()
        .map(|value| {
            value
                .as_i64()
                .ok_or("Locked channels do not match control ranges")
        })
        .collect::<Result<_, _>>()?;
    if locked != derived_locked {
        return fail("Locked channels do not match control ranges");
    }
    let dt = finite_f64(cget("control_timestep")?, "policy timing")?;
    let settings_object = get("settings")?
        .as_object()
        .ok_or("Malformed policy bundle metadata")?;
    let setting = |name: &str| -> Result<f64, Failure> {
        let value = settings_object
            .get(name)
            .ok_or(format!("Invalid deployment setting: {name}"))?;
        finite_f64(value, name).map_err(|_| format!("Invalid deployment setting: {name}").into())
    };
    let settings = Settings {
        action_smoothing: setting("action_smoothing")?,
        trot_speed: setting("trot_speed")?,
        bound_speed: setting("bound_speed")?,
        gait_transition_seconds: setting("gait_transition_seconds")?,
        startup_blend_steps: match settings_object.get("startup_blend_steps") {
            None => 0,
            Some(value) => value
                .as_i64()
                .filter(|steps| *steps >= 0)
                .ok_or("Invalid deployment setting: startup_blend_steps")?,
        },
    };
    let air_time_limit = setting("air_time_limit")?;
    if dt <= 0.0
        || !(0.0..1.0).contains(&settings.action_smoothing)
        || !(0.0 <= settings.trot_speed && settings.trot_speed < settings.bound_speed)
        || settings.gait_transition_seconds <= 0.0
        || air_time_limit <= 0.0
    {
        return fail("Invalid policy timing, smoothing, or gait settings");
    }
    Ok((Contract { dt, ranges }, settings))
}

// ---------------------------------------------------------------------------
// Policy runtime (mirrors runtime.PolicyRuntime)

struct Runtime {
    metadata: Value,
    mapping: Mapping,
    session: Session,
    dt: f64,
    center: [f32; 12],
    half_range: [f32; 12],
    settings: Settings,
    command: [f32; 3],
    previous_action: [f32; 12],
    previous_action_delta: [f32; 12],
    gait_phase: f64,
    gait_blend: f64,
    feedback: Option<Feedback>,
    feedback_received: f64,
    feedback_timeout: f64,
    startup_action: [f32; 12],
    startup_step: Option<i64>,
    last_inference_seconds: f64,
}

impl Runtime {
    fn load(
        bundle: &Path,
        mapping_path: Option<&Path>,
        feedback_timeout: f64,
        device: &str,
    ) -> Result<Self, Failure> {
        if !feedback_timeout.is_finite() || feedback_timeout <= 0.0 {
            return fail("feedback_timeout must be finite and positive");
        }
        if device.starts_with("cuda") {
            return fail(
                "The Rust policy worker is CPU-only; keep policy_worker_backend=python \
                 for CUDA bundles, or launch it with a CPU device",
            );
        }
        if device != "cpu" {
            return fail("policy_device must be cpu or cuda[:index]");
        }
        let metadata: Value =
            serde_json::from_str(&std::fs::read_to_string(bundle.join("policy.json"))?)?;
        let (contract, settings) = validate_metadata(&metadata)?;
        if sha256_file(&bundle.join("policy.pt"))?
            != metadata["policy_sha256"].as_str().unwrap_or("")
        {
            return fail("Policy checksum does not match metadata");
        }
        let onnx_digest = metadata
            .get("policy_onnx_sha256")
            .filter(|value| is_hex_digest(value))
            .ok_or(
                "Bundle has no verified ONNX policy; re-export it with deployment.py \
                 or use the Python worker",
            )?;
        if sha256_file(&bundle.join("policy.onnx"))? != onnx_digest.as_str().unwrap_or("") {
            return fail("ONNX policy checksum does not match metadata");
        }
        let mapping = load_mapping(mapping_path)?;
        let mut builder = Session::builder()?;
        builder = builder.with_intra_threads(1)?;
        let session = builder.commit_from_file(bundle.join("policy.onnx"))?;
        let mut runtime = Runtime {
            metadata,
            mapping,
            session,
            dt: contract.dt,
            center: contract.ranges.map(|pair| (pair[0] + pair[1]) / 2.0),
            half_range: contract.ranges.map(|pair| (pair[1] - pair[0]) / 2.0),
            settings,
            command: [0.0; 3],
            previous_action: [0.0; 12],
            previous_action_delta: [0.0; 12],
            gait_phase: 0.0,
            gait_blend: 0.0,
            feedback: None,
            feedback_received: f64::NEG_INFINITY,
            feedback_timeout,
            startup_action: [0.0; 12],
            startup_step: None,
            last_inference_seconds: 0.0,
        };
        // Same load-time probe as PolicyRuntime: one zero-observation run
        // whose output must be 12 finite actions.
        let action = runtime.run_actor(&[0.0; OBSERVATION_DIMENSION])?;
        runtime.validate_action(&action)?;
        Ok(runtime)
    }

    fn run_actor(
        &mut self,
        observation: &[f32; OBSERVATION_DIMENSION],
    ) -> Result<Vec<f32>, Failure> {
        let tensor = Tensor::from_array(([1, OBSERVATION_DIMENSION], observation.to_vec()))?;
        let outputs = self.session.run(ort::inputs![tensor])?;
        let (_, values) = outputs[0].try_extract_tensor::<f32>()?;
        Ok(values.to_vec())
    }

    fn validate_action(&self, action: &[f32]) -> Result<(), Failure> {
        if action.len() != 12 || action.iter().any(|value| !value.is_finite()) {
            return fail("Policy must return 12 finite actions with shape (1, 12)");
        }
        Ok(())
    }

    fn set_command(&mut self, value: &Value) -> Result<(), Failure> {
        let command = finite_list(value, 3, "velocity command", false)?;
        self.command = [command[0], command[1], command[2]];
        Ok(())
    }

    fn update_feedback(&mut self, feedback: Feedback, received: f64) {
        self.feedback = Some(feedback);
        self.feedback_received = received;
    }

    fn observation(&self) -> Result<[f32; OBSERVATION_DIMENSION], Failure> {
        let feedback = self.feedback.as_ref().ok_or("No valid feedback")?;
        let mut buffer = [0.0f32; OBSERVATION_DIMENSION];
        let mut offset = 0;
        let mut fill = |values: &[f32]| {
            buffer[offset..offset + values.len()].copy_from_slice(values);
            offset += values.len();
        };
        fill(&feedback.base_height_quaternion);
        fill(&feedback.heading_linear_velocity);
        fill(&feedback.base_angular_velocity);
        fill(&feedback.joint_positions);
        fill(&feedback.joint_velocities);
        fill(&self.command);
        fill(&self.previous_action);
        fill(&self.previous_action_delta);
        fill(&feedback.normalized_air_time);
        fill(&feedback.previous_contact);
        fill(&feedback.has_stance);
        fill(&[(2.0 * std::f64::consts::PI * self.gait_phase).sin() as f32]);
        fill(&[(2.0 * std::f64::consts::PI * self.gait_phase).cos() as f32]);
        fill(&[self.gait_blend as f32]);
        fill(&feedback.motion_travel);
        fill(&[feedback.motion_progress]);
        debug_assert_eq!(offset, OBSERVATION_DIMENSION);
        Ok(buffer)
    }

    fn seed_startup(&mut self) {
        let positions = self
            .feedback
            .as_ref()
            .expect("startup seeding requires feedback")
            .joint_positions;
        for index in 0..12 {
            let span = if self.half_range[index] > 0.0 {
                self.half_range[index]
            } else {
                1.0
            };
            let seeded = ((positions[index] - self.center[index]) / span).clamp(-1.0, 1.0);
            self.startup_action[index] = if self.half_range[index] > 0.0 {
                seeded
            } else {
                0.0
            };
        }
        self.previous_action = self.startup_action;
        self.previous_action_delta = [0.0; 12];
        self.startup_step = Some(0);
    }

    /// Publish one action through `publish`; commit history only when it
    /// reports the action as published. Returns whether it published.
    fn step(&mut self, now: f64, publish: &mut Publish<'_>) -> Result<bool, Failure> {
        if self.feedback.is_none()
            || !(0.0..=self.feedback_timeout).contains(&(now - self.feedback_received))
        {
            return Ok(false);
        }
        if self.settings.startup_blend_steps > 0 && self.startup_step.is_none() {
            self.seed_startup();
        }
        let observation = self.observation()?;
        let started = Instant::now();
        let raw = self.run_actor(&observation)?;
        self.last_inference_seconds = started.elapsed().as_secs_f64();
        self.validate_action(&raw)?;
        let smoothing = self.settings.action_smoothing as f32;
        let mut action = [0.0f32; 12];
        for index in 0..12 {
            let blended = smoothing * self.previous_action[index]
                + (1.0 - smoothing) * raw[index].clamp(-1.0, 1.0);
            action[index] = if self.half_range[index] > 0.0 {
                blended
            } else {
                0.0
            };
        }
        if let Some(step) = self.startup_step {
            if step < self.settings.startup_blend_steps {
                let weight = 0.5
                    - 0.5
                        * (std::f64::consts::PI * step as f64
                            / self.settings.startup_blend_steps as f64)
                            .cos();
                for index in 0..12 {
                    action[index] = self.startup_action[index]
                        + weight as f32 * (action[index] - self.startup_action[index]);
                }
            }
        }
        let mut radians = [0.0f32; 12];
        for index in 0..12 {
            radians[index] = self.center[index] + action[index] * self.half_range[index];
        }
        let targets = self.mapping.convert(&radians);
        if !publish(&self.mapping.names, &targets, self.last_inference_seconds)? {
            return Ok(false);
        }
        if let Some(step) = self.startup_step {
            if step < self.settings.startup_blend_steps {
                self.startup_step = Some(step + 1);
            }
        }
        for index in 0..12 {
            self.previous_action_delta[index] = action[index] - self.previous_action[index];
        }
        self.previous_action = action;
        let command = self.command.map(|value| value as f64);
        let target_blend = ((command[0].abs() - self.settings.trot_speed)
            / (self.settings.bound_speed - self.settings.trot_speed))
            .clamp(0.0, 1.0);
        let limit = self.dt / self.settings.gait_transition_seconds;
        self.gait_blend += (target_blend - self.gait_blend).clamp(-limit, limit);
        let moving = command[0].hypot(command[1]) > 0.1 || command[2].abs() > 0.1;
        if moving {
            self.gait_phase = (self.gait_phase + self.dt * (1.5 + 0.5 * self.gait_blend)) % 1.0;
        }
        Ok(true)
    }
}

// ---------------------------------------------------------------------------
// JSON-lines protocol and entry point (mirrors worker.py)

struct Args {
    bundle: Option<PathBuf>,
    preflight: bool,
    mapping: Option<PathBuf>,
    device: String,
    feedback_timeout: f64,
    ack_timeout: f64,
}

fn parse_args() -> Result<Args, Failure> {
    let mut args = Args {
        bundle: None,
        preflight: false,
        mapping: None,
        device: "cpu".to_string(),
        feedback_timeout: 0.25,
        ack_timeout: 2.0,
    };
    let mut iterator = std::env::args().skip(1);
    while let Some(argument) = iterator.next() {
        let mut value = |name: &str| -> Result<String, Failure> {
            iterator
                .next()
                .ok_or_else(|| format!("Missing value for {name}").into())
        };
        match argument.as_str() {
            "--bundle" => args.bundle = Some(PathBuf::from(value("--bundle")?)),
            "--preflight" => args.preflight = true,
            "--mapping" => args.mapping = Some(PathBuf::from(value("--mapping")?)),
            "--device" => args.device = value("--device")?,
            "--torch-compatibility" => {
                let choice = value("--torch-compatibility")?;
                if !["auto", "exact", "load"].contains(&choice.as_str()) {
                    return fail(format!("Invalid --torch-compatibility choice: {choice}"));
                }
            }
            "--feedback-timeout" => args.feedback_timeout = value("--feedback-timeout")?.parse()?,
            "--ack-timeout" => args.ack_timeout = value("--ack-timeout")?.parse()?,
            other => return fail(format!("Unknown argument: {other}")),
        }
    }
    if !args.ack_timeout.is_finite() || args.ack_timeout <= 0.0 {
        return fail("--ack-timeout must be finite and positive");
    }
    Ok(args)
}

enum Line {
    Text(String),
    Closed,
    Invalid(String),
}

fn spawn_reader(sender: Sender<Line>) {
    std::thread::spawn(move || {
        let stdin = std::io::stdin();
        let mut reader = BufReader::new(stdin.lock());
        loop {
            let mut buffer = Vec::new();
            match reader.read_until(b'\n', &mut buffer) {
                Ok(0) => {
                    let _ = sender.send(Line::Closed);
                    return;
                }
                Ok(_) => {
                    if buffer.len() > MAX_LINE_BYTES || !buffer.ends_with(b"\n") {
                        let _ = sender.send(Line::Invalid(
                            "Invalid or oversized policy request".to_string(),
                        ));
                        return;
                    }
                    match String::from_utf8(buffer) {
                        Ok(text) => {
                            if sender.send(Line::Text(text)).is_err() {
                                return;
                            }
                        }
                        Err(error) => {
                            let _ = sender.send(Line::Invalid(error.to_string()));
                            return;
                        }
                    }
                }
                Err(error) => {
                    let _ = sender.send(Line::Invalid(error.to_string()));
                    return;
                }
            }
        }
    });
}

struct Protocol {
    output: BufWriter<std::io::Stdout>,
    lines: Receiver<Line>,
}

impl Protocol {
    fn send(&mut self, message: Value) -> Result<(), Failure> {
        let line = serde_json::to_string(&message)?;
        if line.len() + 1 > MAX_LINE_BYTES {
            return fail("Policy response exceeds protocol limit");
        }
        self.output.write_all(line.as_bytes())?;
        self.output.write_all(b"\n")?;
        self.output.flush()?;
        Ok(())
    }

    fn receive(&self, timeout: Option<Duration>) -> Result<Option<Value>, Failure> {
        let line = match timeout {
            Some(limit) => match self.lines.recv_timeout(limit) {
                Ok(line) => line,
                Err(RecvTimeoutError::Timeout) => {
                    return fail("ROS publication acknowledgement timed out")
                }
                Err(RecvTimeoutError::Disconnected) => Line::Closed,
            },
            None => match self.lines.recv() {
                Ok(line) => line,
                Err(_) => Line::Closed,
            },
        };
        match line {
            Line::Closed => Ok(None),
            Line::Invalid(message) => fail(message),
            Line::Text(text) => {
                let value: Value = serde_json::from_str(&text)?;
                if !value.is_object()
                    || value.get("version").and_then(Value::as_i64) != Some(VERSION)
                {
                    return fail("Unsupported policy protocol");
                }
                Ok(Some(value))
            }
        }
    }
}

/// The worker links ONNX Runtime dynamically (ort's load-dynamic), so
/// the build needs no downloaded binaries; at runtime the library comes
/// from CATBOT_ONNXRUNTIME_LIB when set, else the loader's usual search
/// (a system install, or LD_LIBRARY_PATH). On the Jetson this is the
/// platform's ONNX Runtime; in development it is the pip wheel's.
fn init_onnx_runtime() {
    if let Ok(path) = std::env::var("CATBOT_ONNXRUNTIME_LIB") {
        let _ = ort::init_from(path);
    }
}

fn run() -> Result<(), Failure> {
    init_onnx_runtime();
    let args = parse_args()?;
    let (sender, receiver) = channel();
    spawn_reader(sender);
    let mut protocol = Protocol {
        output: BufWriter::new(std::io::stdout()),
        lines: receiver,
    };
    if args.preflight {
        // Loading the runtime environment is this worker's allocation
        // check; the supervisor's compute probe stays on the Python path.
        let _ = ort::init().with_name("catbot-policy-worker").commit();
        protocol.send(json!({
            "version": VERSION,
            "type": "preflight",
            "available": true,
            "device": args.device,
        }))?;
        return Ok(());
    }
    let bundle = args
        .bundle
        .ok_or("--bundle is required unless --preflight is selected")?;
    let mut runtime = Runtime::load(
        &bundle,
        args.mapping.as_deref(),
        args.feedback_timeout,
        &args.device,
    )?;
    protocol.send(json!({
        "version": VERSION,
        "type": "ready",
        "verified": true,
        "bundle_id": runtime.metadata["policy_sha256"],
        "dt": runtime.dt,
        "device": args.device,
        "metadata": runtime.metadata,
        "mapping": runtime.mapping.metadata,
        "worker_version": format!("rust {}", env!("CARGO_PKG_VERSION")),
    }))?;
    loop {
        let Some(request) = protocol.receive(None)? else {
            return Ok(());
        };
        if request.get("type").and_then(Value::as_str) != Some("step") {
            return fail("Expected a step request");
        }
        let identity = request.get("id").cloned().ok_or("Missing step id")?;
        let received = request
            .get("feedback_received")
            .and_then(Value::as_f64)
            .ok_or("Missing feedback_received")?;
        let now = monotonic_seconds();
        if !received.is_finite() || !(0.0..=runtime.feedback_timeout).contains(&(now - received)) {
            protocol.send(json!({
                "version": VERSION,
                "type": "done",
                "id": identity,
                "published": false,
            }))?;
            continue;
        }
        let feedback = parse_feedback(request.get("feedback").ok_or("Missing feedback")?)?;
        runtime.update_feedback(feedback, received);
        runtime.set_command(request.get("command").ok_or("Missing command")?)?;
        let started = Instant::now();
        let ack_timeout = Duration::from_secs_f64(args.ack_timeout);
        let mut publish = |names: &[String],
                           targets: &[f32; 12],
                           inference_seconds: f64|
         -> Result<bool, Failure> {
            protocol.send(json!({
                "version": VERSION,
                "type": "action",
                "id": identity,
                "actuator_names": names,
                "positions_degrees": targets.to_vec(),
                "inference_seconds": inference_seconds,
            }))?;
            let acknowledgement = protocol
                .receive(Some(ack_timeout))?
                .ok_or("ROS host disconnected")?;
            if acknowledgement.get("type").and_then(Value::as_str) != Some("ack")
                || acknowledgement.get("id") != Some(&identity)
            {
                return fail("Invalid publication acknowledgement");
            }
            Ok(acknowledgement.get("published") == Some(&Value::Bool(true)))
        };
        let published = runtime.step(monotonic_seconds(), &mut publish)?;
        protocol.send(json!({
            "version": VERSION,
            "type": "done",
            "id": identity,
            "published": published,
            "worker_seconds": started.elapsed().as_secs_f64(),
            "cpu_seconds": cpu_seconds(),
            "peak_rss_kib": peak_rss_kib(),
        }))?;
    }
}

fn main() {
    if let Err(error) = run() {
        eprintln!("catbot-policy-worker: {error}");
        std::process::exit(1);
    }
}
