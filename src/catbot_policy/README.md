# Catbot policy node

`catbot_policy` runs an exported actor on CPU or CUDA in an isolated device-specific Python worker, combines named feedback with
software-maintained observations. Hardware proposals use timestamped, sequenced
`PolicyAction` envelopes through the [RPi Supervisor](../catbot_supervisor/README.md);
its forwarding acknowledgement controls policy history. Simulation keeps the
existing `ActuatorPositionCommand` transport. It does not access CAN, initialize
foundation, or perform homing/calibration. A feedback provider is required;
hardware sensing and simulator feedback publishing are not implemented here.

## Pull a fixed training policy

From this package directory:

```bash
cd src/catbot_policy  # from the hardware repository root
uv run pull_policy.py ENTITY/PROJECT/RUN_ID
```

The script uses your existing W&B login, `WANDB_ENTITY` (or your account's
default entity), and `WANDB_PROJECT` (default `catbot`). For first-time login or
a team project, run:

```bash
uv run pull_policy.py ENTITY/PROJECT/RUN_ID --login
```

The selected run must contain `config.json`, `model.xml`, `manifest.json` and a
`model_N.pt` checkpoint. An explicit run is required by default. Omitting the
checkpoint selects the highest checkpoint number in that run at download time;
pass a filename to pin both run and checkpoint. `--latest --entity YOUR_ENTITY`
explicitly opts into selecting the newest complete run.
To choose a specific run or checkpoint:

```bash
uv run pull_policy.py ENTITY/PROJECT/RUN_ID
uv run pull_policy.py ENTITY/PROJECT/RUN_ID model_1000.pt
```

uv installs the script's locked dependencies in a separate environment. No
training checkout, MuJoCo, mjlab, GPU, or ROS installation is needed for this
step. The script verifies the saved manifest, model checksum, configuration,
policy contract, and dependency versions before loading weights on CPU. It
uses RSL-RL's actor/export wrapper to preserve learned normalization, then
loads the resulting bundle through `PolicyRuntime` and checks inference parity.
Only use checkpoints from trusted W&B projects. Historical contracts, missing
manifests, and unsupported actor types fail explicitly.

Downloaded checkpoints, model/configuration and exported bundles live inside
this ROS package's `artifacts/` directory (ignored by Git). The atomic `selected`
symlink points to the chosen complete run; `selected/bundle` contains the exported
policy. The compatibility alias `latest` points to `selected/bundle`. Launches use
the fixed local selection; they never query W&B or switch runs by themselves.
A failed export leaves the existing selection intact. `source.json` records the
run/checkpoint and checksums. `--directory` remains available for a custom cache.

For hardware, launch the Orin service host with the selected bundle and start
Foundation plus the Pi gateway separately. The supervisor operator guide covers
explicit startup, readiness, run, emergency, recovery, and shutdown:

```bash
# Orin
ros2 launch catbot_supervisor orin.launch.py policy_bundle:=/absolute/path/to/bundle
# Pi
ros2 launch catbot_supervisor rpi.launch.py
```

Pulling a policy does not start nodes or move hardware. The Orin host starts its
policy job only when the Pi requests startup. A feedback provider is required.
Restart the managed policy session to load a newly selected actor.

## Export a policy

In the **catbot_mujoco** training checkout:

```bash
uv sync --locked
uv run --locked catbot-export-policy \
  --checkpoint /absolute/path/to/run/model_1000.pt \
  --output /absolute/path/to/deployment/bundle
```

The checkpoint directory must contain its saved `config.json`, `model.xml`, and
optional `manifest.json`. Existing training compatibility checks run before
loading trusted weights; historical 16-action checkpoints are rejected. Export
requires a new output directory and produces:

- `policy.pt`: deterministic TorchScript actor, including learned observation normalization.
- `policy.json`: bundle schema 1, policy contract 3, actuator ranges and order,
  control timestep, smoothing, gait settings, air-time limit, original model
  SHA-256, exported actor SHA-256, and PyTorch version.

Copy the entire bundle to the policy host. The isolated worker needs PyTorch 2.14.0,
but does not import the training checkout or simulator. TorchScript currently
emits upstream deprecation/Python 3.14 warnings; export and numerical parity
are covered by training tests. Only load bundles from trusted sources.

## Install and run (ROS Humble / Python 3.10)

In the **hardware** checkout, source ROS and use a system-Python virtual
environment so ROS's binary bindings remain available. Create the environment
only if this checkout does not already have a suitable one:

```bash
source /opt/ros/humble/setup.bash
uv venv --python /usr/bin/python3 --system-site-packages .venv
uv sync --locked
uv sync --locked --python 3.14 --project src/catbot_policy/catbot_policy/inference
source .venv/bin/activate
python "$(command -v colcon)" build \
  --packages-select catbot_interfaces foundation catbot_policy catbot_supervisor \
  --cmake-args -DPython3_EXECUTABLE="$VIRTUAL_ENV/bin/python"
source install/setup.bash
ros2 launch catbot_supervisor orin.launch.py \
  policy_bundle:=/absolute/path/to/deployment/bundle
```

Running colcon through the activated ROS-compatible Python keeps the adapter
compatible with ROS's binary bindings. PyTorch is installed only in the separate
device-specific inference project (CPU: Python 3.14; Jetson CUDA: Python 3.10). The optional root `policy` dependency group remains
available for offline runtime/export tooling, but the ROS adapter does not need
it. Do not use IntelliSense-only ROS packages as runtime bindings. Jazzy's ROS
adapter must use Jazzy's native Python ABI; inference remains independent.

Parameters include `policy_bundle`, `mapping_file`, and `feedback_timeout`.
The hardware adapter requires the `action_session` assigned by Orin Supervisor
before spawning inference. It publishes `/orin/policy/action`; the Pi publishes
`/rpi/supervisor/action_ack` after its gate decision. Only forwarded proposals
advance action history. Missing/invalid/stale feedback pauses publication and
freezes history. In hardware mode this also trips the Pi's action watchdog and
runs the emergency path.

`ros2 launch catbot_policy catbot.launch.py` delegates hardware startup to the
Pi-only launch. Policy-selection/device parameters belong on
`ros2 launch catbot_supervisor orin.launch.py`. The `backend:=simulation` option
keeps the local simulation policy path and existing command remapping.

## Feedback and commands

Publish `catbot_interfaces/msg/PolicyFeedback` to `/policy/feedback` at the
policy rate or faster. Feedback uses best-effort, depth-one QoS. The saved
control interval is normally 0.02 seconds (50 Hz).

| Field | Size | Units / convention |
| --- | ---: | --- |
| `base_height_quaternion` | 5 | Height in meters, quaternion `(w,x,y,z)` |
| `heading_linear_velocity` | 3 | m/s in horizontal heading frame |
| `base_angular_velocity` | 3 | rad/s, body-local |
| `joint_positions` | 12 | Model coordinates, radians |
| `joint_velocities` | 12 | Model coordinates, rad/s |
| `normalized_air_time` | 4 | Swing duration / bundle `air_time_limit` |
| `previous_contact` | 4 | Contact booleans |
| `has_stance` | 4 | Whether stance has occurred during this episode |
| `motion_travel` | 12 | Absolute angular travel / usable joint range in the training window |
| `motion_progress` | 1 | Progress through the same motion-budget window |

Coordinates are +X forward, +Y left, +Z up. Joint order is FL, FR, RL, RR,
with abduction, flexion, knee within each leg; foot arrays are FL, FR, RL, RR.
Feedback is already in simulation/model coordinates. Hardware logical degrees
must be transformed by a future feedback provider. Providers maintain contact
history, normalized air time, and motion-window summaries coherently, following
the training environment's update order; the node does not estimate these.

Publish `geometry_msgs/msg/Twist` to `/policy/cmd_vel`:

```bash
ros2 topic pub --once /policy/cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.2, y: 0.0}, angular: {z: 0.0}}'
```

`linear.x`, `linear.y`, and `angular.z` mean forward m/s, left m/s, and yaw
rad/s. Other components are ignored. The default command is zero; a received
command persists until replaced. Non-finite commands are rejected. Command and
actuator topics use reliable, depth-one QoS.

The node owns the remaining observations: command, previous smoothed normalized
action, previous action delta, and gait sine/cosine/blend. Histories and gait
phase/blend start at zero. Timing and gait transitions follow saved training
settings and advance once after each successful publication, without catch-up
for missed time. The contract remains 90 observations and 12 actions.

## Provisional actuator mapping

The bundled `catbot_policy/default_mapping.json` uses policy order:

```text
fla flf flk  fra frf frk  bla blf blk  bra brf brk
```

The action path clamps actor output to `[-1,1]`, applies saved exponential
smoothing, masks locked channels, and maps through saved actuator control
ranges. For each channel:

```text
model_radians = range_center + smoothed_action * range_half_width
logical_degrees = clamp(sign * degrees(model_radians) + offset, minimum, maximum)
```

Default signs are -1 for all flexion joints, all knees, and front abduction
(`fla`, `fra`); rear abduction (`bla`, `bra`) retains +1. Hip offsets are zero
with ±40° limits. Knee offsets are -90° with ±55° limits, preserving the mapping
between hardware logical zero and model -90° while reversing knee direction.
The same signs and offsets apply to policy commands and inverse measured-state
feedback for the body model. These remain provisional deployment transforms.
Clipping narrows the policy's simulated range and may change behavior. Action
history retains the smoothed normalized action before
hardware clipping, matching the training observation semantics.

Copy the JSON and set `mapping_file` to override names, signs, offsets, and
limits. All five arrays have 12 entries in policy order; names must be unique,
signs ±1, and finite minimum limits below maximum limits. Keep the configured
limits consistent with foundation's motion profiles. Foundation still owns
readiness checks, nonlinear knee linkage conversion, and motor inversion. The
node adds no simulated backlash or randomized command delay.

## Tests

Hardware-free runtime tests (Python 3.10):

```bash
uv sync --locked
uv sync --locked --python 3.14 --project src/catbot_policy/catbot_policy/inference
.venv/bin/python -m unittest discover -s src/catbot_policy/test
```

To also run checkpoint download/export tests with RSL-RL installed for that
invocation, from the repository root:

```bash
uv run --group policy --with rsl-rl-lib==5.4.2 \
  python -m unittest discover -s src/catbot_policy/test
```

With real ROS bindings and generated interfaces available, the same command
also runs a ROS smoke test. It publishes synthetic feedback and velocity commands
to isolated test topics, receives remapped actuator targets, and checks that
publication stops on timeout. It never starts foundation or publishes to its
control topic. ROS tests require real bindings and are selected explicitly with `-m ros`;
missing bindings fail instead of silently skipping.

### Distributed simulation backend

`ros2 launch catbot_policy catbot.launch.py backend:=simulation` selects
foundation's hardware-free simulation transport. `mapping_file` is shared by both
nodes. Hardware remains the default. The policy waits for a matching transient
`/simulation/contract` before consuming `/policy/feedback`; the Orin bridge
supplies model hash, policy contract, settings, and mapping. Foundation validates
and forwards `/body/control/position` to `/simulation/control/position`.

`/policy/metrics` publishes typed `catbot_interfaces/msg/PolicyMetrics` messages every
five seconds with actor/round-trip
p50/p95/p99, successful command rate, missed timer intervals, busy ticks, discarded
results, feedback age, and separate adapter/worker CPU and Linux peak RSS.
Foxglove can plot numeric fields directly, for example
`/policy/metrics.inference_p95_ms` and `/policy/metrics.published_hz`.
`stamp` records publication time; `sample_count` counts accepted timing samples.
Timing fields are flat (`inference_p50_ms`, `round_trip_p95_ms`,
`feedback_age_p99_ms`); unavailable measurements are NaN, including empty windows.
Feedback age starts at local receipt and excludes inbound network transit.
This replaces the former `std_msgs/String` JSON topic; rebuild and source
`catbot_interfaces` and `catbot_policy` on both hosts before restarting.
Restart the entire distributed launch to reset policy and simulator history.
This exercises the inference runtime and simulation transport, not CAN hardware
workload. See the catbot-orin repository's `docs/SIMULATION.md` for orchestration.

### Isolated CPU/CUDA inference

The `policy` ROS executable now runs only the ROS adapter on the ROS-compatible
interpreter. PyTorch, actor execution, mapping and policy history run in a separate
uv environment at `catbot_policy/inference`: CPU uses Python 3.14 and locked
PyTorch; CUDA uses a separately prepared Python 3.10 environment by default. The ROS package no longer installs PyTorch as a dependency.

```bash
# From the Catbot workspace, on the policy host:
uv sync --locked --python 3.14 --project src/catbot_policy/catbot_policy/inference
ros2 launch catbot_supervisor orin.launch.py policy_python:=3.14
```

`policy_python` defaults to `auto` (CUDA: 3.10; CPU: 3.14), or accepts a uv
Python version or interpreter path. Keep the ROS
adapter on its ROS-compatible interpreter; pointing the adapter itself to Python
3.14 does not make Humble's Python 3.10 bindings compatible. The Orin scenario
launches expose `policy_ros_python` and `remote_policy_ros_python` independently.
Other node/launch parameters are `policy_worker_project`, `policy_uv_executable`,
`policy_worker_timeout` (2 seconds), `policy_startup_timeout` (120 seconds), and
`feedback_timeout` (0.25 seconds).

The stdlib-only JSON protocol permits one in-flight observation. The adapter
checks sample freshness again before publishing the returned target, then
acknowledges publication. Only an accepted result advances worker action history;
discarded results preserve it. Worker failure or timeout stops the session instead
of silently resetting history. Restart the whole session to reset all state.

`/policy/metrics` now distinguishes actor inference from full IPC round-trip time,
reports busy ticks and discarded results, and reports separate ROS adapter and
worker CPU/memory. The existing runtime/export APIs remain available in Python
environments with PyTorch for deployment tooling and offline checks.

This change was checked statically only. No policy, ROS, hardware, downloads or
performance benchmark were executed on the development machine.

### CPU/CUDA device and environment selection

`policy_device` defaults to `cpu` in the standalone Catbot launch. Orin's scenario
launches select `cuda:0` by default and leave remote Pi inference on CPU. The actor,
observations, history and actuator mapping all use the selected device. CUDA timing
synchronizes the selected device around the actor call. `/policy/metrics` reports
the selected device, and unavailable CUDA raises an error without a CPU fallback.

The shipped inference lock is a **CPU** environment. CUDA inference uses the
separate `inference/cuda` project and `<inference>/.venv-cuda`, permitting older
Python without applying CPU dependencies. `policy_worker_environment:=auto` and
`policy_worker_sync:=auto` select these defaults in both Catbot and Orin launches.
CPU uses `<inference>/.venv` and locked syncing; CUDA uses `uv run --no-sync`.
Explicit syncing for CUDA is rejected to preserve vendor packages.

From the Catbot workspace, prepare each environment separately **on the target**:

```bash
python3 src/catbot_policy/catbot_policy/inference/setup_environment.py --device cpu
# Use an actual trusted wheel matching JetPack/CUDA/Python/Jetson architecture:
python3 src/catbot_policy/catbot_policy/inference/setup_environment.py \
  --device cuda --torch-wheel /absolute/path/to/jetson-torch-cp310-linux_aarch64.whl
# OR reuse CUDA Torch already installed for system Python, in a new CUDA venv:
python3 src/catbot_policy/catbot_policy/inference/setup_environment.py \
  --device cuda --python /usr/bin/python3 --system-site-packages

ros2 launch catbot_supervisor orin.launch.py policy_device:=cuda:0
ros2 launch catbot_supervisor orin.launch.py policy_device:=cpu
```

On Orin, prefix script paths with `external/Catbot/`. The setup script accepts
`--python` and `--environment`; use corresponding `policy_python` and
`policy_worker_environment` launch overrides if customized. Setup reports Python,
Torch and CUDA versions and checks CUDA allocation on the target. It does not
start ROS, policy or simulation. CUDA libraries and wheel-specific system
prerequisites remain external to uv. No guessed wheel URL is installed.

`policy_torch_compatibility:=auto` selects strict exported/runtime Torch matching
for CPU and `load` compatibility for CUDA. `load` warns about version differences,
retains checksums and observation/action contracts, and requires TorchScript
loading and finite `(1, 12)` startup output. Newer exports can still fail on older
Torch operators: re-export for a compatible runtime or use modern CPU in that case.
Successful loading does not prove numerical parity; compare with the modern CPU
reference before physical deployment. Override with `policy_torch_compatibility:=exact`
for strict matching. Direct `PolicyRuntime` calls retain exact matching by default.

The simulator remains a separate Python 3.14 project. Older CUDA **policy** support
does not port the MuJoCo training stack. Orin scenario defaults use CPU simulation
and CUDA policy; `orin_device:=cpu` selects modern CPU policy. These changes were
checked statically only, without executing CUDA, ROS or policy on the development Mac.


### Select policies by run ID

The default W&B project is `hiromon-rochester-institute-of-technology/catbot`.
From the Orin workspace, download a run's latest checkpoint, or a specific number:

```bash
uv run src/catbot_policy/pull_policy.py ow4nsasy
uv run src/catbot_policy/pull_policy.py ow4nsasy 19999
# Named alternatives:
uv run src/catbot_policy/pull_policy.py --run-id ow4nsasy --checkpoint 19999
```

Omitting the checkpoint downloads the highest numbered `model_N.pt` **in that
specific W&B run**. Full `ENTITY/PROJECT/RUN_ID` and `model_N.pt` inputs still
work; `--entity` / `--project` or `WANDB_ENTITY` / `WANDB_PROJECT` override the
downloader defaults. Download/export selects the result for subsequent default
launches. Failed preparation preserves the previous selected link.

When `external/catbot_sim_rollout` is available, the downloader automatically
pins its `catbot-mujoco` dependency to the run manifest's `git_revision`, updates
the lockfile, syncs only the simulator's `.venv`, and validates the saved config
before selecting the new policy. GPU policy `.venv-cuda` is left untouched.
Run downloads with ROS stopped. Use `--rollout-repository PATH` to select a custom
simulator checkout, or `--skip-rollout-setup` for policy-only preparation. On setup
failure, dependency files are restored and the previous policy stays selected;
the simulator `.venv` may have changed, so rerun preparation before launching.

Launch without arguments to keep the selected local download. To select from the
local cache without downloading or changing the saved selection:

```bash
ros2 launch catbot_supervisor orin.launch.py run_id:=ow4nsasy
ros2 launch catbot_supervisor orin.launch.py run_id:=ow4nsasy checkpoint:=19999
```

`run_id` alone chooses the highest **downloaded** checkpoint of that run, not a
newer checkpoint from W&B. `checkpoint` is optional, uses ROS syntax `:=`, and
requires `run_id`. Missing/invalid selections list downloaded run IDs, checkpoint
numbers and paths. Multiple exports of the same run/checkpoint are treated as
ambiguous; select explicit paths in that case. Restart the launch to switch.

These arguments apply to all four Orin scenarios and Catbot's standalone launch.
The helper selects both simulator model/config and policy bundle together. Pi
policy scenarios pass the exact resolved run/checkpoint to the Pi; that same
checkpoint must already be downloaded on both hosts. The Pi resolves its own
local paths and lists its own cache on selection failure. Custom local cache
roots use `policy_artifacts_directory` / `remote_policy_artifacts_directory`;
`policy_entity` and `policy_project` override the launch's default project.
Existing explicit `run_directory` / `policy_bundle` paths remain supported when
`run_id` and `checkpoint` are omitted. CUDA/CPU environment selection is unchanged.


### Hardware-conditioned policies

Deployment supports the original version-3 policy (90 observations) and version-6
hardware-conditioned policy (124 observations, 12 actions). Export preserves the
actor's learned observation normalization at either input width. Versions 4 and 5
use different hardware layouts and remain incompatible.

For version 6 the provider contract must include 34 finite hardware observations
normalized to [0, 1]. The ROS adapter appends that vector after the original 90
observations before inference; it never pads missing hardware with zeros. A
provider contract is mandatory, including for physical deployment.
The rollout provider uses the selected training revision's hardware field order
and the saved run's randomization ranges, even with randomization disabled. Its
configured geometry scales are relative to the saved robot model. Complete model
profiles are required for geometry overrides; independently scaled servo families
cannot be represented by this shared-scale hardware layout and are refused.
