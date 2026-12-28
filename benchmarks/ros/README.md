# Phase 0 ROS probe

## Local ARM64 Linux test

Start Docker Desktop and initialize the Catbot common submodule. From the
Catbot root run:

```bash
./benchmarks/ros/local.sh --warmup 5 --seconds 60
```

The build downloads dependencies and compiles the real interfaces and Rust
node in ROS Humble on Ubuntu 22.04. The test runs with only loopback networking
and writes to `benchmarks/ros/results/local/`. Require exit 0 and
`report.json` with `pass: true`. Each invocation replaces the local report.
Timing reflects the Docker VM. Pi performance, Orin and CAN remain separate.

## Native Pi test

Run from a clean Ubuntu ROS 2 Humble shell on the Pi with the Catbot common
submodule initialized. Use system Python 3.10 with rclpy, rosidl_runtime_py,
colcon common extensions, colcon-cargo and colcon-ros-cargo. Install Git,
build-essential, libclang-dev, stable Rust (at least 1.89 for the lock)
and cargo-ament-build (`cargo install cargo-ament-build --locked`).
Use the system Python environment for the colcon plugins. First build needs
network access. Run one experiment at a time.

From the Catbot root:

```bash
./benchmarks/ros/run.sh --warmup 5 --seconds 60
```

The script builds interface generators and Catbot interfaces in this directory,
then builds the Rust executable with colcon. It uses localhost discovery and
domain 87 (override with PROBE_DOMAIN). The driver launches the Python and
Rust implementations sequentially. No robot launch, CAN device or Orin needed.
The experiment directory is ignored by normal recursive colcon discovery.

Each invocation replaces results/report.json. Save the results directory
between runs. A successful run requires exit 0 and a true top-level pass.
An incomplete build leaves a failure marker. Inspect error, checks and summary
for failures. The report includes definitions, source hashes and dependency
revisions, per-process samples and summaries, and Rust minus Python differences.
Timing uses the probe's own callback timestamps for jitter, and the driver's
clock for round trips. ready_ms ends at the observed parameter callback.
Service calls run every tenth tick in each direction. Action requests use 12
synthetic positions. Tick traffic uses best effort, parameter feedback uses
reliable transient local, and actions and acknowledgements use reliable volatile.
All topics have depth one.

This tests the ROS mechanisms needed for the port. Production PolicyAction-to-CAN
latency, real supervisor and Foundation timing, and cross compilation are outside
this experiment. Offline verdict tests run from here with
`python3 -m unittest test_metrics`. They do not write benchmark results.

### Diagnosing gaps

The driver keeps a 20 ms schedule and skips a slot if it would follow a late
send by less than 10 ms. The original 90% send floor and zero-gap checks still
apply. Both nodes log sequence IDs after successful publish calls. The driver
captures stdout in a temporary file and copies it to results after each run.
In a completed report, `delivery` lists missing sequences by last evidence.
A published but unseen message could have been lost in transport, overwritten
in a depth-one queue, or missed by the driver. A missing ACK publication
does not establish that the sender failed to send. Timer gaps cover only the
interval between the first and last observed ticks.

For a diagnostic control, append `--receive-depth 10` to the local command.
Only the driver's ACK and tick subscriptions change. Both node publishers
and action subscriptions still use depth one. Compare `settings.receive_depth`
before comparing reports. Save the default report before running the control.

## Phase 2 supervisor shadow

Run `./benchmarks/ros/shadow.sh` from the repository root with ARM64 Docker.
The isolated Humble fixture supplies one synthetic axis, two peer sessions,
a measured-pose hold, a running action and an emergency. It checks every
acknowledgement, both position outputs and the final emergency mode. The
fixture requires loopback-only ROS in a Docker container without network
routes. Never run the synthetic publishers on the robot.

The `supervisor_shadow` binary uses the probe's separate ROS build and lock.
Set `CATBOT_SHADOW_AXES` to the comma-separated actuator roster. A single
rclrs worker handles callbacks and a 20 ms timer. It reads body feedback,
Python health samples, probe IDs, Orin heartbeats and actions. It compares
ordered Python and Rust acknowledgements on stderr with a bounded backlog.
Outputs and trigger services use the `/shadow` prefix. Explicitly mirror
run, idle, policy_stop and emergency requests there. The shadow assumes
job acceptance locally and never contacts motor or job services.

This test exercises transport and the policy path with synthetic inputs.
Full status, parameters, scripts, manual control and recovery services still
need live-adapter parity. The smoke test does not measure Pi performance.

## Paired supervisor test

CI runs one axis and then `PARITY_AXES=12 ./benchmarks/ros/parity.sh --no-build`.
The twelve-axis fixture checks individual homing and arming order, then
reverses the policy roster with a distinct target per actuator. Both runs
compare exact rejection messages and check for unintended movement after
bad identities, unknown axes, invalid targets and replay across recovery.

Run `./benchmarks/ros/parity.sh` from the repository root with ARM64
Docker support. This builds the shadow image and the actual ROS adapter.
Reuse those images with `PARITY_SAMPLES=1000 ./benchmarks/ros/parity.sh --no-build`
only when the compiled sources are unchanged.

The isolated container runs Python and a remapped Rust supervisor under
/shadow with separate synthetic devices and fixed sysfs readings. It checks
the ROS graph, parameters, policy acknowledgements, homing, manual control,
emergency, reboot, loss and resumption of Foundation feedback, recovery and
shutdown. A mismatch fails the run. Each successful run writes
`results/parity.*/parity.json`. Timing measures status timestamp jitter
and action-to-ack round trips in the container. These are diagnostic
measurements. Physical Pi timing and a real device restart remain separate.

### Spare Pi

Use a dedicated test host with a sourced Humble overlay and a working network
interface for health telemetry. Run the original `run.sh` experiment first,
then run the real supervisor session separately. Both use localhost DDS.
Never run this on the active robot.

```bash
BENCH_INTERFACE=wlan0 SUPERVISOR_BINARY="$(ros2 pkg prefix catbot_supervisor_rs)/lib/catbot_supervisor_rs/catbot_supervisor_rs" ./benchmarks/ros/pi-parity.sh
```

The script creates a unique namespace, remaps every supervisor topic and
service, and runs the paired 3,000-action workload with synthetic devices.
The original probe uses one backend at a time, 12 positions and a separate
service load. The paired test uses one simulated axis and two concurrent
supervisors. Treat differences as end-to-end workload observations.

For a Phase 0 comparison, run the same command separately with
`BENCH_BACKEND=python` and `BENCH_BACKEND=rust`. This selects a single
supervisor, warms up with 250 actions and timestamps acknowledgements in
a dedicated executor. Each action must forward exactly once. Report both
the measured tick count and p99 interval error alongside p99 round trip.
Use the same Pi and load as the original probe, with no overlapping runs.

Run `python3 benchmarks/ros/compare.py path/to/report.json path/to/parity.json`
with the original probe report and single-backend Rust report. Exit zero
requires a passing Python probe, at least its action count, all commands
including the initial measured hold and warmup, sufficient status samples
and no regression in either p99 metric. A failing Phase 0 Rust probe is
reported separately. The test observer buffers ten commands and statuses
while waiting for the depth-one ACK. Production QoS is unchanged.

For independent repetitions add one `--repeat report.json parity.json`
per additional pair. The aggregate compares the median of each run's p99.
Individual regressions remain visible in `runs`. Any invalid baseline,
missing delivery or invalid timing sample fails the aggregate.
