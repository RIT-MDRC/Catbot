# Phase 0 Pi-only ROS probe

Run from a clean Ubuntu ROS 2 Humble shell on the Pi with the Catbot common
submodule initialized. Use system Python 3.10 with rclpy, rosidl_runtime_py,
colcon common extensions, colcon-cargo and colcon-ros-cargo. Install Git,
build-essential, libclang-dev, stable Rust (at least 1.89 for the lock)
and cargo-ament-build (`cargo install cargo-ament-build --locked`).
Use the system Python environment for the colcon plugins. First build needs
network access. Run one experiment at a time.

From the Catbot root:

```bash
./experiments/rust_probe/run.sh --warmup 5 --seconds 60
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
