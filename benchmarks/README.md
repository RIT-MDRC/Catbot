# Comparing Python and Rust

Initialize external/catbot-common at the Catbot pin. Run these commands from
the Catbot root. The benchmarks are isolated from launch and colcon discovery.

| Question | Command | Evidence |
| --- | --- | --- |
| Do both action gates produce the same CAN traffic through Foundation? | [Virtual CAN bench](can/README.md) | benchmarks/results/can.*/tests.xml |
| How expensive are the same profile operations locally? | `./benchmarks/description/run.sh` | benchmarks/results/description/report.json |
| How do they compare on Linux ARM64 in Docker? | `./benchmarks/description/local.sh` | benchmarks/results/linux-arm64/report.json |
| Can the ROS peers exchange commands and services at 50 Hz? | `./benchmarks/ros/local.sh` | benchmarks/ros/results/local/report.json |
| Does buffering at the receiver change message loss? | `./benchmarks/ros/compare.sh --seconds 60 --warmup 5` | Two reports in the printed temporary directory |

## Description benchmarks

Use Python 3.10+ and the pinned Rust toolchain locally or Docker Desktop for
the ARM64 wrapper. The default is a synthetic 12-axis profile. Set PROFILE
to a resolved JSON file containing its own Foundation bus configuration.
Set ITERATIONS and ROUNDS to positive integers to adjust the sample size.

Each round alternates which language starts first. Each worker performs
one untimed operation before a batch. Measure parsing and validating an
in-memory JSON string, canonical hashing, projecting the ordered mapping,
and constructing Pi hardware configuration separately. The last three
start with an already resolved profile. File I/O, builds, startup, fixture
creation, result serialization and comparison are outside timed batches.

Both languages must agree on the untimed outputs, including scalar types,
profile digest and device order. A failed run leaves a failure marker.
The report stores batch means in ns per operation and their medians.
Python/Rust above one means Rust took less time. Timings are descriptive,
with no speed threshold. Keep CPU load and input fixed across comparisons.
This measures configuration work, not motor latency or gait performance.

## ROS benchmarks

See [the ROS probe](ros/README.md) for prerequisites and strict pass criteria.
The comparison runs both depths even when the first fails and exits nonzero
if either run failed. Deeper queues are a diagnostic control only.
