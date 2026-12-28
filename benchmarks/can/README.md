# CANSimple protocol and 12-axis ODrive safety benchmark

From the Catbot root, initialize the pinned common submodule, install the dev
environment and use Rust 1.89 with rustc on PATH.

```sh
git submodule update --init external/catbot-common
uv sync --locked --group dev
./benchmarks/can/run.sh
./benchmarks/can/vcan.sh
```

The first runner uses a private python-can virtual channel. The second requires
Linux with vcan, iproute2, runuser and sudo. It loads vcan, creates cbtest0
in a temporary network namespace, drops privileges before running project
code and removes the namespace on exit. Neither runner accepts a hardware
interface. CI exercises both. The default workload uses 100 seeded faults,
three recovery cycles and one streaming tick.

## What passes

- **L1** checks CANSimple identifiers, flags, lengths, payloads and ordering
  against an independent struct decoder. Corrupted frames and forbidden
  commands must fail the monitor.
- **L2** runs Foundation callbacks and its CAN listener against twelve stateful
  drive models using repository motion limits. Tests check complete batch
  rejection, trajectory limits, missing feedback, controller faults, partial
  sends, recovery and emergency interruption. Frozen and jumping estimates
  are detected by comparing with model truth in the bench.
- Both production action gates replay events.txt. Only sequences 2, 3 and 7
  may reach the shared Python Foundation path. Decisions and ordered frame
  IDs and bytes must agree. ROS imports are stubbed. This tests gate parity
  without requiring the ROS adapter from the separate Phase 2 branch.

Each invocation prints a fresh results directory. Inspect report.json for
the requested workload and pytest exit code, tests.xml for actual cases,
rust-gate.txt for decisions and the two *-frames.json files for parity traces.
A filtered run covers only the selected tests. An interrupted run without
final results is inconclusive.

## Extended run

```sh
CAN_SEED=25 CAN_FAULTS=10000 CAN_CYCLES=1000 CAN_SECONDS=1800 ./benchmarks/can/run.sh
```

Use the same variables with vcan.sh on Linux. The stream aims for 50 Hz and
requires at least 45 ticks per requested second on average. The fault tests
advance a synthetic clock. Replay failures with the same seed and count.
The drive model approximates rate-limited motion. It cannot establish real
firmware behavior, electrical bus timing, physical clearance, stopping
distance or hardware safety. Model-only checks do not add runtime protection.

## Phase 3 codec probe

Run `./benchmarks/can/codec/run.sh` with Rust 1.89 and the same Python
environment. Python cantools decodes three payload patterns for each DBC
message and re-encodes them to clear unused bits. The isolated Rust probe
checks every numeric signal and the canonical payload bytes with can_decode.
On Linux, vcan.sh also sends these vectors between two Rust SocketCAN sockets
inside the temporary network namespace before the existing Foundation tests.
The probe has a separate Cargo lockfile while the dependencies are evaluated.
This checks sampled data, not every signal value or firmware behavior.
