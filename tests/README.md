# Automated checks

All three repositories run `Policy CI` on every push and pull request.
Verification steps for this repository are declared in
`verification-manifest.json` and executed by `scripts/verify.py`, locally
and in the CI unit job; the ROS colcon build step is declared there as
CI-only. This repository's unit job runs the Foundation and Pi supervisor behavioral
tests with the root Python 3.10 lock, plus a Pi supervisor coverage
report, against the pinned `external/catbot-common` submodule. Description
and supervisor-core tests run in catbot-common CI. The policy suite (including export parity and the `runtime.py` 92% /
`deployment.py` 90% coverage floors) moved with `catbot_policy` to
`catbot-orin`, whose `tests/` uv project pins the Python 3.14 policy test
dependencies.

The separate ROS job builds the Pi packages (pinned common interfaces,
description, and supervisor core via the `src/` symlinks, plus Foundation
and `catbot_supervisor_pi`) in ROS Humble, proving this tree builds without
`catbot_policy`. The ROS integration tests (policy smoke and the supervisor
gate test) run in `catbot-orin`'s ROS job against the combined workspace,
with pytest plugin autoload disabled to avoid Humble's unrelated
launch_testing collection hook. The adapters use real ROS and stdlib fake
workers; these checks do not validate CUDA or physical hardware.

`fixtures/contract.json` is a versioned golden contract, not generated during tests.
It pins all 90 observation entries and forward/clamped/inverse mapping vectors.
Orin checks this exact file from a test-only Catbot checkout in CI. Change it
deliberately with a contract change, and review both consumers. `fake_worker.py` provides
normal protocol replies plus malformed, oversized, wrong-version, timeout and
SIGTERM-ignoring modes. Process tests use real pipes and verify worker cleanup.

CI uploads coverage JSON and JUnit reports even on failure. Coverage floors
for policy and Orin modules are enforced in `catbot-orin` CI.

Behavior tests supply their own mappings and motion profiles. Do not assert the
current calibration or deployment defaults: changing those values should not
require rewriting unit tests. Test parsing, conversion, bounds, and failure
behavior using explicit inputs. Keep the versioned golden fixture for shared
observation/action compatibility and the ROS tests for real message serialization.


CI also publishes `supervisor-coverage.json` with line and branch coverage for
Pi supervisor behavior, using a source-directory coverage target so dynamically
loaded ROS adapter callbacks are included.

Supervisor checks run in the root Python 3.10 suite:

```sh
uv run --locked --group dev python -m pytest src/catbot_supervisor_pi/test
```

The supervisor ROS regression (`test_ros_supervisor.py`, now in
`catbot-orin/tests/`) uses real Pi/Orin ROS adapters and an actual managed
policy-adapter process with the stdlib fake inference worker. It checks
sequential startup, a closed gate before running, forwarding
acknowledgements, stale-stream emergency disarm, explicit recovery, shutdown,
and the local calibration batch flow. Foundation hardware and Pi health
readings are doubled; this does not establish physical motor behavior or
measured Pi CPU headroom.

Run verification with `uv run --locked --group dev python scripts/verify.py`
or `uv run --locked --group dev nox -s verify`. Both use Nox sessions with
the existing locked environment. Runner options (`--list`, repeated `--step`,
`--manifest`, `--include-ci-only`) follow `--` when invoking Nox directly.
Manifest commands are argument arrays; ROS setup lives in
`scripts/verify-ros-build.sh`, shared with the Humble CI job.
