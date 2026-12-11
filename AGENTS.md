# Catbot runtime

## Ownership and downstream consumers

This repository owns Foundation hardware/body control, ROS interfaces, the
shared hardware description (`catbot_description`, including the legacy
`default_mapping.json`), and the Pi/Orin supervisors. Policy
deployment/inference (`catbot_policy`) is owned by `catbot-orin` since the
2026-12-11 cleanup; the standalone `ui` package was removed at the same time.
The sibling `catbot_mujoco` repository produces the training checkpoints and
model/configuration consumed by `catbot-orin`'s `src/catbot_policy`.
`catbot-orin` consumes a pinned copy of this repository at `external/Catbot`.
The supervisor's Orin-side modules import `catbot_policy` lazily: that package
exists only in the Orin workspace, never on the Pi or in this tree.
That submodule and a sibling `catbot` directory are separate working trees;
changes to one do not update the other.

- Every push to Dev (the versioned branch) requires a mirrored commit in
  catbot-orin that bumps the `external/Catbot` gitlink to that newest Dev
  commit, followed by CI and test verification in catbot-orin. Do not
  leave the Orin pin behind a published Catbot change.

## Implementation boundaries

- Pi is the authority for hardware state. Derive readiness from fresh source
  status at each explicit start/enable; never latch a rejected readiness check
  or reuse a historical failure as current machine state. Reject stale or missing
  source status. Keep timestamped failure history separate from live status and
  preserve actual emergency/recovery gates; do not automatically retry motion.

- Keep ROS adapters on the Python ABI of the target ROS distribution (Humble CI
  uses Python 3.10). Root dependencies use their own Python 3.10 uv project.
  Policy tests and CPU inference have separate Python 3.14 projects in
  `catbot-orin`; Jetson CUDA inference uses its separately provisioned
  environment there. Keep their locks separate.
- Call Foundation component actions by registered name and use narrow getters.
  Consumer code must not access component `.ctx.store`. Preserve required
  import-time parser registration and per-axis motion/fault validation.
- Preserve observation/action order, units, smoothing and history timing,
  learned normalization, model hashes, and compatibility checks. Intentional
  incompatible interfaces require coordinated versioning and checkpoint handling.
- `tests/fixtures/contract.json` is the authoritative golden contract; Orin reads
  it through its pinned submodule. Change it only with an intended semantic change
  and assertions that establish the new behavior.
- Policy/foundation simulation uses the separately pinned
  `external/catbot_sim_rollout` project. Do not assume it imports the sibling
  training working tree or requires its dependencies in the Pi environment.

## Angle and actuation boundary (deliberate decision, 2026-12-08)

- The policy and the simulation command real joint angles only. No
  policy-side or simulation-side code converts joint angles to motor
  angles, and motor-space quantities never cross the policy interface.
- Exact transmission kinematics (for example the ballscrew linkage
  geometry and its slope) lives at the actuation angle — the
  transmission's output angle — in Foundation, next to the code that
  consumes it. That is the only place the exact math exists; do not
  reimplement it in the policy, the supervisor, or the description
  projections.
- Raw motor angle is a scalar unit conversion (gear ratio / screw
  pitch) applied once, at the drive boundary. Specify and enforce
  trajectory velocity/acceleration limits at the actuation level,
  not in motor turns per second.
- There is no policy-side startup/activation rate limiting. Motor-speed
  safety is enforced at the drive (trap-traj limits), never by policy-side
  motor math.

## Required verification

Read `.github/workflows/policy.yml` and `tests/README.md` before changing code.
Run its complete required checks for changes, including downstream checks when
shared interfaces change. The workflow is authoritative for commands and floors:

- `unit`: the listed Foundation, supervisor, and description behavioral tests
  using the root uv project, plus the supervisor coverage report. The policy
  suite and its coverage floors (`runtime.py` 92%, `deployment.py` 90%) run in
  `catbot-orin` CI, which owns `catbot_policy` now.
- `ros`: build the Pi packages (interfaces, description, Foundation,
  supervisor) in ROS Humble. The ROS integration tests (policy smoke,
  supervisor gate) run in `catbot-orin`'s ROS job against the combined
  workspace; this job proves the Pi tree builds without `catbot_policy`.

Do not weaken checks, lower floors, or silently skip ROS tests to obtain a pass.
For Foundation changes also use the configured `ty` and Ruff checks on affected
files; distinguish those from the workflow's required jobs.
If an environment is unavailable, name the exact unverified check and blocker.
CPU tests do not establish hardware calibration, CUDA parity, or physical behavior.

For cross-project compatibility validation, use the `catbot-workspace` skill when
available. When publication is in scope, publish a Catbot commit before updating
Orin's gitlink to it, and verify CI on the final published commits and pins.
