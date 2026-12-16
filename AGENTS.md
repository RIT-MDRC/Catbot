# Catbot runtime

## Ownership and downstream consumers

This repository owns Foundation hardware/body control and the Pi supervisor
entry package (`catbot_supervisor_pi`: RPi node, homing, recovery, scripts,
Pi configuration, `rpi.launch.py`). The agreement surface shared with the
Orin — ROS interfaces (`catbot_interfaces`), the hardware description
(`catbot_description`, including the legacy `default_mapping.json` and the
firmware protocol values), and the supervisor core (`catbot_supervisor`) —
lives in `catbot-common`, consumed here as a pinned submodule at
`external/catbot-common` with `src/` symlinks into it. Policy
deployment/inference (`catbot_policy`) and the Orin supervisor entry package
are owned by `catbot-orin`. The sibling `catbot_mujoco` repository produces
the training checkpoints and model/configuration consumed by
`catbot-orin`'s `src/catbot_policy`. `catbot-orin` still consumes a pinned
copy of this repository at `external/Catbot` until its own switch to
catbot-common lands. That submodule and a sibling `catbot` directory are
separate working trees; changes to one do not update the other.

- When catbot-common changes, bump its pin in both machine repositories
  (here and catbot-orin) with CI and test verification in each. A common
  change is an agreement-surface change both sides adopt consciously.
  Machine-only changes in this repository need no cross-repo PR, except
  while catbot-orin still pins this repository: until its switch lands,
  pushes to dev still require the mirrored `external/Catbot` pin bump in
  catbot-orin. Do not leave either pin behind a published change.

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

- `unit`: the listed Foundation and Pi supervisor behavioral tests using
  the root uv project, plus the Pi supervisor coverage report, against the
  pinned catbot-common submodule. Description and supervisor-core tests run
  in catbot-common CI; the policy suite and its coverage floors
  (`runtime.py` 92%, `deployment.py` 90%) run in `catbot-orin` CI, which
  owns `catbot_policy` now.
- `ros`: build the Pi packages (pinned common interfaces, description, and
  supervisor core via the `src/` symlinks, plus Foundation and
  `catbot_supervisor_pi`) in ROS Humble. The ROS integration tests (policy
  smoke, supervisor gate) run in `catbot-orin`'s ROS job against the
  combined workspace; this job proves the Pi tree builds without
  `catbot_policy`.

Do not weaken checks, lower floors, or silently skip ROS tests to obtain a pass.
For Foundation changes also use the configured `ty` and Ruff checks on affected
files; distinguish those from the workflow's required jobs.
If an environment is unavailable, name the exact unverified check and blocker.
CPU tests do not establish hardware calibration, CUDA parity, or physical behavior.

For cross-project compatibility validation, use the `catbot-workspace` skill when
available. When publication is in scope, publish a Catbot commit before updating
Orin's gitlink to it, and verify CI on the final published commits and pins.
