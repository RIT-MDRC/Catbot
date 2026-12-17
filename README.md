<img src="https://pbs.twimg.com/profile_images/661962002/logo_400x400.png" align="right" alt="MDRC LOGO" title="MDRC LOGO" width="100">

# Catbot
Quadruped Hybrid Pneumatic-Electric Robot. Utilizes McKibben Muscles for bio-inpired locomotion.

## Setup

### Docker Dev Container
* Install [Docker](https://docs.docker.com/get-docker/)
* `ctrl+shift+p` -> `Dev Containers: Reopen in Container`

### Set up the Python environment

Install uv and use the Catbot CLI. On the Raspberry Pi this keeps ROS Humble's
system Python ABI while uv manages the project dependencies in a user-local
environment.

```bash
npm install -g .
catbot setup
```

For development from the current checkout, use `catbot setup -D` and pass `-D`
to later commands.

On the Pi, setup builds every ROS package under `src/`, including interfaces,
Foundation, description and supervisor, into `~/.local/share/catbot/ros/install`.
Policy deployment/inference (`catbot_policy`) lives in the `catbot-orin`
repository; the Pi workspace does not contain it.
For direct `ros2` commands, source `/opt/ros/humble/setup.bash` and that install's
`setup.bash`. See [CLI setup](cli/README.md) for the XDG path override.

On the Pi, `./build.sh` from the checkout root (`~/main`) is the workspace build
entry point, and `./build.sh --pull` fast-forwards the checkout before building.
It keeps the build governed by `colcon_defaults.yaml`, refuses to build as root,
inside a venv, or while Foundation/the Pi supervisor is running, cleans stale
per-package build/install trees automatically, and verifies the core packages
resolve from the fresh install before recording a successful full build.
`build.sh` is a thin Pi profile wrapper; the shared build logic lives in
`external/catbot-common/tools/build-core.sh`.

### Local macOS ROS IntelliSense

For editor completion and basic type checking without opening the ROS dev
container, install the optional IntelliSense-only dependency group:

```bash
uv sync --group ros-intellisense
uv run ty check
```

`rclpy-intellisense` and `common-interfaces-intellisense` are non-runtime
approximations of `rclpy` and common messages such as `std_msgs`. Do not execute
the ROS node against them; use the Jazzy devcontainer for `colcon build`, custom
generated interfaces, integration tests, and runtime validation. In VS Code,
select this checkout's `.venv/bin/python` interpreter after syncing the group.
Install the workspace-recommended `ty` and Ruff extensions when prompted. This
workspace disables Pylance and uses ty for completion, navigation, and type
diagnostics; the Microsoft Python extension remains enabled for interpreter and
debugger integration.

The ty source roots in `pyproject.toml` cover the ROS package directories and
Foundation's directly executed samples. The editor and CLI use these shared
paths without `PYTHONPATH` or `--extra-search-path` overrides.

### Run script
Build the packages:
* `colcon build`

The Foundation node exposes sparse body position control and immediate motor I/O.
The [RPi Supervisor](src/catbot_supervisor_pi/README.md) owns modes, link decisions,
action gating, Pi health, and prescripted actions; Orin Supervisor services own
policy and managed jobs. See the [foundation body-control documentation](src/foundation/foundation/README.md#body-control-topics)
for message formats and publish examples.

The policy node (`catbot_policy`, owned by `catbot-orin`) loads exported
trained actors, accepts named feedback on `/policy/feedback`, and publishes
actuator targets through the Pi gate. Its documentation in that repository
covers policy export, runtime dependencies, building, topic remapping, and
the provisional joint mapping.

Build and source the workspace, then start the Pi service host from this
workspace and the Orin service host from the catbot-orin workspace (which owns
`catbot_policy`, imported by the Orin launch):

```bash
# Pi (from this workspace)
ros2 launch catbot_supervisor_pi rpi.launch.py network_interface:=eth0
# Orin (from the catbot-orin workspace, in its own sourced terminal)
ros2 launch catbot_supervisor_orin orin.launch.py policy_bundle:=/absolute/path/to/bundle
```

Use the supervisor's explicit startup script and run service to enable motion.
See its [operator/API guide](src/catbot_supervisor_pi/README.md) and
[Foundation audit](src/catbot_supervisor_pi/FOUNDATION_AUDIT.md).

To download and prepare a W&B training checkpoint, use `pull_policy.py` from
the `catbot-orin` checkout (`src/catbot_policy/pull_policy.py` there). The
Orin launch selects locally prepared policy artifacts; see that repository's
policy setup instructions for W&B login, run selection, and ROS setup.

### Install dependencies
* install [uv](https://docs.astral.sh/uv/)
* install [nodejs](https://nodejs.org/en/download/)

### Install nodejs dependencies and catbot-cli
Run the following command in the terminal:
```bash
npm install -g .
catbot setup
```

For more command information goto [catbot-cli](cli/README.md)

## Contributing
### Before contributing
Make sure to read the documentation in the [wiki](https://github.com/RIT-MDRC/Catbot/wiki).
Questions with the documentation are welcomed in the [issues tab](https://github.com/RIT-MDRC/Catbot/issues).

## Shared simulation rollout worker

The rollout worker is the `external/catbot_sim_rollout` Git submodule, shared with
catbot-orin. Initialize the pinned checkout with:

```bash
git submodule update --init external/catbot_sim_rollout
```

It has its own uv project and pinned physics dependency. Only on a machine that
runs simulation, use `uv sync --locked --project external/catbot_sim_rollout`.
The Pi's Foundation environment does not need those dependencies.
See [the worker README](external/catbot_sim_rollout/README.md) for its CLI/protocol
and catbot-orin's `docs/SIMULATION.md` for distributed launch instructions.
