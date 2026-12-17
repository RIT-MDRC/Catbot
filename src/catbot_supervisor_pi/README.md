# Catbot supervisors

The Pi owns robot decisions and scripted body operations. Orin owns inference,
policy metrics, and managed jobs. Foundation provides immediate body I/O.

```text
Orin policy -> stamped PolicyAction -> RPi Supervisor -> Foundation position I/O
    ^                                      |
    +---------- Pi forwarding ack ---------+
Orin Supervisor -> heartbeat/probe echo -> Pi link verdict
RPi scripts -> Foundation MotorCommand + Orin SupervisorJob services
```

Policy history advances only when the Pi acknowledges forwarding. Rejected
proposals leave history unchanged. The acknowledgement means publication to
Foundation, not physical execution; Foundation independently validates bounds,
axis faults, fresh encoders/heartbeats, and closed-loop state.

## Build and launch

Build the same Catbot revision on each machine with ROS Humble's Python ABI.
Inference remains in its existing isolated CPU/CUDA environment. Configure the
same ROS domain/network and synchronized ROS clocks on both machines (for example,
chrony). Cross-machine action age uses the ROS clock; RTT/jitter and watchdogs use
Pi monotonic time and do not require synchronized clocks. Clock skew beyond the
future tolerance or age budget closes the gate.

```bash
colcon build --packages-select catbot_interfaces catbot_description catbot_supervisor foundation catbot_supervisor_pi
source install/setup.bash

# On Pi: Foundation + RPi Supervisor; no policy worker.
ros2 launch catbot_supervisor_pi rpi.launch.py network_interface:=eth0

# On Orin, from the catbot-orin workspace (which owns catbot_policy, imported
# by this launch): service host only; startup requests the policy through its API.
ros2 launch catbot_supervisor_orin orin.launch.py policy_bundle:=/absolute/path/to/bundle policy_device:=cuda:0
```

For configurable timeouts, script budgets, health limits and hardware files, see
[launch and hardware configuration](CONFIGURATION.md).

Keep the existing Orin sensors/kinematics feedback provider running. It must use
the same policy/model/mapping contract. `mapping_file` selects the Pi's complete
actuator roster; Orin's mapping must agree. `foundation_pid:=123` can override
Linux `/proc` process discovery if multiple Foundation instances exist.

`ros2 launch catbot_policy catbot.launch.py` (in catbot-orin, which owns
`catbot_policy`) delegates its hardware backend to
the Pi launch. Its simulation backend retains the existing local policy path.
Hardware policy output requires the session assigned by Orin Supervisor. Direct
hardware policy launch is no longer supported. `catbot start` still starts only
Foundation, which now remains disarmed until explicitly commanded.

The sibling `catbot-orin` owns the Orin supervisor entry package and consumes
catbot-common through its own pinned submodule. Pi-only changes here do not
update Orin; agreement-surface changes go through catbot-common and both pins.
Deploy the updated packages and use these supervisor launches together; stop any
legacy direct-policy/physical scenario launch before starting them. Simulation
consumers and the existing body position message are unchanged.

## Modes and operator API

Boot requests IDLE for the complete configured roster, then confirms it before
entering idle. Nothing automatically calibrates or arms at process startup.

```bash
# Explicit startup includes sequential calibration and can move hardware.
ros2 service call /rpi/supervisor/script catbot_interfaces/srv/RunScript "{name: startup}"
ros2 topic echo /rpi/supervisor/status catbot_interfaces/msg/SupervisorStatus
# Wait for ready, then enable forwarding:
ros2 service call /rpi/supervisor/run std_srvs/srv/Trigger '{}'
# Pause forwarding, holding the last target in ready mode:
ros2 service call /rpi/supervisor/idle std_srvs/srv/Trigger '{}'
# Disarm immediately through the emergency script:
ros2 service call /rpi/supervisor/emergency std_srvs/srv/Trigger '{}'
# Recovery requires confirmed stopped axes. It does not restart motion.
ros2 service call /rpi/supervisor/recover std_srvs/srv/Trigger '{}'
ros2 service call /rpi/supervisor/script catbot_interfaces/srv/RunScript "{name: shutdown}"
```

| Mode | Behavior |
| --- | --- |
| boot | Disarm at boot, or execute an explicitly requested startup/maintenance script; gate closed |
| idle | Awaiting an explicit script; fault recovery preserves existing holds |
| ready | Healthy link/body/Pi, axes armed; proposals checked, forwarding paused |
| holding | Local homing complete, axes armed; Pi/body checks active, policy forwarding disabled, no Orin required |
| running | Only fresh, consecutive actions for the current session and complete roster are forwarded |
| degraded | Pi link verdict immediately transitions to latched emergency |
| emergency | Gate closed and policy stopped; actuator faults hold healthy axes, other emergencies IDLE all axes; explicit recovery required |
| shutdown | Gate closed; disarm and stop policy; terminal until node restart |

Unsafe action timestamps, duplicates/reordering/gaps, session changes, missing
heartbeats/probe echoes, excessive RTT/jitter, an Orin degraded report, stale body
state, axis unavailability, or unhealthy Pi readings trigger emergency in ready
or running. No automatic recovery resumes motion. A link failure during an active
linked script also aborts into emergency. Shutdown preempts a pending script.
Orin stops all registered jobs if its Pi probe lease expires.

An actuator-readiness or detailed motor/encoder fault with fresh Foundation state
and healthy Pi readings sets `stop_behavior: hold_healthy`. Foundation inhibits
new moves/arming, discards queued targets, and commands each healthy closed-loop
axis to hold its measured position in position/trapezoidal mode. It leaves speed
and acceleration limits unchanged and never re-arms an axis. Faulted, unavailable,
homing and calibrating axes receive IDLE. Status names the unavailable actuator
or the actuator and raw fault flags. Hardware may independently drop a faulted
axis out of closed loop.

Heartbeat-only emergencies automatically recover to idle after one continuous
second of fresh, fault-free feedback and confirmed stopped axes. The stability
period is the `heartbeat_recovery_seconds` ROS parameter. This covers motor CAN
heartbeat loss and Orin heartbeat loss; operator emergency, controller faults,
and script/action-stream failures still require explicit recovery. No policy
restart, arming, or position command is issued by automatic recovery.

After resolving the underlying cause, call `/rpi/supervisor/recover` with `{}`.
Recovery sends Clear_Errors to every configured motor controller, including
axes with encoder/controller faults, then applies the original stopped-axis
recovery checks. Local fault stops retaining healthy motor holds still require
fault-free feedback. An all-axis operator stop can return to idle while axes
remain disarmed; this does not certify that a persistent hardware fault is fixed.
Recovery does not calibrate, home, arm motors, or send position targets.
Release the physical switch before later
re-arming, and wait for idle status before continuing.
Recovery requires fresh feedback, no actuator faults, and every axis either IDLE
or healthy in closed loop. It clears the command latch without changing states
or targets; status becomes `idle`, and scripts/policy require explicit requests.
Returning healthy feedback alone never resumes them.

The explicit e-stop, link/action watchdogs, stale Foundation stream, unhealthy Pi,
script timeouts and process exit retain `stop_behavior: idle_all`. An e-stop
overrides a holding fault immediately and requires every axis IDLE before
recovery. A holding fault also escalates to all-axis IDLE if the Pi or Foundation
state stream becomes unhealthy.

Defaults: 250 ms action age, 500 ms heartbeat/probe/body age, 150 ms RTT, 50 ms
jitter, 20 ms future-clock tolerance, and 80 C Pi temperature. CPU headroom
below 10% produces a warning but does not block the supervisor. ROS parameters
on the nodes configure these thresholds. Jitter is an
EWMA (alpha 0.2) of successive RTT differences. Heartbeats carry their own sequence
and latest action sequence; status reports both alongside the accepted sequence.
Probe echoes are matched to outstanding Pi requests and consumed once.

## Script registry and Orin services

Built-ins are `startup`, `shutdown`, `emergency`, `home`, `calibrate`,
`full_calibrate`, and `clear_errors`. Maintenance explicitly disarms, clears faults,
waits for each motor operation, then requests and confirms closed loop per axis.
Arming sends only controller state 8. It sends no control/input-mode,
trajectory-limit, or target writes; the ODrive handles closed-loop entry using
its existing configuration. Entering the supervisor's `holding` mode does not
itself write a hold target. Explicit
position moves select position/trapezoidal mode automatically and enter closed
loop if idle, without resetting speed or acceleration limits. Targets are sent
after closed-loop feedback so controller startup cannot overwrite them.
Service success means the request was sent; scripts wait for body-state
confirmation before advancing.
Install a Python entry point under `catbot_supervisor.scripts` to add a script
without editing the node. The entry point loads to a `ScriptFactory` instance
from `catbot_supervisor_pi.scripts`; `ScriptFactory.build(names)` receives the
complete actuator-name tuple and returns `StepInterface` strategy objects
from `catbot_supervisor_pi.step`, such as `MotorStep`, `JobStep`,
`WaitStateStep`, `WaitCycleStep`, `WaitClearStep`, `WaitReadyStep`,
`WaitLinkStep`, `WaitHealthStep`, and `WaitPolicyStoppedStep`.
Existing script names cannot be overridden. Plugin factory steps keep their
constructed timeouts; `OperationalSettings` timeout budgets apply only to
built-in factory steps through each step's named `timeout_policy`. Startup waits for previous policy cleanup; shutdown waits
for the Orin heartbeat to confirm that the policy process group was reaped.
Every step has a timeout. An emergency replaces the active runner without waiting
for a pending remote response. Custom scripts run under the same closed gate and
local health/link checks as maintenance scripts.

Orin's `/orin/supervisor/job` (`SupervisorJob`: `name`, `start`) starts/stops only
registered commands. `policy` is reserved and constructed from policy parameters;
its child gets a new session on each restart. Add recording or telemetry jobs with
`jobs_json`, a JSON object mapping names to argv arrays. There is no arbitrary
command field in the service. Launch accepts `jobs_json` as a string. For example:

```bash
ros2 launch catbot_supervisor_orin orin.launch.py \
  policy_bundle:=/absolute/path/to/bundle \
  'jobs_json:={"record":["ros2","bag","record","/policy/metrics"]}'
ros2 service call /orin/supervisor/job catbot_interfaces/srv/SupervisorJob "{name: record, start: true}"
```

The Orin service uses process groups, bounded SIGINT/SIGTERM/SIGKILL escalation,
and child reaping. Its periodic heartbeat reports degraded policy/job state and
raw probe/action sequence facts. It never selects a robot mode or judges the Pi
link. Foundation has no worker, job registry, script registry, or policy imports.

## Pi measurement and remaining hardware checks

`/rpi/supervisor/status` includes one-second Linux `/proc` samples for aggregate
CPU headroom and Foundation process CPU (100% means one core), NIC operstate, and
Pi thermal-zone temperature. The first CPU sample is unknown until two counters
exist. Low or unavailable CPU headroom and unavailable Foundation CPU measurements
produce warnings rather than blocking ready/running; missing network or temperature
health remains a blocker. Foundation process restarts reset the CPU delta. Record
status while the policy runs on Orin with Foundation, sensors, and network traffic under representative
load:

```bash
ros2 topic echo /rpi/supervisor/status catbot_interfaces/msg/SupervisorStatus
```

The reported policy-only baseline is approximately 50% of one Pi core without
Foundation, supplied in the task. It is labeled as a reported historical baseline,
not a new measurement. Compare Foundation's measured process CPU and the Pi's
aggregate idle headroom under the combined workload; retain the raw capture and
its duration. These software tests do not prove CPU headroom improvement or
validate physical calibration, emergency motion, temperature, SSH, or CUDA.

ROS/DDS publisher identity is not an access-control boundary. Provision the
robot's ROS permissions so Orin cannot publish directly to Foundation command
endpoints or forge Pi acknowledgements. A Pi process/OS crash also needs the
motor/controller watchdog or an independent hardware stop: a software script
cannot execute after the Pi has died.

## Orin service contract (status JSON version 1)

In boot and idle, a fresh valid action may advance past a missing sequence while
the gate remains closed. Duplicate or reordered actions remain rejected. Ready,
holding, and running require consecutive action sequences; a gap while ready or
running triggers the existing fail-latched emergency path. A gap while holding
invalidates action freshness, so a run request cannot use the prior action.

There is no automatic policy restart. Pi action/heartbeat freshness defaults are
500 ms and 1 second; explicit launch settings take precedence. A freshness
violation blocks forwarding immediately and latches emergency if it persists for
`freshness_latch_seconds` (default 1 second). A recovered heartbeat cannot clear
an ongoing action-stream failure. Fresh valid actions must pass all gate checks;
hardware faults, malformed/replayed actions, and sequence faults still latch
immediately. Before a peer is first observed, bounded boot grace reports waiting
with motion blocked. Orin's default Pi probe lease is 1 second after first receipt.

The worker warms TorchScript's profiling and optimized execution paths and
synchronizes CUDA before reporting ready. Preparation publishes no targets and
does not advance episode history. Policy actions are stamped when published;
feedback age remains checked separately before publication.

`SupervisorJob` keeps the legacy `name` + `start` fields. Its new `operation`
field accepts `start`, `stop`, or `restart`; empty uses the legacy bool. Restart
queues one replacement behind bounded process-group cleanup. Repeated requests
coalesce, stop cancels a replacement, and preflight/lease are rechecked before
spawning. Requests report acceptance; they do not claim that cleanup/load ended.

```bash
ros2 service call /orin/supervisor/job catbot_interfaces/srv/SupervisorJob "{name: policy, operation: restart}"
ros2 service call /orin/supervisor/get_status catbot_interfaces/srv/GetSupervisorStatus "{name: policy}"
# Preferred robot restart path: closes the gate, disarms, restarts and re-arms;
# explicit /rpi/supervisor/run is still required afterwards.
ros2 service call /rpi/supervisor/script catbot_interfaces/srv/RunScript "{name: restart_policy}"
```

`GetSupervisorStatus` accepts an empty name for all jobs. `status_json` contains:
`version: 1`, `jobs` (state, PID, exit code, error), `policy` (session, ready,
verified, bundle_id, load_error), `preflight` (passed/reason), `clock` (offset,
uncertainty/reason), `tags`, and `resources`. Unknown job names fail explicitly.
States are stopped, running, stopping, restarting, and failed. Loading/verified
readiness is reported separately from the job's process existence.

## Orin system actions (restart / reboot)

Two `std_srvs/Trigger` services on the Orin Supervisor take the whole system
down through systemd, never by killing the supervisor's own process tree:

```bash
ros2 service call /orin/supervisor/restart_ros std_srvs/srv/Trigger "{}"
ros2 service call /orin/supervisor/reboot_system std_srvs/srv/Trigger "{}"
```

`restart_ros` restarts the installed `catbot-orin.service` unit (the single
service that launches the whole physical system); `reboot_system` reboots the
Orin machine, and the same unit relaunches the system on boot. Both are
scheduled 2 s ahead as a detached `systemd-run` transient unit, so the service
reply is delivered before anything stops, and both end in the disarmed boot
state with no auto-resume. The supervisor runs them with `sudo -n`;
`services/install.sh` in catbot-orin installs a sudoers rule granting the
service account exactly these two command lines and nothing else.

Both refuse unless the Pi Supervisor's latest status (no older than the Pi
lease timeout) proves the robot is safe to take down: mode `idle` with no
script running (disarmed), or mode `emergency` with reason
`operator emergency`, also with no script running. Any other mode, a
non-operator emergency, a running Pi script, or a missing/stale Pi status is
refused with the reason in the response message. A successful call latches:
further system-action calls are refused until the restart/reboot lands.
`get_status` reports the latched action as `system_action_pending`.

A policy worker reports verified only after metadata/checksum validation and
actor loading. Bundle ID is the SHA-256 of the serialized policy actor, distinct
from the physical model hash. `PolicyReady` is tied to the current process session;
old readiness cannot arm a replacement. The managed policy also waits for a
matching `/policy/contract` from the feedback bridge, including model hash,
policy contract, settings and mapping. Hardware and simulation both use this check;
supervised action routing is independent of simulation mode.

Before policy start, the Pi startup script waits for the Orin preflight verdict.
Orin publishes `ClockProbe` and Pi returns `ClockReply` with receive/send times.
Orin computes the four-timestamp offset and half-RTT uncertainty bound, rejects
replays, delayed replies and local clock steps, and requires
`abs(offset) + uncertainty <= clock_tolerance` (50 ms default). Clock advisory
warnings are logged when that conservative bound reaches 20 ms while remaining
within tolerance. Estimates expire after two
seconds. Orin also requires known temperature below 80 C and at least
1 GiB free disk. The bounded compute allocation probe in the selected CPU/CUDA
inference environment and CPU/memory telemetry failures produce log warnings
rather than blocking preflight. Actual policy load, verified contract, and fresh
actions are still required before policy motion. The ROS interpreter never imports
PyTorch. Other preflight failures remain visible in the heartbeat and get_status
and block starts and replacements.
`/orin/supervisor/telemetry` is typed `OrinTelemetry`, published at 1 Hz: aggregate
CPU use, Jetson sysfs GPU load where available, maximum exposed thermal-zone
temperature, memory used/total, disk free/total, run ID, git commit, scenario and
verified policy bundle ID. Unknown floating measurements are NaN, with validity
and GPU-availability flags; status JSON uses null. Missing temperature or disk
facts fail preflight; CPU/memory telemetry errors are advisory. A missing GPU load
sensor is explicitly unavailable and never treated as zero usage. Policy inference metrics remain `/policy/metrics`.
Run ID defaults to the selected policy run ID or a generated session tag; it can
be set using `supervisor_run_id`. Set `git_commit` explicitly if launching outside
a Git checkout. `disk_path`, resource sys/proc roots and thresholds are parameters.

Both hosts must rebuild/source the updated generated interfaces together. The Pi
retains its own launch/config; Orin deployment configuration belongs in the Orin
repository. Recording/rosbag coordination, capture rotation and offline/shadow
simulation scheduling remain deferred and are not implemented by these APIs.

## Clickable software e-stop in Foxglove

For homing and policy controls together, import
[foxglove/main-dashboard.json](https://github.com/RIT-MDRC/catbot-orin/blob/dev/foxglove/main-dashboard.json). It includes:

- **Zero all** runs local `zero_all` and moves every configured actuator to its existing logical zero.
- **Motor calibration**: explicitly runs the existing motor calibration script.
  `calibrate` and `full_calibrate` run the complete sequence below. They can move
  hardware, clear faults, and finish with all motors armed/holding. `home_robot`
  remains the separate homing-only script and never clears faults.
- **Start policy (no motor commands)**: calls the Orin job service with
  `{"name":"policy","operation":"start"}`. It loads/starts inference only;
  it does not start any Pi script, arm motors or enable policy forwarding.
- **Stop policy — keep holding**: the Pi closes forwarding before requesting
  policy stop. Armed motors stay in local holding mode.
- **RUN — ENABLE POLICY MOTION**: explicitly enables forwarding from READY or
  local HOLDING, only with fresh healthy policy actions and ready body/Pi.
- **Pause policy motion — hold**: pauses forwarding but keeps motors armed.
- **E-STOP — DISARM**: aborts and disarms; also requests policy stop.
- A status/prompt panel, editable confirmation, Orin status query, and
  **Run named script** panel. `available_scripts` in Pi status lists built-ins
  and installed entry-point scripts; enter any registered name to start it.

Starting policy from Foxglove requires the Orin Supervisor and its normal
sensing/kinematics providers to be launched and healthy. A bridge-only launch
supports local homing but does not provide policy services or observations.
The CPU worker must match the selected training run's configuration before
using the physical scenario; the button cannot repair a failed provider.
The Pi `run` service retains all existing readiness/fresh-action checks.

### Full calibration and ordered homing

The Motor calibration button requests `calibrate`; `full_calibrate` is an alias
for the same robot sequence. It does not start policy or enable forwarding:

1. Disarm the complete roster, confirm IDLE, clear errors, and confirm clear.
2. Request controller FULL_CALIBRATION_SEQUENCE (state 3) for all 12 actuators
   in one batch, without waiting on individual motors. Track each actuator's
   calibration substates and require every actuator to return to fault-free IDLE
   before continuing (60-second timeout).
3. Request closed loop for all four abduction/adduction actuators:
   `fla, fra, bla, bra`, confirming readiness for each. They hold while the
   following homing stages run, until their own homing stage is requested.
4. Home all knees and flexion/extension actuators together:
   `flk, frk, blk, brk, flf, frf, blf, brf`. Wait for all eight to finish homing
   and return to IDLE, then request closed loop for
   each member, confirming closed-loop readiness before continuing.
5. Repeat that homing/completion/arming barrier for `bla, bra`.
6. Command the already armed `flf, frf` to absolute logical **+30 degrees** and
   wait for valid, settled measured feedback (15-second timeout).
7. Continue automatically after the front flexion joints settle.
8. Home `fla, fra` together, wait until both have finished and returned to IDLE,
   then arm/confirm them as above.
9. Move **all 12 actuators** together to absolute logical **0 degrees** and wait
   for valid, settled feedback from every actuator (15-second timeout). Finish
   in local `holding`, with forwarding off.

Each homing group has a 30-second completion timeout. Faster axes cannot advance
the group barrier; each must be observed active and then IDLE. Arming is rejected
if any actuator is still homing. Pi health, fresh complete Foundation feedback,
and all reported fault fields remain checked during the sequence and operator
pause. Actuator faults preempt into latched emergency while healthy closed-loop
axes hold; active homing/calibration axes receive IDLE. Timeouts IDLE all axes.
Actuator fault, missing-heartbeat, and not-ready errors include the reported
axis state, heartbeat availability, and all five raw fault masks with Foundation's
decoded flag names. Zero masks show `[NONE]`; a nonzero mask with no decoded names
shows `[UNDECODED]`. These details also appear in the supervisor status reason.
Motor commands are sent over CAN individually within a batch; their controller
operations overlap rather than being serialized by per-axis completion waits.

ODrive 0.5.6 expands state 3 into individual calibration tasks rather than
reporting state 3 throughout; see its
[state machine](https://github.com/odriverobotics/ODrive/blob/fw-v0.5.6/Firmware/MotorControl/axis.cpp).
This software checks observed task activity, return to IDLE, faults and eventual
closed-loop readiness; it does not introduce a separate controller calibration
result message or prove physical calibration.

If the physical scenario's worker reports
`Catbot config must contain exactly the CatbotConfig settings`, stop that launch
and align the CPU rollout environment to the selected run's recorded training
revision. From the Orin workspace after sourcing its ROS overlay:

```bash
/usr/bin/python3 - <<'PY'
from pathlib import Path
from catbot_policy.rollout_setup import prepare_rollout
workspace = Path.cwd()
prepare_rollout(
    workspace / "external/catbot_sim_rollout",
    workspace / "src/catbot_policy/artifacts/selected",
)
PY
```

Use the actual run directory if launching an explicit run instead of `selected`.
This existing helper pins/locks/syncs the simulator's `.venv` from the manifest,
then validates the saved config; it does not modify policy `.venv-cuda`. After it
succeeds, launch `catbot_launcher physical_orin.launch.py` with the correct
`workspace` argument to provide the Orin Supervisor and observations. Homing
alone needs only Foxglove Bridge and does not need this repair.

Import [foxglove/software-estop.json](https://github.com/RIT-MDRC/catbot-orin/blob/dev/foxglove/software-estop.json) using
Foxglove's **Layouts > Import from file**. It provides a red **E-STOP — DISARM**
button and a supervisor status panel. Both files use Foxglove's exported
`configById` / `layout` format, with `CallService` panel IDs. The programmatic
SDK's `version` / `content` format is not a layout-import file. The extension
and layouts live in catbot-orin's `foxglove/` directory and are published as
GitHub Release assets there.

Connect to the robot's live Foxglove Bridge. Its `services` capability must be
enabled and its `service_whitelist` must permit `/rpi/supervisor/emergency`.
The bridge can run on either host if it can discover the Pi's ROS services.
No additional e-stop daemon is needed: this calls the existing Pi Supervisor
`std_srvs/srv/Trigger` service with `{}`. The button has no confirmation dialog.

To add the button to an existing layout (or on a Foxglove version that cannot
import this schema), add a **Service Call** panel with these settings:

| Setting | Value |
| --- | --- |
| Service name | `/rpi/supervisor/emergency` |
| Request | `{}` |
| Button title | `E-STOP — DISARM` |
| Button color | `#d32f2f` |
| Editing mode | Off, after entering the request |
| Timeout | 3 seconds |

Clicking latches Pi emergency mode, closes policy forwarding, replaces any
active script/operator prompt with the disarm sequence, and asynchronously
requests the Orin policy to stop. The Pi retries disarming until fresh body
feedback confirms all axes are IDLE. Service acceptance is not confirmation
that hardware has stopped: inspect `/rpi/supervisor/status` and
`/body/state/error` for mode, faults and actual axis state.

Foundation also latches out move and arm requests during emergency, including
queued explicit moves. Clearing errors does not clear this latch. Recovery is a
separate explicit `/rpi/supervisor/recover` Trigger call after confirmed IDLE;
the Pi waits for Foundation's acknowledgement before reporting idle. It does
not resume the interrupted script or motion. The layout
deliberately has no recovery/run button next to the e-stop.

This is a software disarm, not a power cut or a guaranteed physical stop. Motor
IDLE removes active holding torque, so support the robot. It requires a working
Foxglove/ROS connection, Pi process and motor communication; retain a physical
e-stop for failures of those components.

References: [Service Call panel](https://docs.foxglove.dev/docs/visualization/panels/service-call),
[layout import](https://docs.foxglove.dev/docs/visualization/layouts).
The JSON follows the shape of Foxglove's
[exported example layouts](https://github.com/foxglove/tutorials/blob/main/integrations/ros1/transforms/foxglove_layouts/Transforms.json).
Live Foxglove rendering and physical disarm still require target verification.

On Ctrl-C or launch SIGTERM, the Pi supervisor keeps ROS alive for a bounded
disarm attempt before destroying the node/context. Foundation independently
requests motor IDLE and closes CAN before shutting down its context. Repeated
termination signals are ignored during this bounded cleanup; SIGKILL still
cannot run cleanup. An externally invalidated ROS context is not used for
supervisor service calls.

## Robot homing sequence (`home_robot`)

Call `/rpi/supervisor/script` with `{"name":"home_robot"}` from Foxglove's
Service Call panel, or use:

```bash
ros2 service call /rpi/supervisor/script catbot_interfaces/srv/RunScript '{name: home_robot}'
```

The sequence is implemented in `catbot_supervisor_pi/scripts.py:home_robot`:

0. Reject stale/missing actuator state, missing heartbeats, or any nonzero axis,
   motor, encoder, sensorless or controller error flags. Never clear errors.
1. Disarm all axes and confirm IDLE, then home knees and flexion/extension in one
   batch: `flk, frk, blk, brk, flf, frf, blf, brf`. Wait for all eight to finish
   and return to IDLE before arming each and confirming readiness.
2. Command `flf` and `frf` to absolute **+30 degrees** in Foundation's logical
   joint coordinates, using the configured trajectory profiles. Require fresh,
   valid post-command feedback within 1 degree, with speed at most 1 degree/s,
   before advancing (15-second timeout).
3. Prompt: confirm that the front legs are clear. Respond through
   `/rpi/supervisor/respond` with `{"name":"<current operator_prompt.id>"}`.
   The prompt appears in `/rpi/supervisor/status` and expires after 120 seconds.
4. Home abduction/adduction: `fla`, `fra`, `bla`, `bra`.

The first group requests homing (controller state 11) as one batch and observes
each member homing then returning to IDLE (30-second completion timeout).
No arming occurs until the complete group finishes. Abduction runs one actuator
at a time: observe homing then IDLE, request closed loop only, and confirm
readiness before starting the next motor. There is a 15-second buffer after each complete homing group,
after the front joints reach +30 degrees, and after operator confirmation before
abduction/adduction starts. These four buffers add 60 seconds to the sequence;
they are pauses after completion, not replacements for feedback checks or
operation timeouts. Fault/link/health checks and the e-stop remain active during
every buffer.
This keeps previously homed axes in closed loop while later axes home. Their
arming sends no controller-mode or target commands. The front
flexion joints keep their +30-degree targets through the prompt and final group.
Successful completion leaves all axes in local `holding` mode, with policy
forwarding disabled. Starting policy through the Orin job service does not arm
or move anything. Once a verified policy produces fresh actions, an explicit
`run` request may transition from HOLDING to RUNNING after local/link checks.

The complete standard twelve-actuator roster is required; unknown/incomplete
rosters are rejected. Initial faults reject the request without starting the
sequence. During execution every tick checks all axes for faults, even while
waiting for the operator. A fault, stale state, Pi health failure, rejected
operation or timeout aborts to the latched emergency disarm path. Use the
Foxglove e-stop above to abort manually. There is no automatic retry or error
clearing. Inspect the fault reason in `/rpi/supervisor/status`.

This uses controller-configured homing/endstops and logical joint calibration;
it does not establish their physical correctness or write offsets. Pi health and
Foundation freshness/fault checks remain active. This script does not require an
Orin supervisor, policy worker, simulator or camera. Deploy/rebuild the Pi
package before use; local tests do not validate hardware travel or clearance.

For local homing, run `ros2 launch catbot_supervisor_pi rpi.launch.py` on the Pi.
On Orin, source ROS and the workspace, then run only
`ros2 launch foxglove_bridge foxglove_bridge_launch.xml`. Both hosts must share
the ROS domain/discovery configuration. Connect Foxglove to `ws://<ORIN-IP>:8765`
and call `home_robot` as above. The physical scenario launcher is unnecessary
for this test and starts a kinematics worker that depends on saved policy files.

## Move to logical zero

The registered scripts `zero_flk`, `zero_fra`, and so on select one configured
actuator by name. `zero_all` selects the entire configured roster. Start the
all-axis move using the Foxglove **Zero all** button and
monitor `/rpi/supervisor/status` for progress or errors. For example, its request
for all axes is `{"name":"zero_all"}`.

The supervisor accepts this script in idle, ready, or holding mode with no active
script. Pi network and temperature health must pass, and the complete Foundation
roster must have fresh heartbeats and clear fault flags. Foundation separately
checks the motion latch, encoder feedback and target limits when it receives the
move. An accepted service response means the sequence has started. Watch the
status reason and script error, plus Foundation logs for rejected commands.
The script allows 5 seconds for closed-loop readiness, then 15 seconds for fresh
positions within 1 degree of zero and speeds at or below 1 degree per second.

`zero_all` requires fresh, fault-free feedback and idle or closed-loop axes. It
requests a zero-degree position through Foundation's automatic closed-loop move
path, then waits for all axes to report ready and settle at zero. Individual
`zero_<axis>` scripts require all axes already ready in closed loop. Neither
operation homes, calibrates, establishes the encoder zero, or starts policy.
Check that the existing logical reference is valid, the robot is supported, and
its path is clear before requesting motion. Emergency control preempts the script.

## Example: operator prompted homing/calibration from Foxglove

`sample_home` and `sample_calibrate` are editable examples in
`catbot_supervisor_pi/scripts.py:prompted_maintenance`. They disarm and clear faults,
then ask for confirmation before each axis's controller operation. After all
operations, the existing maintenance sequence requests closed loop without
rewriting controller configuration or position targets. Policy forwarding remains
paused until an explicit `run` request.
They require healthy Pi/body telemetry but no Orin policy. Completion leaves
local holding mode; policy forwarding remains disabled until explicitly enabled.

`sample_home` requests ODrive state 11 (controller-configured homing).
`sample_calibrate` requests state 4 (motor calibration). Neither measures a joint
zero, writes encoder offsets, saves controller configuration, or verifies physical
homing/endstop setup. Adapt the procedure and prompts before hardware use.

1. Rebuild/source `catbot_supervisor_pi` on the Pi and launch the supervisors as above.
2. Connect Foxglove through Foxglove Bridge with service calls enabled and the
   supervisor services permitted by its service whitelist.
3. Add a **Service Call** panel for `/rpi/supervisor/script`. Enter the JSON request
   `{"name":"sample_home"}` (or `{"name":"sample_calibrate"}`). Acceptance means
   the sequence started, not that calibration completed.
4. Add a **Raw Messages** panel for `/rpi/supervisor/status`. Expand the
   `SupervisorStatus` message directly; `operator_prompt` contains `id` and `text`
   while waiting.
5. After checking the requested setup, use another **Service Call** panel for
   `/rpi/supervisor/respond`, entering `{"name":"<current operator_prompt.id>"}`.
   Each ID works once for that prompt only. Early, duplicate, expired and replaced
   prompts are rejected. The next tick continues the script.
6. To abort, call `/rpi/supervisor/emergency` with `{}`. This preempts the prompt,
   closes the gate and requests IDLE. A 120-second unanswered prompt also fails
   into the existing latched emergency path. Existing link/health watchdogs remain
   active while waiting.

The same response works from a Pi terminal, without blocking a ROS callback:

```bash
ros2 service call /rpi/supervisor/script catbot_interfaces/srv/RunScript '{name: sample_home}'
ros2 topic echo /rpi/supervisor/status catbot_interfaces/msg/SupervisorStatus
# Copy the current prompt ID after checking the setup:
ros2 service call /rpi/supervisor/respond catbot_interfaces/srv/RunScript '{name: REPLACE_WITH_CURRENT_PROMPT_ID}'
```

This reuses `RunScript.name` as the response ID so no generated interface rebuild
is needed. Operator input currently supports confirmation; abort uses emergency.
For numerical offsets or multiple choices, add a dedicated typed response service
with prompt ID and validated values when the physical procedure is defined.
A future custom Foxglove panel can render prompt text and a Confirm button using
these same endpoints, avoiding manual ID copying. A terminal helper could likewise
use `input()` in its own process and call the response service afterwards.

Foxglove reference: [Service Call panel](https://docs.foxglove.dev/docs/visualization/panels/service-call).

## Session capture and idle jobs

Orin's `/orin/supervisor/job` service reserves `recording` for primary rosbag2
MCAP capture (`start` / `stop`). Install `ros-humble-rosbag2-storage-mcap` on
Humble. Bags split every 60 seconds or 256 MiB. `recording_directory` defaults to
`~/.local/share/catbot/recordings`. The supervisor owns one capture session
folder per run under that root, claimed by both the policy job and the
recording job: whichever starts first mints the folder, the other attaches to
it, and it is marked `complete` only once both have stopped. The folder holds
`metadata.json` (configuration, run/scenario, operator, git revision, bundle
identity, and measured clock status), the policy journal (below), and the MCAP
bag under `mcap/` — a recording restarted within the same session writes
`mcap-2/`, and so on, since rosbag2 refuses an existing output directory.
Explicit `recording_topics` include policy feedback/actions, state, supervisor
status and parameter changes. Disk-reserve exhaustion stops the managed bag
process. Completed sessions rotate to retain ten; active/incomplete captures
are preserved. The live session folder and its claims are reported as
`capture` in the supervisor `get_status` response.

The supervised policy writes its segmented source JSONL backup into that same
session folder (`source-*.jsonl`, with its own `journal-metadata.json`); a
restarted policy continues the segment numbering rather than appending to the
previous journal. It freezes feedback/actions before ROS delivery and records
gate acknowledgements. A bounded writer thread keeps filesystem I/O off
control callbacks. Overflow and write errors are reported; capture is not
claimed lossless under arbitrary disk stalls. Segments contain ordered
complete lines and both wall and monotonic times; an interrupted final partial
line can be discarded during recovery.

`offline_jobs_json` is a name-to-argv allowlist for rollout/evaluation/replay
commands. Submit these names through the same job service. Requests coalesce in
a bounded FIFO. Only one runs, with a fresh Pi idle/no-script confirmation and no
policy process. Leaving idle or losing the lease cancels active and queued work.
Policy startup waits for process-group cleanup. Workers run at nice 15 with a
600 CPU-second limit and 2 GiB address-space limit. The worker entry point also
accepts `--cpu` affinity when configuring a different envelope. Live shadow
simulation remains disabled pending an on-device A/B timing test.

Foundation exposes `policy_gain_scale` (0.1–1.0), plus each actuator's
`position_gain`, `velocity_gain`, `integrator_gain`, `speed_motor_turns_s`, and
`accel_motor_turns_s2` through ROS parameters for Foxglove. Supply the three gain
baselines from the actual ODrive configuration; the initial -1 sentinel disables
gain writes until configured. Scale starts at 1.0 and moves at most 0.05 per 100 ms.
For group control, Foundation exposes `abduction.speed_motor_turns_s`,
`abduction.accel_motor_turns_s2`, and `abduction.gain_scale`, with corresponding
`flexion.*` and `knee.*` parameters. The groups are abduction (fla/fra/bla/bra),
flexion (flf/frf/blf/brf), and knee (flk/frk/blk/brk). A speed or acceleration
update writes that limit to each axis in the group. Foundation keeps the
per-axis and group fields synchronized with its retained (last-sent) limits:
paths that change applied limits without a parameter write — the startup
profile push, calibration restore, an explicit profile reset — update the
parameters to match, and a 1 Hz reconciliation repairs any remaining drift,
including a group field made stale by a per-axis update. A group limit shows
-1 when its axes have different retained limits. The values are Foundation's
last-sent record, not firmware readback (CANSimple has no trap-traj readback).

Group gain scales range from 0.1 to 1.0 and multiply the global
`policy_gain_scale` and each axis's three configured gain baselines. They start
at 1.0 and ramp by at most 0.05 every 100 ms. Set `<group>.position_gain`, `<group>.velocity_gain`, and
`<group>.integrator_gain` to the actual ODrive baselines to configure all axes
in a group at once, or set their existing per-axis baselines individually.
Every axis in the selected group must have all three gain baselines configured
before its scale can be changed.
The global scale remains available and requires all axes' baselines.

No parameter update arms a motor. Speed is motor turns/s and acceleration is motor
turns/s², including nonlinear knees. Parameter changes are logged and recorded in
MCAP through `/parameter_events`. CAN batches cannot be rolled back if a later
write fails; rejection reports that earlier writes may have applied.

Runtime profiling, capture status, shutdown semantics, and extension priorities
are documented in catbot-orin's `docs/RUNTIME_PERFORMANCE.md`.

### Rebooting motor controllers

On the Pi, select either actuator on a board, several actuators, or all six boards:

```sh
ros2 service call /rpi/supervisor/reboot_controllers catbot_interfaces/srv/RebootControllers '{actuator_names: [bla, brf]}'
ros2 service call /rpi/supervisor/reboot_controllers catbot_interfaces/srv/RebootControllers '{all_controllers: true}'
ros2 topic echo /rpi/supervisor/status --field missing_controller_heartbeat_axes
ros2 param set /rpi_supervisor controller_reconnect_timeout 15.0
```

The six boards pair adjacent CAN axes (0/1 through 10/11). The response identifies
each board by its even axis ID. Foundation sends one frame per selected board in
a batch. The supervisor tracks both axes of each board concurrently. The command
requires disarmed idle mode or operator emergency. The normal emergency recovery
procedure is required afterward. The response distinguishes successful CAN sends
from boards observed with fresh heartbeats on both axes. The status topic keeps
listing missing axes after the service returns, including after a timeout.
The Pi supervisor parameter `controller_reconnect_timeout` defaults to 10.0
seconds and applies to the next request. Set it in the node's ROS parameter
file for a persistent override.


### Policy hardware-motion activation

`/rpi/supervisor/run` deliberately does not touch trap-traj speed or
acceleration: whatever the operator set through the tuning panel stays in
effect, so policy can run at non-default speed/acceleration configurations.
It starts a fresh Policy worker session automatically, including
when a worker is already running after idle. The service waits up to
`policy_startup_timeout_seconds` for verified readiness and a fresh measured-pose
Policy action before opening forwarding and returning success. It rejects missing,
stale, invalid or disarmed actuators immediately. Orin also checks the measured
pose against the selected policy's command ranges before starting its process.

The first forwarded target holds the measured hardware pose. Until Pi acknowledges
that target, the worker keeps refreshing the held pose and does not advance its
episode history or gait timing. Startup then applies the bundle cosine blend
(`startup_blend_steps`, for example 25 steps), seeded from the measured pose.
After the blend, smoothed Policy actions go directly to the joint mapping and
the MC trap-traj catches up. There is no policy-side rate cap, and action history
retains the smoothed/blended action before hardware clamps. Gate freshness,
session and sequence checks continue to apply. Calibration restores profile
limits on normal completion, stop, emergency, recovery and Foundation shutdown.

A failed enable leaves forwarding closed and returns/logs the specific failure.
Every explicit retry checks current fresh Pi status and the measured startup pose;
an earlier rejection never substitutes for current machine state. Orin keeps only
the latest received Pi message and rejects missing or stale messages. Hardware
readiness and positions are derived from that message when needed.

Orin's `policy.last_start_failure` is timestamped history, not an enable gate.
Heartbeat `load_error` describes only a present Policy worker; an old rejection is
not republished there after the worker has stopped. The Pi status field
`policy_startup_error` reports the latest enable failure, including limit-send
failures, and clears on the next explicit enable attempt. Real emergency/recovery
gates remain authoritative, and recovery never automatically enables motion.
