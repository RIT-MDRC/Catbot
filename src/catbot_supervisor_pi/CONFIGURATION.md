# Pi launch and hardware configuration

Launch settings are owned by the node that consumes them. Foundation freshness
checks, Pi state-stream freshness, and Orin policy feedback freshness are separate
settings even when their default values happen to match. No policy observation,
action, mapping, or hardware default is changed by this configuration support.

This document describes what the settings mean and how to override them. It
deliberately does not duplicate default values: `FOUNDATION_DEFAULTS` in
`src/foundation/foundation/configuration.py` and `RPI_DEFAULTS` in
`src/catbot_supervisor_pi/catbot_supervisor_pi/rpi_configuration.py` are the
source of truth, and `ros2 launch catbot_supervisor_pi rpi.launch.py
--show-args` prints the complete launch-argument list with current defaults.

On the Pi, use the existing environment and launch with explicit test overrides:

```bash
ros2 launch catbot_supervisor_pi rpi.launch.py \
  heartbeat_timeout_seconds:=<seconds> encoder_timeout_seconds:=<seconds>
```

When Orin starts the Pi remotely, use the corresponding `rpi_` prefix:

```bash
ros2 launch catbot_launcher physical_orin.launch.py \
  rpi_heartbeat_timeout_seconds:=<seconds> rpi_encoder_timeout_seconds:=<seconds>
```

`catbot_policy catbot.launch.py` (in catbot-orin) also forwards these hardware
launch arguments.
Values are seconds unless their names specify another unit. Operational
values must be finite and positive; CPU headroom cannot exceed 100 percent.
Settings are startup-only and read-only as ROS parameters (the existing manual
control drag-timeout parameter retains its runtime update behavior where present).
Restart the hardware launch to apply changes; omit overrides to restore defaults.
Changing a freshness budget accepts older state; it does not remove a receive backlog.

## Foundation settings

Foundation checks both heartbeat and encoder freshness before reporting ready and
before sending motion commands. Both layers use the same configured budgets.
The motor arm timeout is separate: it bounds the pending idle-to-closed-loop transition.
Foundation launch arguments are the keys of `FOUNDATION_DEFAULTS`: heartbeat
and encoder freshness (`heartbeat_timeout_seconds`, `encoder_timeout_seconds`),
encoder logging (`encoder_log_period_seconds`), motor arming
(`motor_arm_timeout_seconds`), position-state and error-state periods
(`position_state_period_seconds`, `state_check_period_seconds`,
`error_request_period_seconds`), and retained-limits publication
(`limits_publish_period_seconds`).

## Pi supervisor settings

The `action_age`, `heartbeat_age`, `max_rtt`, `max_jitter`, and
`future_tolerance` arguments configure the Orin action/link gate. `body_timeout`
bounds receipt of complete Foundation state, not the age of an individual motor
heartbeat. `heartbeat_recovery_seconds` requires stable healthy feedback before
automatic communication-fault recovery. Recovery never restarts motion
automatically.

Other launch settings are `min_cpu_headroom_percent`, `max_temperature_c`,
`controller_reconnect_timeout`, `network_interface`, and `foundation_pid`
(omit `foundation_pid` to discover the Foundation process). Where manual
control is available, `manual_drag_timeout` retains its runtime update
behavior. Gate defaults come from the node's `Limits` definition, operational
budgets from `OperationalSettings`, and both are exposed through
`RPI_DEFAULTS`. Built-in script overrides do not replace plugin-owned script
deadlines.

## Hardware and protocol files

`hardware_config_file:=/absolute/path/pinconfig.json` selects Foundation's existing
hardware file. It owns CAN bus settings, actuator-to-axis IDs, controller board
groups, motion profiles, linkage geometry and raw controller modes. The Pi launch
reads that same file to supply the supervisor's axis and controller-group roster;
there is no second hand-maintained CAN-ID list.

Each motor can specify `controller_reboot_axis`, the axis on its physical
controller board used to send a board reboot. Every axis on the same board uses
the same representative. The packaged file records the existing six board pairs
explicitly. Older files without the field retain adjacent-pair behavior.

`protocol_config_file:=/absolute/path/hardware_protocol.json` selects the shared
firmware protocol data. Omit it to use Foundation's packaged protocol file.
It contains motor states, control/input mode numbers, CAN command-ID layout, heartbeat command ID and the DBC file location.
Relative DBC paths resolve beside this protocol file. Foundation and the Pi
supervisor load the same protocol before initializing their nodes; Orin's node
settings remain independent. Direct Python/ROS-node users can select the protocol
with `CATBOT_PROTOCOL_CONFIG` before importing Foundation or the supervisor.

The protocol values must match the motor-controller firmware and the selected DBC.
The DBC owns CAN message schemas, command IDs and decoded error fields; existing
ODrive error enums keep their current public imports. Protocol changes require a
full hardware-launch restart. No firmware is modified by editing these files.

Routine encoder debug logs are limited per motor by `encoder_log_period_seconds`.
All feedback samples are still applied; motor fault and state-transition logs remain active.
