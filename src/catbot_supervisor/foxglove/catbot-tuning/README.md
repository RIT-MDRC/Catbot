# Catbot actuator tuning panel

Install `../ritmdrc.catbot-tuning-0.1.7.foxe` in Foxglove, then import the
adjacent `../main-dashboard.json` layout. Installing a local extension may
require a Foxglove developer seat. The panel needs a live ROS 2 Foxglove Bridge
connection with parameter access to `/foundation_node`. It polls Foundation's
`/foundation_node/get_parameters` service every two seconds and accumulates
live parameter reports, so the sliders show the speeds and accelerations
actually set on Foundation at startup and after any external reset or
another client's change, without fighting an in-progress drag.

Each joint group (abduction, flexion, knee) has a paired speed and
acceleration control. The speed controls set
`abduction.speed_motor_turns_s`, `flexion.speed_motor_turns_s`, and
`knee.speed_motor_turns_s` (0.1–50 motor turns/second, including Foundation's
configured default of 1 turn/second). The acceleration controls set
`abduction.accel_motor_turns_s2`, `flexion.accel_motor_turns_s2`, and
`knee.accel_motor_turns_s2` (0.1–60 motor turns/second², covering the
configured profile defaults of 40 for the standard transmissions and 60 for
the knee). Sliders and numeric inputs
require the ROS parameter to be available. Slider release or numeric entry
sends a request; if no matching ROS value arrives within three seconds the
control restores the last report and shows a warning; an external change that
supersedes a pending request replaces it without a warning. Mixed and
out-of-range values are labeled. Reported ROS
parameter values are not motor firmware readback or an acknowledgement of motor
application.

For development, run `npm ci` once, then run `./scripts/package-extension.sh`
to run the tuning and manual panel tests and build the `.foxe` package in the parent
`foxglove` directory, alongside the dashboard.
Install that package and reload Foxglove to use an updated extension.

Version 0.1.1 names each reason manual controls are disabled: missing service-call
support, missing or stale supervisor/position/health/limit updates, an active
script or policy, or the supervisor's emergency reason. Each reason includes a
next step. Individual actuators also explain missing heartbeats, controller
faults, invalid position feedback, or missing travel limits. Failed service calls
show the returned error. A recording or connection without service-call support
cannot send manual targets; use a live Foxglove WebSocket connection with services
enabled.

The Actuator angles panel displays valid `/body/state/position` feedback and
normalizes angles against Foundation's live `/body/state/limits`. It sends
manual targets through `/rpi/supervisor/manual_position`, never directly to
Foundation. Select release or 20 Hz drag mode in the panel. The Pi rejects
manual requests while policy forwarding or scripts are active, and blocks
policy forwarding while a manual target is active. Requests are accepted only
with fresh feedback, active limits, and a fault-free selected actuator.

The Pi supervisor launch argument `manual_drag_timeout` defaults to 0.5 s.
The server releases its policy-start block after the actuator settles within
1 degree and 1 degree/second, or after 15 seconds. An idle axis can enter closed
loop when a target is requested; its existing logical reference must be valid.
An accepted response confirms supervisor acceptance, not physical arrival.
