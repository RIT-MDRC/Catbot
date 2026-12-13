# Catbot controls extension

One package provides **actuator-tuning**, **actuator-positions**, and
**joystick-teleop** (these are the names in Add panel). The extension appears
as **Catbot controls** in Settings → Extensions.

Install `../ritmdrc.catbot-tuning-0.1.8.foxe` in Foxglove, then import the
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
to run the tuning, positioning, joystick, and teleop tests and build the `.foxe` package in the parent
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

## Joystick installation and migration

The joystick is now included in this extension; no separate joystick package is
needed. Uninstall the old **Joystick Teleop** extension if installed, save any
unsaved layout changes, then reload the layout tab or restart Foxglove. Search
Add panel for **joystick-teleop**. Joystick settings are documented below.

Existing actuator panel IDs are preserved. If a layout used the separate joystick
extension, replace that panel with **joystick-teleop** from **Catbot controls**
and reapply its settings; its extension ID has changed.

## Joystick settings

Open the panel's settings (cog icon) — everything is configurable per panel
instance, so you can run several panels publishing to different topics.

### General

1. **Topic** — topic to publish on (default `/cmd_vel`). Change it to e.g.
   `/policy/cmd_vel` for Catbot.
2. **Message type** — `geometry_msgs/msg/Twist` (ROS 2, default) or
   `geometry_msgs/Twist` (ROS 1). The panel re-advertises when this or the
   topic changes.
3. **Publish rate (Hz)** — rate while the stick is deflected (default 20;
   the built-in panel's button default is 1 Hz, which is too slow for a stick).
4. **Stop on release** — publish one all-zero Twist when the stick is released
   (default on).
5. **Deadzone** — fraction of travel around the center that is ignored
   (default 0.05). Remaining travel is rescaled so full deflection still
   reaches the configured max. The deadzone is drawn as a dashed ring.

### Y axis (up / down) and X axis (left / right)

Each axis has the same settings, mirroring the built-in panel's per-button
field + value:

1. **Field** — which Twist field the axis writes: `linear-x/y/z`,
   `angular-x/y/z`, or None. Defaults: Y → `linear-x` (forward/back),
   X → `angular-z` (yaw).
2. **Control mode** — how the axis value is derived from the stick:
   - **Positional** — value scales with that axis's own displacement only.
     A diagonal push gives each axis ~0.71 of full scale.
   - **Radial** — value scales with the stick's total deflection from center
     (`sqrt(x² + y²)`), signed by that axis's direction. A diagonal push
     reaches full scale on a radial axis. Useful e.g. for forward speed:
     set Y to Radial and X (yaw) to Positional, and pushing diagonally still
     drives at full forward speed while steering proportionally.
   Modes are per-axis, so X and Y can use different modes.
3. **Max (positive direction)** — output at full deflection right (X) or
   up (Y). Defaults: Y 1.2, X 1.0.
4. **Max (negative direction)** — output magnitude at full deflection left
   (X) or down (Y), sent as a negative value. Set it lower than the positive
   max for e.g. a slower reverse.
5. **Invert** — flips the axis sign. X defaults to inverted so that, with the
   default `angular-z` field, pushing right sends a negative angular-z
   (a right turn), matching the built-in panel's right-button default of -1.

If both axes are set to the same field, the Y axis wins (deterministic, no
summing past the configured max).

## Layout

The joystick is always centered in the panel, and its diameter is
`min(panel width, panel height)` minus a small margin for the readout, so it
stays a full circle at any panel size or aspect ratio. The current output
values for both configured fields are shown above the stick.

## Source layout

- `src/JoystickTeleopPanel.tsx` — panel UI, pointer handling, settings tree,
  advertise/publish plumbing.
- `src/teleop.ts` — pure stick → Twist mapping (deadzone, positional/radial,
  per-direction max, invert) with the default config; unit-testable without
  Foxglove.
- `src/index.ts` — registers all three panels (`actuator-tuning`,
  `actuator-positions`, `joystick-teleop`) in this single extension.
