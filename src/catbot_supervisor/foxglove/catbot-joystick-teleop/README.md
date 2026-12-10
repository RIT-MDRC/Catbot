# Joystick Teleop — a Foxglove panel

A draggable, spring-back joystick teleop panel for [Foxglove](https://foxglove.dev),
modeled on the built-in Teleop panel but analog instead of buttons.

The built-in Teleop panel (see the
[Foxglove Teleop docs](https://docs.foxglove.dev/docs/visualization/panels/teleop))
publishes `geometry_msgs/Twist` / `geometry_msgs/msg/Twist` on a configurable
topic at a configurable rate, where each button is a **field + value** pair
(field = `linear-x/y/z` or `angular-x/y/z`) and releasing a button can send a
stop message. This panel keeps that exact configuration model — topic, rate,
stop-on-release, field per direction — and makes each direction continuous:
each stick axis is a field plus a max value per direction, scaled by how far
you drag the stick.

The stick itself works like the Catbot web sim joystick: a fixed circular base
defines the max range, the knob drags inside it (clamped to the circle), and
releasing it springs the knob back to center and the command back to 0.

## Install

```sh
npm ci
./scripts/package-extension.sh   # tests, packages, and places
                                 # ritmdrc.catbot-joystick-teleop-0.1.0.foxe
                                 # in the parent foxglove/ directory,
                                 # next to the catbot-tuning package
```

Then in Foxglove: **Profile → Extensions → Install extension…** and pick the
`.foxe` file (or drag it onto the Foxglove window). Add the **Joystick Teleop**
panel from the Add panel menu. Publishing needs a live connection that supports
publishing (e.g. `foxglove_bridge`), same as the built-in Teleop panel.

For development: `npm run local-install` builds and installs into a local
Foxglove desktop app. Tests (jsdom, node:test, same harness style as
catbot-tuning): `npm run test:manual`.

## Settings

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
- `src/index.ts` — registers the panel as `joystick-teleop`.
