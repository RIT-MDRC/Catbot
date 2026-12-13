# Changelog

## 0.1.8

- Keep sliders in sync with authoritative Foundation values after an
  external reset or another client's change: accumulate live parameter
  deltas instead of replacing them (a delta for one control no longer
  reverts the others to a stale snapshot), and keep polling
  `/foundation_node/get_parameters` every two seconds instead of stopping
  once values first arrive, with a guard so a fetch response cannot
  overwrite a live delta that arrived while it was in flight. An external
  change supersedes a pending request without a misleading warning, and
  a drag that ends without a change no longer leaves editing stuck on.
  External sync never sends parameter requests back.
- Combine joystick teleoperation, actuator tuning, and actuator positioning in one
  Catbot controls extension, preserving existing actuator panel IDs.
- Fix blank actuator panels by preserving host styles and explicitly filling the
  panel slot before positioning the internal scroll viewport.
- Document the joystick panel menu name and migration from the separate extension.

## 0.1.6

- Make both actuator panels (tuning and positions) scrollable. Foxglove
  does not scroll extension panels natively, so content taller than the
  panel was cut off; each panel now renders into an explicit scroll
  region (src/scroll.ts) that owns the panel area, handles wheel events
  itself (pixel and line deltas, consumed so the app never sees them),
  and keeps native touch scrolling via touch-action: pan-y.

## 0.1.5

- Raise the speed sliders' maximum from 20 to 50 motor turns/second
  (minimum 0.1 and step 0.1 unchanged). The cap was panel-only —
  Foundation accepts any positive speed — so no backend change was
  needed. Acceleration sliders are unchanged (0.1–60).

## 0.1.4

- Remove the Global gain slider: Foundation rejects `policy_gain_scale`
  changes until per-axis gain baselines are configured, and nothing
  configures them, so the slider could never take effect.
- Add an acceleration slider paired with each group's speed slider,
  setting `<group>.accel_motor_turns_s2` over 0.1–60 motor turns/second²
  (the configured profile defaults are 40 for the standard transmissions
  and 60 for the knee). Acceleration rows fetch, display, and request
  values exactly like the speed rows, including mixed-value labeling.

## 0.1.3

- Fetch the current speed and gain values from Foundation's
  `/foundation_node/get_parameters` service when the tuning panel opens,
  retrying every two seconds until they arrive, so values already set on
  the hardware display at startup instead of waiting for the next
  parameter change. Live parameter reports still override the fetch, and
  a render without parameters no longer clears reported values.

## 0.1.2

- Allow speeds from 0.1 to 20 motor turns/second so the default 1 turn/second
  displays correctly and slower speeds can be requested.

## 0.1.1

- Explain why manual controls are disabled and how to resolve each blocker.
- Show the actual error when a manual service call fails.

## 0.1.0

- Add supervised manual actuator controls.
