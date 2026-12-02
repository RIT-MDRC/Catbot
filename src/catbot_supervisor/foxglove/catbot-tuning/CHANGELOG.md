# Changelog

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
