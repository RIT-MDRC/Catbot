# Changelog

## 0.1.0

1. Initial release: draggable spring-back joystick panel publishing
   `geometry_msgs/Twist` / `geometry_msgs/msg/Twist`.
2. Settings modeled on the built-in Foxglove Teleop panel: topic, message
   type, publish rate, stop on release, plus deadzone.
3. Per-axis (X and Y) field selection, max value per direction, invert, and
   positional/radial control mode.
4. Joystick centered in the panel, sized from the smaller panel dimension.
