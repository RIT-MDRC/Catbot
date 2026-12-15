# Orin-owned deployed hardware configuration

The sole deployed hardware definition is
`catbot-orin/src/catbot_launcher/config/robot.json`. Catbot provides this generic
standard-library validation/projection package and consumes that definition.
Apart from the legacy `default_mapping.json` actuator mapping (actuator names,
signs, offsets, and joint limits; still the Pi launch's default
`mapping_file`), it ships no robot dimensions, transmission defaults, bus
addresses or sensor mounts.
`catbot_mujoco` retains independent training settings, which may be different.

## Complete model configuration

Version 3 profiles contain a complete `model` mapping with every setting accepted
by the existing pinned Jinja model builder: torso size/mass, hip offsets and
spacing, neutral pitch, link lengths/radii, independent foot offset/radius, joint
ranges/reference pose, servo stiffness/damping/backlash, actuator housing
dimensions/masses/collisions, and all RGBA colors. Runtime passes every field
explicitly; it never fills missing fields from training defaults. Sharing the
renderer implementation does not share configuration.

The `world` mapping configures physics timestep, gravity, ground friction and
half-size, and initial body position. A timestep must divide the saved policy's
control period; rollout adjusts substeps to preserve policy cadence. Policy
action scaling remains checkpoint-owned even when physical joint ranges differ.

Model keys keep their established units: `_m`, `_kg`, `_rad`, `_deg`, `_rgba`.
`torso_half_size_m` contains half-extents. Set `foot_offset_m` independently or
use `{"ref": "lower_length_m"}` so changing the lower length moves the foot with
it. Direct references to other model keys are resolved once; cycles are rejected.

`foundation` owns host bus I/O. Named `joints` own MC addressing, model-to-body
sign/offset, physical limits, and transmission selection. `transmissions` own
ratios, inversion, screw geometry and motion limits. These project into existing
Foundation parsers and policy mappings. Linkage lengths and screw zero offsets
use centimeters, screw pitch explicitly tagged millimeters per motor turn.
Model servo gains describe a simulation approximation, not MC firmware tuning.
`sensors` owns body-frame mounting transforms and gravity convention.

## Distribution and compatibility

Orin launch loads its installed `config/robot.json` (`robot_profile:=auto`) and
sends resolved JSON to policy, rollout and the remote simulation policy. The
independently started Pi consumes an exported copy: select `robot_profile:=PATH`,
set `CATBOT_ROBOT_PROFILE`, or place it at `~/.config/catbot/robot.json`. That copy
is a deployment artifact, not another authored configuration. Missing selection
fails rather than silently inventing a Catbot-owned robot.

Partial `robot_calibration` overlays can change joint model zero offsets, per-knee
`screw_zero_offset_cm`, and sensor mounts. Edit model/design/wiring in Orin's file.
Resolved hashes must agree between Pi, Orin and rollout. Foundation publishes
`/body/description`; Orin blocks physical feedback until it matches. Configured
provider contract version 2 reports original and effective model hashes plus the
selected model/world. Policy interface, ranges, cadence and settings must still
match the checkpoint. Saved run files and training defaults are not rewritten.
Restart after changing the selected profile.

Version 1 legacy profiles retain checkpoint geometry; version 2 retains the
earlier geometry-override interface. New profiles use version 3's complete model.
Policy export verifies model-space behavior without requiring deployed hardware.
Tests use explicit fixtures and vary every Jinja setting; deployment numbers are
not test snapshots.
