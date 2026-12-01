# Shared runtime hardware description

`catbot_description` owns hardware data for Foundation, the Policy worker ROS
adapter, Orin and the rollout worker. It uses only the Python standard library,
supports Python 3.10+, and can be installed as a standalone package or built by
colcon. Training is unchanged; saved checkpoint XML remains the model source.

Edit `catbot_description/profiles/default.json`, or select a complete JSON
profile using `robot_profile:=/absolute/path/robot.json`. An empty selection uses
the packaged profile. There is no separate default mapping file. The existing
Foundation `pinconfig.json` now contains host I/O and a profile reference only.

Profiles have `schema_version: 1`, a name, named `joints`, shared `transmissions`,
and `sensors`. Joint object order is irrelevant: mapping arrays are projected in
the versioned model action order. Each joint defines its hardware actuator name,
model-to-body sign and offset in degrees, physical limits in degrees,
transmission reference, and MC addressing/configuration. Physical limits remain
distinct from a checkpoint's action ranges. Transmission inversion describes
body-to-MC conversion; it is separate from model-to-body mapping.

Rotary ratios are motor turns per actuator turn. Linkage dimensions `L1`, `L2`,
`A`, `B` and `x_offset` use centimeters, retaining Foundation's existing
convention; screw pitch uses explicitly tagged millimeters per motor turn.
Trajectory quantities carry their existing motor-turn units. Camera translation
uses body-frame meters; mounting quaternions use w,x,y,z and are normalized once.
Invalid data, duplicate MC addresses, unknown fields, and unreachable or singular
linkage positions in the configured range fail before device initialization.

Select individual calibration with
`robot_calibration:=/absolute/path/calibration.json`. This is a partial overlay:

```json
{
  "joints": {"fl_knee": {"model_offset_deg": -89.5, "screw_zero_offset_cm": 6.8}},
  "sensors": {"body_to_camera_xyz": [0.12, 0.0, 0.05]}
}
```

Calibration can change model zero offsets, individual screw zero offsets, and sensor mounting, not wiring,
transmissions or physical limits. Change those in the design profile. Resolution
returns a fresh validated object and a deterministic SHA-256 hash. Resolved JSON
can be passed as the `robot_description` parameter; it cannot be combined with
profile/calibration arguments. Orin resolves once and forwards this JSON to local
policy and rollout processes and the simulation Pi policy launcher.

For physical operation, deploy the same profile/calibration to the independently
started Pi supervisor and Orin launcher. Foundation publishes its resolved hash
on `/body/description` with transient-local durability. Orin blocks physical
feedback while the Pi hash differs or has not arrived. The rollout startup
contract and Policy worker adapter also verify the resolved profile identity.
Changing a profile requires restarting the affected processes. Hash agreement
establishes configuration agreement, not physical calibration.

Legacy `mapping_file` input remains explicit for old integrations/tests and
cannot be combined with a profile. A legacy Foundation hardware file can still
contain the old device groups when no profile is selected. Do not mix those
groups with generated profile data. Host-specific bus settings stay in the
hardware file. Generated mappings and device groups are compatibility views,
not additional authored configuration.

Tests use explicit profiles and varied ratios, signs, offsets, physical limits,
and sensor mounts. The packaged profile is checked for validity without asserting
its current numerical calibration. Fixed golden data remains reserved for the
versioned policy interface. Run the complete repository checks after changes.
