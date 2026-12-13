// Pure joystick -> Twist mapping logic for the Joystick Teleop panel.
//
// This mirrors the built-in Foxglove Teleop panel's model
// (https://docs.foxglove.dev/docs/visualization/panels/teleop): that panel
// publishes geometry_msgs/Twist (ROS 1) or geometry_msgs/msg/Twist (ROS 2) on a
// configurable topic at a configurable rate, and each of its buttons is a
// (field, value) pair where field is linear-x/y/z or angular-x/y/z, plus a
// "stop on release" option. Here each *axis* of the stick is the analog
// equivalent of one of those buttons: a target field plus a max value per
// direction, applied continuously instead of as an on/off press.

export type TwistField =
  | "none"
  | "linear-x"
  | "linear-y"
  | "linear-z"
  | "angular-x"
  | "angular-y"
  | "angular-z";

/** How one axis derives its normalized value from the stick position. */
export type ControlMode =
  /** Value scales with this axis's own displacement only (Cartesian). */
  | "positional"
  /**
   * Value scales with the stick's total deflection from center
   * (sqrt(x^2 + y^2)), signed by this axis's direction (polar / radial).
   * A diagonal push therefore reaches full scale on a radial axis, where
   * positional would only give it ~0.71 of full scale.
   */
  | "radial";

export type TwistSchemaName = "geometry_msgs/msg/Twist" | "geometry_msgs/Twist";

export interface AxisConfig {
  /** Twist field this axis writes to, e.g. "linear-x". "none" disables it. */
  field: TwistField;
  /** Max output when the stick is pushed fully in the positive direction. */
  maxPositive: number;
  /** Max output magnitude when pushed fully in the negative direction. */
  maxNegative: number;
  mode: ControlMode;
  invert: boolean;
}

export interface TeleopConfig {
  topic: string;
  schemaName: TwistSchemaName;
  /** Publishes per second while the stick is deflected. */
  publishRate: number;
  /** Publish one all-zero Twist when the stick is released. */
  stopOnRelease: boolean;
  /** Fraction of stick travel (0-0.5) ignored around the center. */
  deadzone: number;
  /** Horizontal stick axis. Positive = pushed right. */
  xAxis: AxisConfig;
  /** Vertical stick axis. Positive = pushed up. */
  yAxis: AxisConfig;
}

export const DEFAULT_CONFIG: TeleopConfig = {
  topic: "/cmd_vel",
  schemaName: "geometry_msgs/msg/Twist",
  publishRate: 20,
  stopOnRelease: true,
  deadzone: 0.05,
  // Right/left = yaw, matching the built-in Teleop panel's defaults
  // (left button: angular-z +1, right button: angular-z -1) — hence invert,
  // so pushing right sends a negative angular-z (a right turn).
  xAxis: {
    field: "angular-z",
    maxPositive: 1.0,
    maxNegative: 1.0,
    mode: "positional",
    invert: true,
  },
  // Up/down = forward/back velocity, like the web sim joystick
  // (up = +vx up to 1.2 m/s, down = -vx).
  yAxis: {
    field: "linear-x",
    maxPositive: 1.2,
    maxNegative: 1.2,
    mode: "positional",
    invert: false,
  },
};

export interface Twist {
  linear: { x: number; y: number; z: number };
  angular: { x: number; y: number; z: number };
}

export function zeroTwist(): Twist {
  return {
    linear: { x: 0, y: 0, z: 0 },
    angular: { x: 0, y: 0, z: 0 },
  };
}

function clampUnit(v: number): number {
  return Math.max(-1, Math.min(1, v));
}

/**
 * Apply a radial deadzone and rescale so the remaining travel still spans
 * the full 0-1 range. Direction is preserved.
 */
export function applyDeadzone(
  nx: number,
  ny: number,
  deadzone: number,
): { x: number; y: number; r: number } {
  const dz = Math.max(0, Math.min(0.5, deadzone));
  const r = Math.hypot(nx, ny);
  if (r <= dz || r === 0) {
    return { x: 0, y: 0, r: 0 };
  }
  const scaled = (r - dz) / (1 - dz);
  const capped = Math.min(1, scaled);
  return { x: (nx / r) * capped, y: (ny / r) * capped, r: capped };
}

/** Normalized (-1..1) value for one axis, before max/invert are applied. */
export function axisNormalized(
  axis: AxisConfig,
  positional: { x: number; y: number },
  radialMagnitude: number,
  which: "x" | "y",
): number {
  if (axis.mode === "radial") {
    const component = which === "x" ? positional.x : positional.y;
    return clampUnit(Math.sign(component) * radialMagnitude);
  }
  return clampUnit(which === "x" ? positional.x : positional.y);
}

/** Scale a normalized -1..1 value by the per-direction max and invert flag. */
export function axisValue(axis: AxisConfig, normalized: number): number {
  const scaled = normalized >= 0 ? normalized * axis.maxPositive : normalized * axis.maxNegative;
  return axis.invert ? -scaled : scaled;
}

function setField(twist: Twist, field: TwistField, value: number): void {
  switch (field) {
    case "linear-x":
      twist.linear.x = value;
      break;
    case "linear-y":
      twist.linear.y = value;
      break;
    case "linear-z":
      twist.linear.z = value;
      break;
    case "angular-x":
      twist.angular.x = value;
      break;
    case "angular-y":
      twist.angular.y = value;
      break;
    case "angular-z":
      twist.angular.z = value;
      break;
    case "none":
      break;
  }
}

/**
 * Build a Twist from a stick position.
 *
 * @param nx normalized horizontal displacement, -1 (full left) .. 1 (full right)
 * @param ny normalized vertical displacement, -1 (full down) .. 1 (full up)
 *           (screen coordinates are already flipped by the caller)
 */
export function computeTwist(config: TeleopConfig, nx: number, ny: number): Twist {
  const twist = zeroTwist();
  const pos = applyDeadzone(clampUnit(nx), clampUnit(ny), config.deadzone);

  const xNorm = axisNormalized(config.xAxis, pos, pos.r, "x");
  const yNorm = axisNormalized(config.yAxis, pos, pos.r, "y");

  // If both axes target the same field, the Y axis wins (it is applied last) —
  // same-field mapping for both axes is a misconfiguration, but the result
  // stays deterministic instead of summing past the configured max.
  setField(twist, config.xAxis.field, axisValue(config.xAxis, xNorm));
  setField(twist, config.yAxis.field, axisValue(config.yAxis, yNorm));
  return twist;
}

/** Merge a persisted (possibly partial / older) config over the defaults. */
export function withDefaults(raw: unknown): TeleopConfig {
  if (raw == undefined || typeof raw !== "object") {
    return DEFAULT_CONFIG;
  }
  const r = raw as Partial<TeleopConfig>;
  return {
    ...DEFAULT_CONFIG,
    ...r,
    xAxis: { ...DEFAULT_CONFIG.xAxis, ...(r.xAxis ?? {}) },
    yAxis: { ...DEFAULT_CONFIG.yAxis, ...(r.yAxis ?? {}) },
  };
}
