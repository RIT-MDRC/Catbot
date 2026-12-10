import {
  PanelExtensionContext,
  SettingsTree,
  SettingsTreeAction,
} from "@foxglove/extension";
import {
  ReactElement,
  useCallback,
  useEffect,
  useLayoutEffect,
  useRef,
  useState,
} from "react";
import { createRoot } from "react-dom/client";

import {
  AxisConfig,
  computeTwist,
  ControlMode,
  DEFAULT_CONFIG,
  TeleopConfig,
  TwistField,
  TwistSchemaName,
  withDefaults,
  zeroTwist,
} from "./teleop";

const FIELD_OPTIONS: Array<{ label: string; value: string }> = [
  { label: "None", value: "none" },
  { label: "linear-x", value: "linear-x" },
  { label: "linear-y", value: "linear-y" },
  { label: "linear-z", value: "linear-z" },
  { label: "angular-x", value: "angular-x" },
  { label: "angular-y", value: "angular-y" },
  { label: "angular-z", value: "angular-z" },
];

const MODE_OPTIONS = [
  { label: "Positional", value: "positional" },
  { label: "Radial", value: "radial" },
];

function axisSettingsNode(label: string, axis: AxisConfig): SettingsTree["nodes"][string] {
  return {
    label,
    fields: {
      field: {
        label: "Field",
        input: "select",
        value: axis.field,
        options: FIELD_OPTIONS,
        help: "Twist field this axis publishes to, like a button field in the built-in Teleop panel.",
      },
      mode: {
        label: "Control mode",
        input: "toggle",
        value: axis.mode,
        options: MODE_OPTIONS,
        help: "Positional: value scales with this axis's displacement only. Radial: value scales with total stick deflection from center, signed by this axis.",
      },
      maxPositive: {
        label: "Max (positive direction)",
        input: "number",
        value: axis.maxPositive,
        step: 0.1,
        help: "Output at full deflection in the positive direction (right for X, up for Y).",
      },
      maxNegative: {
        label: "Max (negative direction)",
        input: "number",
        value: axis.maxNegative,
        step: 0.1,
        help: "Output magnitude at full deflection in the negative direction (left for X, down for Y). Sent as a negative value.",
      },
      invert: { label: "Invert", input: "boolean", value: axis.invert },
    },
  };
}

export function buildSettingsTree(config: TeleopConfig): SettingsTree["nodes"] {
  return {
    general: {
      label: "General",
      fields: {
        topic: {
          label: "Topic",
          input: "string",
          value: config.topic,
          placeholder: "/cmd_vel",
        },
        schemaName: {
          label: "Message type",
          input: "select",
          value: config.schemaName,
          options: [
            { label: "geometry_msgs/msg/Twist (ROS 2)", value: "geometry_msgs/msg/Twist" },
            { label: "geometry_msgs/Twist (ROS 1)", value: "geometry_msgs/Twist" },
          ],
        },
        publishRate: {
          label: "Publish rate (Hz)",
          input: "number",
          value: config.publishRate,
          step: 1,
          min: 1,
          max: 100,
          help: "Rate at which messages are published while the stick is deflected.",
        },
        stopOnRelease: {
          label: "Stop on release",
          input: "boolean",
          value: config.stopOnRelease,
          help: "Publish one all-zero message when the stick is released and springs back to center.",
        },
        deadzone: {
          label: "Deadzone",
          input: "number",
          value: config.deadzone,
          step: 0.01,
          min: 0,
          max: 0.5,
          help: "Fraction of stick travel around the center that is ignored (0-0.5).",
        },
      },
    },
    yAxis: axisSettingsNode("Y axis (up / down)", config.yAxis),
    xAxis: axisSettingsNode("X axis (left / right)", config.xAxis),
  };
}

function JoystickTeleopPanel({ context }: { context: PanelExtensionContext }): ReactElement {
  const [config, setConfig] = useState<TeleopConfig>(() => withDefaults(context.initialState));
  // Normalized stick position: x -1 (left) .. 1 (right), y -1 (down) .. 1 (up).
  const [stick, setStick] = useState<{ x: number; y: number }>({ x: 0, y: 0 });
  const [dragging, setDragging] = useState(false);
  // Joystick diameter in px: min(panel width, panel height) minus padding.
  const [diameter, setDiameter] = useState(200);
  const [canPublish] = useState(() => context.publish != undefined && context.advertise != undefined);

  const wrapRef = useRef<HTMLDivElement>(null);
  const baseRef = useRef<HTMLDivElement>(null);
  const pointerIdRef = useRef<number | undefined>(undefined);
  const configRef = useRef(config);
  configRef.current = config;
  const stickRef = useRef(stick);
  stickRef.current = stick;

  // --- panel render plumbing (no topics are consumed; publishing is local) ---
  useLayoutEffect(() => {
    context.onRender = (_renderState, done) => {
      done();
    };
  }, [context]);

  // --- settings editor ---
  const applyConfig = useCallback(
    (next: TeleopConfig) => {
      setConfig(next);
      context.saveState(next);
    },
    [context],
  );

  useEffect(() => {
    const actionHandler = (action: SettingsTreeAction): void => {
      if (action.action !== "update") {
        return;
      }
      const [node, field] = action.payload.path;
      const value = action.payload.value;
      const prev = configRef.current;
      const next: TeleopConfig = {
        ...prev,
        xAxis: { ...prev.xAxis },
        yAxis: { ...prev.yAxis },
      };
      if (node === "general") {
        if (field === "topic" && typeof value === "string") {
          next.topic = value;
        } else if (field === "schemaName" && typeof value === "string") {
          next.schemaName = value as TwistSchemaName;
        } else if (field === "publishRate" && typeof value === "number") {
          next.publishRate = Math.max(1, Math.min(100, value));
        } else if (field === "stopOnRelease" && typeof value === "boolean") {
          next.stopOnRelease = value;
        } else if (field === "deadzone" && typeof value === "number") {
          next.deadzone = Math.max(0, Math.min(0.5, value));
        }
      } else if (node === "xAxis" || node === "yAxis") {
        const axis: AxisConfig = node === "xAxis" ? next.xAxis : next.yAxis;
        if (field === "field" && typeof value === "string") {
          axis.field = value as TwistField;
        } else if (field === "mode" && typeof value === "string") {
          axis.mode = value as ControlMode;
        } else if (field === "maxPositive" && typeof value === "number") {
          axis.maxPositive = value;
        } else if (field === "maxNegative" && typeof value === "number") {
          axis.maxNegative = value;
        } else if (field === "invert" && typeof value === "boolean") {
          axis.invert = value;
        }
      } else {
        return;
      }
      applyConfig(next);
    };
    context.updatePanelSettingsEditor({
      nodes: buildSettingsTree(config),
      actionHandler,
    });
  }, [config, context, applyConfig]);

  // --- advertise the configured topic (re-advertise when it changes) ---
  useEffect(() => {
    if (!config.topic) {
      return undefined;
    }
    try {
      context.advertise?.(config.topic, config.schemaName);
    } catch {
      // Data source may not support publishing; the panel still renders.
    }
    return () => {
      try {
        context.unadvertise?.(config.topic);
      } catch {
        // ignore
      }
    };
  }, [context, config.topic, config.schemaName]);

  const publishTwist = useCallback(
    (twist: ReturnType<typeof computeTwist>) => {
      const cfg = configRef.current;
      if (!cfg.topic) {
        return;
      }
      try {
        context.publish?.(cfg.topic, twist);
      } catch {
        // Not advertised / publishing unsupported — never crash the panel.
      }
    },
    [context],
  );

  // --- publish at the configured rate while the stick is deflected ---
  useEffect(() => {
    const periodMs = 1000 / Math.max(1, config.publishRate);
    const id = setInterval(() => {
      const s = stickRef.current;
      if (s.x === 0 && s.y === 0) {
        return;
      }
      publishTwist(computeTwist(configRef.current, s.x, s.y));
    }, periodMs);
    return () => {
      clearInterval(id);
    };
  }, [config.publishRate, publishTwist]);

  // --- sizing: diameter follows the smaller panel dimension ---
  useEffect(() => {
    const el = wrapRef.current;
    if (!el) {
      return undefined;
    }
    const update = (): void => {
      const rect = el.getBoundingClientRect();
      // Leave room for the readout overlay at the top.
      const d = Math.floor(Math.min(rect.width, rect.height - 28));
      setDiameter(Math.max(96, d));
    };
    update();
    const ro = new ResizeObserver(update);
    ro.observe(el);
    return () => {
      ro.disconnect();
    };
  }, []);

  // --- pointer handling, ported from the Catbot web sim joystick ---
  const knobDiameter = Math.round(diameter * 0.44);
  const travel = Math.max(1, (diameter - knobDiameter) / 2);

  const updateFromPointer = useCallback(
    (clientX: number, clientY: number) => {
      const base = baseRef.current;
      if (!base) {
        return;
      }
      const rect = base.getBoundingClientRect();
      let dx = clientX - (rect.left + rect.width / 2);
      let dy = clientY - (rect.top + rect.height / 2);
      const len = Math.hypot(dx, dy);
      const max = travel;
      if (len > max) {
        dx *= max / len;
        dy *= max / len;
      }
      // Screen y grows downward; stick y is up-positive.
      setStick({ x: dx / max, y: -dy / max });
    },
    [travel],
  );

  const endDrag = useCallback(() => {
    pointerIdRef.current = undefined;
    setDragging(false);
    setStick({ x: 0, y: 0 });
    if (configRef.current.stopOnRelease) {
      publishTwist(zeroTwist());
    }
  }, [publishTwist]);

  const twist = computeTwist(config, stick.x, stick.y);
  const knobDx = stick.x * travel;
  const knobDy = -stick.y * travel;

  const readout = (field: TwistField): string => {
    switch (field) {
      case "linear-x":
        return twist.linear.x.toFixed(2);
      case "linear-y":
        return twist.linear.y.toFixed(2);
      case "linear-z":
        return twist.linear.z.toFixed(2);
      case "angular-x":
        return twist.angular.x.toFixed(2);
      case "angular-y":
        return twist.angular.y.toFixed(2);
      case "angular-z":
        return twist.angular.z.toFixed(2);
      case "none":
        return "—";
    }
  };

  return (
    <div
      ref={wrapRef}
      style={{
        position: "relative",
        width: "100%",
        height: "100%",
        display: "flex",
        alignItems: "center",
        justifyContent: "center",
        overflow: "hidden",
        userSelect: "none",
        fontFamily: "system-ui, sans-serif",
      }}
    >
      <div
        style={{
          position: "absolute",
          top: 6,
          left: 0,
          right: 0,
          textAlign: "center",
          fontSize: 12,
          opacity: 0.75,
          fontVariantNumeric: "tabular-nums",
          pointerEvents: "none",
        }}
      >
        {config.yAxis.field}: {readout(config.yAxis.field)}&nbsp;&nbsp;{config.xAxis.field}:{" "}
        {readout(config.xAxis.field)}
        {!canPublish && <div>Publishing is not available in this data source</div>}
      </div>

      <div
        ref={baseRef}
        role="application"
        aria-label="Joystick teleop"
        onPointerDown={(e) => {
          pointerIdRef.current = e.pointerId;
          try {
            e.currentTarget.setPointerCapture(e.pointerId);
          } catch {
            // ignore
          }
          setDragging(true);
          updateFromPointer(e.clientX, e.clientY);
          e.preventDefault();
        }}
        onPointerMove={(e) => {
          if (pointerIdRef.current === e.pointerId) {
            updateFromPointer(e.clientX, e.clientY);
          }
        }}
        onPointerUp={(e) => {
          if (pointerIdRef.current === e.pointerId) {
            endDrag();
          }
        }}
        onPointerCancel={(e) => {
          if (pointerIdRef.current === e.pointerId) {
            endDrag();
          }
        }}
        style={{
          position: "relative",
          width: diameter,
          height: diameter,
          borderRadius: "50%",
          border: "2px solid rgba(140,140,140,0.65)",
          background: "rgba(127,127,127,0.10)",
          boxShadow: "inset 0 0 0 10px rgba(127,127,127,0.05)",
          touchAction: "none",
          cursor: dragging ? "grabbing" : "grab",
          flex: "none",
        }}
      >
        {/* crosshair guides */}
        <div
          style={{
            position: "absolute",
            left: "50%",
            top: 6,
            bottom: 6,
            width: 1,
            background: "rgba(140,140,140,0.35)",
            transform: "translateX(-50%)",
            pointerEvents: "none",
          }}
        />
        <div
          style={{
            position: "absolute",
            top: "50%",
            left: 6,
            right: 6,
            height: 1,
            background: "rgba(140,140,140,0.35)",
            transform: "translateY(-50%)",
            pointerEvents: "none",
          }}
        />
        {/* inner deadzone ring */}
        <div
          style={{
            position: "absolute",
            left: "50%",
            top: "50%",
            width: diameter * Math.max(0, Math.min(0.5, config.deadzone)) * 2,
            height: diameter * Math.max(0, Math.min(0.5, config.deadzone)) * 2,
            borderRadius: "50%",
            border: "1px dashed rgba(140,140,140,0.4)",
            transform: "translate(-50%, -50%)",
            pointerEvents: "none",
          }}
        />
        <div
          style={{
            position: "absolute",
            left: "50%",
            top: "50%",
            width: knobDiameter,
            height: knobDiameter,
            borderRadius: "50%",
            background:
              "radial-gradient(circle at 35% 30%, #ffffff, #c9d6e2 55%, #8fa6ba)",
            boxShadow:
              "0 4px 14px rgba(5, 12, 20, 0.45), inset 0 -3px 8px rgba(30, 50, 70, 0.25)",
            transform: `translate(-50%, -50%) translate(${knobDx.toFixed(1)}px, ${knobDy.toFixed(1)}px)`,
            transition: dragging ? "none" : "transform 0.18s ease",
            willChange: "transform",
            pointerEvents: "none",
          }}
        />
      </div>
    </div>
  );
}

export function initJoystickTeleopPanel(context: PanelExtensionContext): () => void {
  const root = createRoot(context.panelElement);
  root.render(<JoystickTeleopPanel context={context} />);
  return () => {
    root.unmount();
  };
}

export { DEFAULT_CONFIG };
