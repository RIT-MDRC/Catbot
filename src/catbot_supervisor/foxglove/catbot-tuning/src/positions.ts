import { PanelExtensionContext } from "@foxglove/extension";

import { makeScrollRegion } from "./scroll";

const names = [
  "fla",
  "flf",
  "flk",
  "fra",
  "frf",
  "frk",
  "bla",
  "blf",
  "blk",
  "bra",
  "brf",
  "brk",
];
const positionTopic = "/body/state/position",
  statusTopic = "/rpi/supervisor/status",
  limitsTopic = "/body/state/limits",
  errorTopic = "/body/state/error";
type Row = {
  slider: HTMLInputElement;
  measured: HTMLSpanElement;
  target: HTMLSpanElement;
  warning: HTMLDivElement;
  position?: number;
  min?: number;
  max?: number;
  valid: boolean;
  fault: boolean;
  faultReason: string;
  commandWarning?: string;
  dragging: boolean;
  lastSend: number;
  sequence: number;
};
export function initPositions(context: PanelExtensionContext): () => void {
  const root = context.panelElement;
  root.style.font = "12px system-ui,sans-serif";
  root.style.color = "inherit";
  const scroller = makeScrollRegion(root, "10px");
  const mode = document.createElement("select");
  mode.setAttribute("aria-label", "Command mode");
  for (const [value, label] of [
    ["release", "Send on release"],
    ["drag", "Send while dragging (20 Hz)"],
  ]) {
    const option = document.createElement("option");
    option.value = value!;
    option.textContent = label!;
    mode.append(option);
  }
  const state = context.initialState as { commandMode?: string } | undefined;
  mode.value = state?.commandMode === "drag" ? "drag" : "release";
  mode.addEventListener("change", () =>
    context.saveState({ commandMode: mode.value }),
  );
  mode.style.cssText = "appearance:none;color:inherit;background:#34383c;border:1px solid #777;border-radius:4px;padding:6px 24px 6px 8px";
  const lock = document.createElement("div");
  lock.setAttribute("role", "status");
  lock.setAttribute("aria-label", "Manual control status");
  lock.style.cssText = "white-space:pre-line;margin:8px 0";
  const details = document.createElement("details");
  const summary = document.createElement("summary");
  summary.textContent = "Manual control errors";
  details.append(summary, lock);
  const rows = new Map<string, Row>();
  let statusAt: number | undefined,
    positionAt: number | undefined,
    limitsAt: number | undefined,
    errorAt: number | undefined;
  let statusMode = "",
    script = "",
    statusReason = "";
  let limits: Record<string, [number, number]> = {};
  const client = globalThis.crypto.randomUUID();
  const blockers = () => {
    const reasons: string[] = [];
    if (!context.callService)
      reasons.push(
        "This connection cannot call ROS services. Use a live Foxglove WebSocket connection with services enabled; recordings are read-only.",
      );
    const now = Date.now();
    const inputs: Array<[string, string, number | undefined, number, string]> =
      [
        [
          "Pi supervisor status",
          statusTopic,
          statusAt,
          2000,
          "Check that the Pi supervisor is running and connected.",
        ],
        [
          "actuator positions",
          positionTopic,
          positionAt,
          2000,
          "Check Foundation on the Pi and the connection.",
        ],
        [
          "actuator health",
          errorTopic,
          errorAt,
          2000,
          "Check Foundation on the Pi and the connection.",
        ],
        [
          "configured position limits",
          limitsTopic,
          limitsAt,
          3000,
          "Check that Foundation publishes the active travel limits.",
        ],
      ];
    for (const [label, topic, received, timeout, action] of inputs) {
      if (received == undefined)
        reasons.push(`Waiting for ${label} (${topic}). ${action}`);
      else if (now - received >= timeout)
        reasons.push(
          `No recent ${label}: last update ${((now - received) / 1000).toFixed(1)} s ago (${topic}). ${action}`,
        );
    }
    if (statusAt != undefined && now - statusAt < 2000) {
      if (script)
        reasons.push(
          `Script "${script}" is active. Wait for it to finish or stop the script before moving an actuator.`,
        );
      if (statusMode === "running")
        reasons.push(
          "Policy motion is active. Pause or stop policy motion before moving an actuator.",
        );
      else if (statusMode === "emergency")
        reasons.push(
          `Emergency stop is latched${statusReason ? `: ${statusReason}` : ""}. Resolve the cause and recover the Pi supervisor before moving an actuator.`,
        );
      else if (!["idle", "holding", "ready"].includes(statusMode))
        reasons.push(
          `Pi supervisor is ${statusMode || "in an unknown mode"}${statusReason ? `: ${statusReason}` : ""}. Manual control requires idle, holding, or ready mode.`,
        );
    }
    return reasons;
  };
  const validGlobal = () => blockers().length === 0;
  const updateLock = () => {
    const reasons = blockers();
    const valid = reasons.length === 0;
    const messages = reasons.map((reason) => `Global: ${reason}`);
    for (const [name, row] of rows) {
      row.slider.disabled =
        !valid ||
        !row.valid ||
        row.fault ||
        row.min == undefined ||
        row.max == undefined;
      if (row.slider.disabled && row.dragging) row.dragging = false;
      let warning = "";
      if (positionAt != undefined && Date.now() - positionAt >= 2000) {
        row.measured.textContent = "stale";
        warning =
          "Position feedback is stale. Check Foundation and the connection.";
      } else if (!row.valid)
        warning = "No valid position feedback for this actuator.";
      else if (row.fault) warning = row.faultReason;
      else if (row.min == undefined || row.max == undefined)
        warning =
          "No configured travel limits for this actuator. Check Foundation's active motion profile.";
      const issue = warning || row.commandWarning;
      if (issue && valid) messages.push(`${name.toUpperCase()}: ${issue}`);
      if (row.slider.disabled) row.target.textContent = "Target: —";
      row.target.style.opacity = row.target.textContent === "Target: —" ? "0.5" : "1";
    }
    lock.textContent = messages.join("\n");
    details.hidden = messages.length === 0;
  };
  const send = (name: string, row: Row, streaming: boolean) => {
    if (
      !validGlobal() ||
      row.slider.disabled ||
      row.min == undefined ||
      row.max == undefined ||
      !context.callService
    )
      return;
    const target =
      row.min + ((Number(row.slider.value) + 1) * (row.max - row.min)) / 2;
    const sequence = ++row.sequence;
    row.lastSend = Date.now();
    // The supervisor does not report held-target ownership.
    row.target.textContent = "Target: —";
    const failed = (error: unknown) => {
      if (sequence === row.sequence)
        row.commandWarning = `Could not send the target: ${error instanceof Error ? error.message : String(error)}. Check that /rpi/supervisor/manual_position is available on the live connection.`;
      updateLock();
    };
    try {
      void context
        .callService("/rpi/supervisor/manual_position", {
          client_id: client,
          sequence,
          actuator_name: name,
          position_degrees: target,
          streaming,
        })
        .then((result) => {
          const response = result as { success?: boolean; message?: string };
          if (sequence === row.sequence)
            row.commandWarning = response.success
              ? ""
              : `Supervisor rejected the target: ${response.message || "no reason returned"}`;
          updateLock();
        })
        .catch(failed);
    } catch (error) {
      failed(error);
    }
  };
  for (const name of names) {
    const section = document.createElement("div"),
      line = document.createElement("div");
    line.style.cssText = "display:flex;gap:6px;align-items:center";
    const label = document.createElement("strong");
    label.textContent = name.toUpperCase();
    label.style.width = "32px";
    const slider = document.createElement("input");
    slider.type = "range";
    slider.min = "-1";
    slider.max = "1";
    slider.step = "0.01";
    slider.value = "0";
    slider.disabled = true;
    slider.style.cssText = "flex:1;min-width:30px";
    slider.setAttribute("aria-label", `${name} normalized position`);
    const measured = document.createElement("span");
    measured.textContent = "unavailable";
    measured.style.minWidth = "110px";
    const target = document.createElement("span"),
      warning = document.createElement("div");
    warning.style.cssText = "color:#ed6b6b;font-size:11px";
    target.textContent = "Target: —";
    target.style.cssText = "display:block;margin-left:38px;opacity:0.5";
    line.append(label, slider, measured);
    section.append(line, target);
    scroller.append(section);
    const row: Row = {
      slider,
      measured,
      target,
      warning,
      valid: false,
      fault: false,
      faultReason: "Waiting for actuator health.",
      dragging: false,
      lastSend: 0,
      sequence: 0,
    };
    rows.set(name, row);
    slider.addEventListener("pointerdown", () => {
      row.dragging = true;
      row.commandWarning = "";
    });
    slider.addEventListener("input", () => {
      row.dragging = true;
      if (mode.value === "drag" && Date.now() - row.lastSend >= 50)
        send(name, row, true);
    });
    slider.addEventListener("change", () => {
      if (row.dragging) {
        send(name, row, false);
        row.dragging = false;
      }
    });
    slider.addEventListener("pointerup", () => {
      if (row.dragging) {
        send(name, row, false);
        row.dragging = false;
      }
    });
    slider.addEventListener("pointercancel", () => {
      row.dragging = false;
    });
  }
  scroller.append(details);
  if (context.updatePanelSettingsEditor) {
    const updateSettings = () => context.updatePanelSettingsEditor({
      nodes: { general: { label: "General", fields: { commandMode: {
        label: "Command mode", input: "select", value: mode.value,
        options: [
          { value: "release", label: "Send on release" },
          { value: "drag", label: "Send while dragging (20 Hz)" },
        ],
      } } } },
      actionHandler: (action) => {
        if (action.action === "update" && action.payload.path.join(".") === "general.commandMode" &&
            (action.payload.value === "release" || action.payload.value === "drag")) {
          mode.value = action.payload.value;
          context.saveState({ commandMode: mode.value });
          updateSettings();
        }
      },
    });
    updateSettings();
  } else {
    scroller.append(mode);
  }
  context.subscribe([
    { topic: positionTopic },
    { topic: statusTopic },
    { topic: limitsTopic },
    { topic: errorTopic },
  ]);
  context.watch("currentFrame");
  context.onRender = (render, done) => {
    for (const event of render.currentFrame ?? []) {
      if (event.topic === statusTopic) {
        const msg = event.message as {
          mode?: string;
          script?: string;
          reason?: string;
        };
        statusMode = msg.mode ?? "";
        script = msg.script ?? "";
        statusReason = msg.reason ?? "";
        statusAt = Date.now();
      }
      if (event.topic === limitsTopic) {
        try {
          const raw = JSON.parse(
            (event.message as { data: string }).data,
          ) as Record<string, unknown>;
          const next: Record<string, [number, number]> = {};
          for (const name of names) {
            const pair = raw[name];
            if (
              Array.isArray(pair) &&
              pair.length === 2 &&
              pair.every((x) => typeof x === "number" && Number.isFinite(x)) &&
              pair[0] < pair[1]
            )
              next[name] = [pair[0], pair[1]];
          }
          limits = next;
          limitsAt = Date.now();
        } catch {
          limits = {};
          limitsAt = undefined;
        }
      }
      if (event.topic === errorTopic) {
        const msg = event.message as {
          actuators?: Array<Record<string, unknown>>;
        };
        if (Array.isArray(msg.actuators)) {
          for (const row of rows.values()) {
            row.fault = true;
            row.faultReason =
              "Actuator health is missing from the latest report.";
          }
          for (const item of msg.actuators) {
            const row = rows.get(String(item.actuator_name));
            if (!row) continue;
            row.fault =
              item.heartbeat_available !== true ||
              [
                "axis_error_flags",
                "motor_error_flags",
                "encoder_error_flags",
                "sensorless_error_flags",
                "controller_error_flags",
              ].some((k) => Number(item[k]) !== 0);
            row.faultReason =
              item.heartbeat_available !== true
                ? "Motor heartbeat is missing. Check controller power and the CAN connection."
                : "Motor controller reports a fault. Inspect actuator errors before moving this actuator.";
            if (row.fault) {
              row.dragging = false;
              if (
                row.position != undefined &&
                row.min != undefined &&
                row.max != undefined
              )
                row.slider.value = String(
                  Math.max(
                    -1,
                    Math.min(
                      1,
                      (2 * (row.position - row.min)) / (row.max - row.min) - 1,
                    ),
                  ),
                );
            }
          }
          errorAt = Date.now();
        }
      }
      if (event.topic === positionTopic) {
        const msg = event.message as {
          actuators?: Array<{
            actuator_name: string;
            valid: boolean;
            position_degrees: number;
          }>;
        };
        if (Array.isArray(msg.actuators)) {
          for (const row of rows.values()) row.valid = false;
          for (const item of msg.actuators) {
            const row = rows.get(item.actuator_name);
            if (!row) continue;
            const bounds = limits[item.actuator_name];
            row.min = bounds?.[0];
            row.max = bounds?.[1];
            row.valid =
              item.valid === true && Number.isFinite(item.position_degrees);
            if (!row.valid) {
              row.measured.textContent = "unavailable";
              continue;
            }
            row.position = item.position_degrees;
            row.measured.textContent = `${item.position_degrees.toFixed(1)}°`;
            if (row.min != undefined && row.max != undefined) {
              const n =
                (2 * (item.position_degrees - row.min)) / (row.max - row.min) -
                1;
              row.measured.textContent = `${n.toFixed(2)} (${item.position_degrees.toFixed(1)}°)`;
              if (!row.dragging)
                row.slider.value = String(Math.max(-1, Math.min(1, n)));
            }
          }
          positionAt = Date.now();
        }
      }
    }
    updateLock();
    done();
  };
  const timer = setInterval(() => {
    updateLock();
    for (const [name, row] of rows)
      if (
        row.dragging &&
        mode.value === "drag" &&
        Date.now() - row.lastSend >= 50
      )
        send(name, row, true);
  }, 50);
  return () => {
    clearInterval(timer);
    context.unsubscribeAll();
    root.replaceChildren();
  };
}
