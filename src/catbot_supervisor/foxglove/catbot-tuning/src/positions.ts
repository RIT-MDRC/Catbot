import { PanelExtensionContext } from "@foxglove/extension";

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
  dragging: boolean;
  lastSend: number;
  sequence: number;
};
export function initPositions(context: PanelExtensionContext): () => void {
  const root = context.panelElement;
  root.style.cssText =
    "padding:10px;overflow:auto;font:12px system-ui,sans-serif;color:inherit";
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
  root.append(mode);
  const lock = document.createElement("div");
  root.append(lock);
  const rows = new Map<string, Row>();
  let statusAt = 0,
    positionAt = 0,
    limitsAt = 0,
    errorAt = 0,
    statusMode = "",
    script = "";
  let limits: Record<string, [number, number]> = {};
  const client = globalThis.crypto.randomUUID();
  const validGlobal = () =>
    Date.now() - statusAt < 2000 &&
    Date.now() - positionAt < 2000 &&
    Date.now() - limitsAt < 3000 &&
    Date.now() - errorAt < 2000 &&
    ["idle", "holding", "ready"].includes(statusMode) &&
    !script &&
    !!context.callService;
  const updateLock = () => {
    const valid = validGlobal();
    lock.textContent =
      statusMode === "running"
        ? "Locked: policy motion active"
        : valid
          ? "Manual position control"
          : "Manual control unavailable: supervisor, feedback, limits, or script state";
    for (const row of rows.values()) {
      row.slider.disabled =
        !valid ||
        !row.valid ||
        row.fault ||
        row.min == undefined ||
        row.max == undefined;
      if (row.slider.disabled && row.dragging) row.dragging = false;
      if (positionAt && Date.now() - positionAt >= 2000) {
        row.measured.textContent = "stale";
        row.warning.textContent = "Feedback unavailable";
      }
    }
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
    row.target.textContent = `target ${target.toFixed(1)}°`;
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
        if (sequence === row.sequence && !response.success)
          row.warning.textContent = `Rejected: ${response.message || "command rejected"}`;
      })
      .catch(() => {
        if (sequence === row.sequence)
          row.warning.textContent =
            "Command rejected or connection unavailable";
      });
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
    line.append(label, slider, measured, target);
    section.append(line, warning);
    root.append(section);
    const row: Row = {
      slider,
      measured,
      target,
      warning,
      valid: false,
      fault: false,
      dragging: false,
      lastSend: 0,
      sequence: 0,
    };
    rows.set(name, row);
    slider.addEventListener("pointerdown", () => {
      row.dragging = true;
      row.warning.textContent = "";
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
        const msg = event.message as { mode?: string; script?: string };
        statusMode = msg.mode ?? "";
        script = msg.script ?? "";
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
          limitsAt = 0;
        }
      }
      if (event.topic === errorTopic) {
        const msg = event.message as {
          actuators?: Array<Record<string, unknown>>;
        };
        if (Array.isArray(msg.actuators)) {
          for (const row of rows.values()) row.fault = true;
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
            if (row.fault) {
              row.dragging = false;
              row.warning.textContent =
                "Actuator fault or heartbeat unavailable";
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
            } else if (
              row.warning.textContent ===
              "Actuator fault or heartbeat unavailable"
            )
              row.warning.textContent = "";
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
              row.warning.textContent = "Feedback unavailable";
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
            if (row.warning.textContent === "Feedback unavailable")
              row.warning.textContent = "";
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
