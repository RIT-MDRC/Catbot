import { ExtensionContext, PanelExtensionContext } from "@foxglove/extension";
import { initPositions } from "./positions";
import { makeScrollRegion } from "./scroll";
import { initJoystickTeleopPanel } from "./JoystickTeleopPanel";

// Each joint group gets a speed/acceleration pair. Both are group-aggregate
// Foundation parameters, so a reported -1 means the per-axis values differ
// ("mixed"). The acceleration range covers the configured profile defaults:
// 40 turns/s² for the standard transmissions, 60 for the knee ballscrew.
const controls = ["abduction", "flexion", "knee"].flatMap((group) => {
  const title = `${group[0]!.toUpperCase()}${group.slice(1)}`;
  return [
    { label: `${title} speed`, name: `/foundation_node.${group}.speed_motor_turns_s`, min: 0.1, max: 50, step: 0.1, unit: "turns/s" },
    { label: `${title} acceleration`, name: `/foundation_node.${group}.accel_motor_turns_s2`, min: 0.1, max: 60, step: 0.1, unit: "turns/s²" },
  ];
});

function initPanel(context: PanelExtensionContext): () => void {
  const root = context.panelElement;
  root.style.font = "13px system-ui,sans-serif";
  root.style.color = "inherit";
  const scroller = makeScrollRegion(root, "12px");
  const cleanup: Array<() => void> = [];
  const updates: Array<(parameters: ReadonlyMap<string, unknown> | undefined) => void> = [];
  context.watch("parameters");
  for (const control of controls) {
    const row = document.createElement("section");
    row.style.cssText = "padding:8px 0;border-bottom:1px solid #7776";
    const header = document.createElement("div"); header.style.cssText = "display:flex;gap:8px;align-items:baseline;justify-content:space-between";
    const label = document.createElement("strong"); label.textContent = control.label;
    const reported = document.createElement("span"); reported.textContent = "Unavailable"; reported.title = "Last reported ROS parameter, not motor-controller readback";
    header.append(label, reported);
    const inputs = document.createElement("div"); inputs.style.cssText = "display:flex;gap:8px;align-items:center;margin-top:6px";
    const slider = document.createElement("input"); slider.type = "range"; slider.min = String(control.min); slider.max = String(control.max); slider.step = String(control.step); slider.style.cssText = "flex:1;min-width:40px"; slider.setAttribute("aria-label", control.label); slider.disabled = true;
    const number = document.createElement("input"); number.type = "number"; number.min = slider.min; number.max = slider.max; number.step = "any"; number.style.cssText = "width:65px;color:inherit;background:transparent"; number.setAttribute("aria-label", `${control.label} value`); number.disabled = true;
    const unit = document.createElement("span"); unit.textContent = control.unit;
    inputs.append(slider, number, unit);
    const status = document.createElement("div"); status.style.cssText = "color:#e8b74b;min-height:1em;font-size:12px";
    const dismiss = document.createElement("button"); dismiss.textContent = "Dismiss"; dismiss.hidden = true;
    row.append(header, inputs, status, dismiss); scroller.append(row);
    let current: number | undefined;
    let pending: number | undefined;
    let timer: ReturnType<typeof setTimeout> | undefined;
    let editing = false;
    let warning = "";
    const mixed = () => current === -1;
    const setStatus = () => {
      status.textContent = warning || (pending != undefined ? "Requested — awaiting ROS report" : mixed() ? "Different configured values" : current != undefined && (current < control.min || current > control.max) ? "Reported value outside slider range" : "");
      dismiss.hidden = !warning;
    };
    const restore = () => {
      if (current == undefined) { number.value = ""; return; }
      const value = mixed() ? control.min : current;
      slider.value = String(Math.max(control.min, Math.min(control.max, value)));
      number.value = mixed() ? String(control.min) : String(value);
    };
    const send = (value: number) => {
      if (current == undefined) return;
      if (!Number.isFinite(value) || value < control.min || value > control.max) { warning = `Enter a value from ${control.min} to ${control.max}`; setStatus(); return; }
      if (timer != undefined) clearTimeout(timer);
      warning = ""; editing = false; pending = value;
      slider.value = String(value); number.value = String(value); setStatus();
      try { context.setParameter(control.name, value); }
      catch { pending = undefined; warning = "Request could not be sent"; restore(); setStatus(); return; }
      timer = setTimeout(() => { timer = undefined; pending = undefined; warning = "Request didn't go through (no matching ROS report)"; if (!editing) restore(); setStatus(); }, 3000);
    };
    slider.addEventListener("input", () => { editing = true; warning = ""; number.value = slider.value; setStatus(); });
    slider.addEventListener("change", () => send(Number(slider.value)));
    number.addEventListener("input", () => { editing = true; warning = ""; setStatus(); });
    number.addEventListener("change", () => { if (number.value.trim() === "") { warning = "Enter a value"; setStatus(); return; } send(Number(number.value)); });
    number.addEventListener("keydown", (event) => { if (event.key === "Enter") { event.preventDefault(); number.blur(); } });
    dismiss.addEventListener("click", () => { warning = ""; setStatus(); });
    const update = (parameters: ReadonlyMap<string, unknown> | undefined) => {
      // A missing field means the values have not changed since the last
      // render (RenderState contract), not that they became unavailable.
      if (parameters == undefined) return;
      const value = parameters.get(control.name);
      current = typeof value === "number" && Number.isFinite(value) ? value : undefined;
      slider.disabled = current == undefined; number.disabled = current == undefined;
      reported.textContent = current == undefined ? "Unavailable" : mixed() ? "Mixed" : `${current} (ROS)`;
      if (pending != undefined && current != undefined && Math.abs(current - pending) < 1e-8) { if (timer != undefined) clearTimeout(timer); timer = undefined; pending = undefined; }
      if (!editing && pending == undefined) restore();
      setStatus();
    };
    cleanup.push(() => { if (timer != undefined) clearTimeout(timer); });
    updates.push(update);
  }
  // RenderState.parameters only carries values the data source has pushed,
  // so speeds and accelerations already set on Foundation before this panel opened
  // can stay "Unavailable" until something changes them. Fetch the current
  // values directly from Foundation at startup instead, retrying while
  // Foundation is still coming up; live reports override the fetched ones.
  let live: ReadonlyMap<string, unknown> | undefined;
  let fetched: Map<string, unknown> | undefined;
  const mergedParameters = () => {
    if (live == undefined && fetched == undefined) return undefined;
    const merged = new Map<string, unknown>(fetched);
    if (live != undefined) for (const [name, value] of live) merged.set(name, value);
    return merged;
  };
  const applyParameters = () => { const merged = mergedParameters(); if (merged != undefined) for (const update of updates) update(merged); };
  const allKnown = () => { const merged = mergedParameters(); return merged != undefined && controls.every((control) => typeof merged.get(control.name) === "number"); };
  const numericValue = (entry: unknown): number | undefined => {
    if (typeof entry === "number") return Number.isFinite(entry) ? entry : undefined;
    if (typeof entry === "bigint") return Number(entry);
    if (entry != undefined && typeof entry === "object") {
      const value = entry as { double_value?: unknown; integer_value?: unknown };
      if (typeof value.double_value === "number" && Number.isFinite(value.double_value)) return value.double_value;
      if (typeof value.integer_value === "number" || typeof value.integer_value === "bigint") return Number(value.integer_value);
    }
    return undefined;
  };
  let fetchTimer: ReturnType<typeof setInterval> | undefined;
  const stopFetching = () => { if (fetchTimer != undefined) { clearInterval(fetchTimer); fetchTimer = undefined; } };
  const fetchCurrent = () => {
    if (!context.callService) { stopFetching(); return; }
    if (allKnown()) { stopFetching(); return; }
    try {
      void context.callService("/foundation_node/get_parameters", { names: controls.map((control) => control.name.slice("/foundation_node.".length)) }).then((result) => {
        const values = (result as { values?: unknown[] } | undefined)?.values;
        if (!Array.isArray(values)) return;
        const map = new Map<string, unknown>();
        controls.forEach((control, index) => { const value = numericValue(values[index]); if (value != undefined) map.set(control.name, value); });
        if (map.size > 0) { fetched = map; applyParameters(); }
        if (allKnown()) stopFetching();
      }).catch(() => { /* Foundation is not up yet; the interval retries. */ });
    } catch { stopFetching(); /* Service calls unsupported on this connection; live reports still apply. */ }
  };
  if (context.callService) { fetchCurrent(); fetchTimer = setInterval(fetchCurrent, 2000); cleanup.push(stopFetching); }
  context.onRender = (state, done) => { if (state.parameters != undefined) { live = state.parameters; applyParameters(); } done(); };
  return () => { cleanup.forEach((fn) => fn()); root.replaceChildren(); };
}
export function activate(context: ExtensionContext): void { context.registerPanel({ name: "actuator-tuning", initPanel }); context.registerPanel({ name: "actuator-positions", initPanel: initPositions }); context.registerPanel({ name: "joystick-teleop", initPanel: initJoystickTeleopPanel }); }
