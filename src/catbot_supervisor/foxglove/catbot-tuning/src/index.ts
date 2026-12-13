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
    let pendingBefore: number | undefined;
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
      warning = ""; editing = false; pending = value; pendingBefore = current;
      slider.value = String(value); number.value = String(value); setStatus();
      try { context.setParameter(control.name, value); }
      catch { pending = undefined; warning = "Request could not be sent"; restore(); setStatus(); return; }
      timer = setTimeout(() => { timer = undefined; pending = undefined; pendingBefore = undefined; warning = "Request didn't go through (no matching ROS report)"; if (!editing) restore(); setStatus(); }, 3000);
    };
    slider.addEventListener("input", () => { editing = true; warning = ""; number.value = slider.value; setStatus(); });
    slider.addEventListener("change", () => send(Number(slider.value)));
    // A drag that ends without a change (or is cancelled) must not leave
    // editing stuck on, or external updates would never reach the slider.
    slider.addEventListener("pointerup", () => { setTimeout(() => { if (pending == undefined) { editing = false; restore(); setStatus(); } }, 0); });
    slider.addEventListener("pointercancel", () => { editing = false; restore(); setStatus(); });
    number.addEventListener("input", () => { editing = true; warning = ""; setStatus(); });
    number.addEventListener("change", () => { if (number.value.trim() === "") { warning = "Enter a value"; setStatus(); return; } send(Number(number.value)); });
    number.addEventListener("keydown", (event) => { if (event.key === "Enter") { event.preventDefault(); number.blur(); } });
    number.addEventListener("blur", () => { if (pending == undefined) { editing = false; restore(); setStatus(); } });
    dismiss.addEventListener("click", () => { warning = ""; setStatus(); });
    const update = (parameters: ReadonlyMap<string, unknown> | undefined) => {
      // A missing field means the values have not changed since the last
      // render (RenderState contract), not that they became unavailable.
      if (parameters == undefined) return;
      const value = parameters.get(control.name);
      current = typeof value === "number" && Number.isFinite(value) ? value : undefined;
      slider.disabled = current == undefined; number.disabled = current == undefined;
      reported.textContent = current == undefined ? "Unavailable" : mixed() ? "Mixed" : `${current} (ROS)`;
      if (pending != undefined && current != undefined && Math.abs(current - pending) < 1e-8) { if (timer != undefined) clearTimeout(timer); timer = undefined; pending = undefined; pendingBefore = undefined; }
      else if (pending != undefined && current != undefined && pendingBefore != undefined && Math.abs(current - pendingBefore) >= 1e-8) {
        // An external change (reset, another client) superseded the
        // pending request: show the authoritative value instead of
        // waiting out the timeout with a misleading warning. A report
        // equal to the pre-request value is just a stale snapshot and
        // keeps waiting for the request's own confirmation.
        if (timer != undefined) clearTimeout(timer); timer = undefined; pending = undefined; pendingBefore = undefined; warning = "";
      }
      if (!editing && pending == undefined) restore();
      setStatus();
    };
    cleanup.push(() => { if (timer != undefined) clearTimeout(timer); });
    updates.push(update);
  }
  // RenderState.parameters only carries values the data source has pushed
  // since the last render, so it is a delta, not a snapshot: accumulate it
  // into one authoritative map instead of replacing it, or a later delta
  // for one control would revert the others to stale fetched values.
  // Values already set on Foundation before this panel opened may never be
  // pushed, and an external reset may not be pushed either, so also poll
  // Foundation's get_parameters service as an authoritative snapshot.
  // A fetch response must not overwrite a live delta that arrived while
  // the request was in flight, hence the per-name live sequence guard.
  const known = new Map<string, unknown>();
  const liveSequence = new Map<string, number>();
  let sequence = 0;
  const applyParameters = () => { for (const update of updates) update(known); };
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
    const startedAt = sequence;
    try {
      void context.callService("/foundation_node/get_parameters", { names: controls.map((control) => control.name.slice("/foundation_node.".length)) }).then((result) => {
        const values = (result as { values?: unknown[] } | undefined)?.values;
        if (!Array.isArray(values)) return;
        let changed = false;
        controls.forEach((control, index) => {
          const value = numericValue(values[index]);
          if (value == undefined) return;
          if ((liveSequence.get(control.name) ?? 0) > startedAt) return;
          if (known.get(control.name) !== value) { known.set(control.name, value); changed = true; }
        });
        if (changed) applyParameters();
      }).catch(() => { /* Foundation is not up yet; the interval retries. */ });
    } catch { stopFetching(); /* Service calls unsupported on this connection; live reports still apply. */ }
  };
  if (context.callService) { fetchCurrent(); fetchTimer = setInterval(fetchCurrent, 2000); cleanup.push(stopFetching); }
  context.onRender = (state, done) => {
    if (state.parameters != undefined) {
      for (const [name, value] of state.parameters) { known.set(name, value); liveSequence.set(name, ++sequence); }
      applyParameters();
    }
    done();
  };
  return () => { cleanup.forEach((fn) => fn()); root.replaceChildren(); };
}
export function activate(context: ExtensionContext): void { context.registerPanel({ name: "actuator-tuning", initPanel }); context.registerPanel({ name: "actuator-positions", initPanel: initPositions }); context.registerPanel({ name: "joystick-teleop", initPanel: initJoystickTeleopPanel }); }
