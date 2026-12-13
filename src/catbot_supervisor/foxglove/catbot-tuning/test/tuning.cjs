const test = require("node:test");
const assert = require("node:assert/strict");
const { JSDOM } = require("jsdom");

const groups = ["abduction", "flexion", "knee"];
const kinds = [
  { suffix: "speed", parameter: "speed_motor_turns_s", max: 50 },
  { suffix: "acceleration", parameter: "accel_motor_turns_s2", max: 60 },
];
const parameter = (group, kind) => `/foundation_node.${group}.${kind.parameter}`;
const label = (group, kind) => `${group[0].toUpperCase()}${group.slice(1)} ${kind.suffix}`;
const allParameters = () => groups.flatMap((group) => kinds.map((kind) => [parameter(group, kind), kind]));

function panel(options = {}) {
  const dom = new JSDOM('<div id="panel"></div>');
  const oldDocument = global.document;
  global.document = dom.window.document;
  let init;
  require("../dist/extension.js").activate({
    registerPanel: (p) => {
      if (p.name === "actuator-tuning") init = p.initPanel;
    },
  });
  const calls = [];
  const context = {
    panelElement: document.querySelector("#panel"),
    watch() {},
    setParameter(name, value) { calls.push({ name, value }); },
    ...options,
  };
  const cleanup = init(context);
  return {
    calls,
    element: context.panelElement,
    render(state) { context.onRender(state, () => {}); },
    report(values) { context.onRender({ parameters: new Map(Object.entries(values)) }, () => {}); },
    row(label) {
      const slider = context.panelElement.querySelector(`[aria-label="${label}"]`);
      return { slider, number: slider.parentElement.querySelector('input[type="number"]'), section: slider.closest("section") };
    },
    change(input, value) {
      input.value = String(value);
      input.dispatchEvent(new dom.window.Event("input"));
      input.dispatchEvent(new dom.window.Event("change"));
    },
    close() { cleanup(); global.document = oldDocument; dom.window.close(); },
  };
}

test("panel content lives in a scroll region that handles wheel events itself", () => {
  const p = panel();
  const scroller = p.element.querySelector("[data-scroll-region]");
  assert.ok(scroller, "scroll region exists (Foxglove does not scroll panels natively)");
  assert.equal(p.element.style.overflow, "hidden");
  assert.equal(scroller.style.overflowY, "auto");
  assert.ok(scroller.contains(p.row("Abduction speed").section), "rows render inside the scroll region");
  // jsdom stores no layout scroll offset; capture assignments instead.
  let assigned;
  Object.defineProperty(scroller, "scrollTop", {
    configurable: true,
    get: () => assigned ?? 0,
    set: (v) => { assigned = v; },
  });
  const WheelEvent = p.element.ownerDocument.defaultView.WheelEvent;
  const pixels = new WheelEvent("wheel", { deltaY: 120, bubbles: true, cancelable: true });
  scroller.dispatchEvent(pixels);
  assert.equal(assigned, 120, "pixel wheel delta scrolls the region");
  assert.equal(pixels.defaultPrevented, true, "wheel is consumed so the app never sees it");
  const lines = new WheelEvent("wheel", { deltaY: 3, deltaMode: 1, bubbles: true, cancelable: true });
  scroller.dispatchEvent(lines);
  assert.equal(assigned, 120 + 3 * 16, "line wheel delta is converted to pixels");
  p.close();
});

test("all speed and acceleration controls display a 1 ROS report without warnings or writes", () => {
  const p = panel();
  try {
    p.report(Object.fromEntries(allParameters().map(([name]) => [name, 1])));
    for (const [name, kind] of allParameters()) {
      const group = name.split(".")[1];
      const row = p.row(label(group, kind));
      assert.equal(row.slider.disabled, false);
      assert.equal(Number(row.slider.value), 1);
      assert.equal(Number(row.number.value), 1);
      assert.match(row.section.textContent, /1 \(ROS\)/);
      assert.doesNotMatch(row.section.textContent, /outside slider range/);
    }
    assert.deepEqual(p.calls, []);
  } finally { p.close(); }
});

test("sliders and numeric inputs request low and high values and wait for ROS reports", () => {
  const p = panel();
  try {
    const values = Object.fromEntries(allParameters().map(([name]) => [name, 1]));
    p.report(values);
    for (const [name, kind] of allParameters()) {
      const group = name.split(".")[1];
      const row = p.row(label(group, kind));
      for (const [input, value] of [[row.slider, 0.1], [row.number, 0.5], [row.slider, kind.max]]) {
        p.change(input, value);
        assert.deepEqual(p.calls.at(-1), { name, value });
        assert.match(row.section.textContent, /awaiting ROS report/);
        values[name] = value;
        p.report(values);
        assert.equal(Number(row.slider.value), value);
        assert.equal(Number(row.number.value), value);
        assert.doesNotMatch(row.section.textContent, /awaiting ROS report|outside slider range/);
      }
    }
    assert.equal(p.calls.length, 18);
  } finally { p.close(); }
});

const flush = async () => { await Promise.resolve(); await new Promise((resolve) => setImmediate(resolve)); };
const fetchedValues = { abduction: 2.5, flexion: 2.5, knee: 3 };
const fetchedNames = [
  "abduction.speed_motor_turns_s", "abduction.accel_motor_turns_s2",
  "flexion.speed_motor_turns_s", "flexion.accel_motor_turns_s2",
  "knee.speed_motor_turns_s", "knee.accel_motor_turns_s2",
];
const getParametersResponse = (values) => ({
  values: fetchedNames.map((name) => ({ type: 3, double_value: values[name.split(".")[0]] })),
});

test("startup fetch displays the speeds and accelerations already set on Foundation", async () => {
  const requests = [];
  const p = panel({
    callService(name, req) { requests.push({ name, req }); return Promise.resolve(getParametersResponse(fetchedValues)); },
  });
  try {
    await flush();
    assert.deepEqual(requests, [{
      name: "/foundation_node/get_parameters",
      req: { names: fetchedNames },
    }]);
    assert.equal(p.element.querySelector('[aria-label="Global gain"]'), null);
    assert.equal(Number(p.row("Abduction speed").number.value), 2.5);
    assert.equal(Number(p.row("Abduction acceleration").number.value), 2.5);
    assert.equal(Number(p.row("Knee speed").number.value), 3);
    assert.equal(Number(p.row("Knee acceleration").number.value), 3);
    assert.deepEqual(p.calls, []);
  } finally { p.close(); }
});

test("fetch retries while Foundation is unavailable, keeps polling, and live reports override it", async () => {
  const realSetInterval = global.setInterval;
  const realClearInterval = global.clearInterval;
  let tick;
  global.setInterval = (fn) => { tick = fn; return 1; };
  global.clearInterval = () => {};
  let attempts = 0;
  const p = panel({
    callService() {
      attempts += 1;
      if (attempts === 1) return Promise.reject(new Error("service unavailable"));
      return Promise.resolve(getParametersResponse(fetchedValues));
    },
  });
  try {
    await flush();
    assert.equal(attempts, 1);
    assert.equal(p.row("Knee speed").slider.disabled, true);
    tick();
    await flush();
    assert.equal(attempts, 2);
    assert.equal(Number(p.row("Knee speed").number.value), 3);
    assert.equal(Number(p.row("Knee acceleration").number.value), 3);
    // Polling continues after values arrive so an external reset that
    // Foxglove does not push still reaches the sliders.
    tick();
    await flush();
    assert.equal(attempts, 3);
    p.report({ [parameter("knee", kinds[0])]: 5, [parameter("knee", kinds[1])]: 45 });
    assert.equal(Number(p.row("Knee speed").number.value), 5);
    assert.equal(Number(p.row("Knee acceleration").number.value), 45);
  } finally {
    p.close();
    global.setInterval = realSetInterval;
    global.clearInterval = realClearInterval;
  }
});

test("a render without parameters keeps the reported values, and service-less connections wait for reports", () => {
  const p = panel();
  try {
    assert.equal(p.row("Knee speed").slider.disabled, true);
    p.report({ [parameter("knee", kinds[0])]: 2 });
    assert.equal(Number(p.row("Knee speed").number.value), 2);
    p.render({ parameters: undefined });
    assert.equal(p.row("Knee speed").slider.disabled, false);
    assert.equal(Number(p.row("Knee speed").number.value), 2);
  } finally { p.close(); }
});

test("validation, mixed reports, and out-of-range values remain visible", () => {
  const p = panel();
  try {
    p.report({
      [parameter("abduction", kinds[0])]: -1,
      [parameter("abduction", kinds[1])]: -1,
      [parameter("flexion", kinds[0])]: 55,
      [parameter("flexion", kinds[1])]: 70,
    });
    const mixedSpeed = p.row("Abduction speed");
    assert.match(mixedSpeed.section.textContent, /Mixed.*Different configured values/);
    assert.doesNotMatch(mixedSpeed.section.textContent, /outside slider range/);
    const mixedAccel = p.row("Abduction acceleration");
    assert.match(mixedAccel.section.textContent, /Mixed.*Different configured values/);
    assert.doesNotMatch(mixedAccel.section.textContent, /outside slider range/);
    assert.match(p.row("Flexion speed").section.textContent, /55 \(ROS\).*outside slider range/);
    assert.match(p.row("Flexion acceleration").section.textContent, /70 \(ROS\).*outside slider range/);
    for (const value of [0, -1, 50.1]) {
      p.change(mixedSpeed.number, value);
      assert.match(mixedSpeed.section.textContent, /Enter a value from 0.1 to 50/);
    }
    for (const value of [0, -1, 60.1]) {
      p.change(mixedAccel.number, value);
      assert.match(mixedAccel.section.textContent, /Enter a value from 0.1 to 60/);
    }
    // 25 turns/s was outside the old 0.1–20 speed range; it is in range now.
    p.report({ [parameter("flexion", kinds[0])]: 25 });
    assert.match(p.row("Flexion speed").section.textContent, /25 \(ROS\)/);
    assert.doesNotMatch(p.row("Flexion speed").section.textContent, /outside slider range/);
    assert.equal(p.row("Knee speed").slider.disabled, true);
    assert.equal(p.row("Knee acceleration").slider.disabled, true);
    assert.deepEqual(p.calls, []);
  } finally { p.close(); }
});

test("external reset updates sliders without writes, and deltas do not revert other controls", async () => {
  let fetched = { abduction: 7, flexion: 7, knee: 7 };
  const p = panel({
    callService() { return Promise.resolve(getParametersResponse(fetched)); },
  });
  try {
    await flush();
    assert.equal(Number(p.row("Knee speed").slider.value), 7);
    // A live delta for one control must not revert the others to the
    // stale fetched snapshot.
    p.report({ [parameter("flexion", kinds[0])]: 3 });
    assert.equal(Number(p.row("Flexion speed").slider.value), 3);
    assert.equal(Number(p.row("Knee speed").slider.value), 7);
    // External reset to profile values, delivered as a live delta.
    p.report(Object.fromEntries(allParameters().map(([name]) => [name, 1])));
    for (const [name, kind] of allParameters()) {
      const row = p.row(label(name.split(".")[1], kind));
      assert.equal(Number(row.slider.value), 1);
      assert.equal(Number(row.number.value), 1);
      assert.match(row.section.textContent, /1 \(ROS\)/);
    }
    assert.deepEqual(p.calls, [], "external sync must not bounce back as requests");
  } finally { p.close(); }
});

test("periodic fetch reflects an external reset that was never pushed", async () => {
  const realSetInterval = global.setInterval;
  const realClearInterval = global.clearInterval;
  let tick;
  global.setInterval = (fn) => { tick = fn; return 1; };
  global.clearInterval = () => {};
  let fetched = { abduction: 7, flexion: 7, knee: 7 };
  const p = panel({
    callService() { return Promise.resolve(getParametersResponse(fetched)); },
  });
  try {
    await flush();
    assert.equal(Number(p.row("Abduction acceleration").slider.value), 7);
    fetched = { abduction: 1, flexion: 1, knee: 1 };
    tick();
    await flush();
    assert.equal(Number(p.row("Abduction acceleration").slider.value), 1);
    assert.equal(Number(p.row("Knee speed").number.value), 1);
    assert.deepEqual(p.calls, []);
  } finally {
    p.close();
    global.setInterval = realSetInterval;
    global.clearInterval = realClearInterval;
  }
});

test("external change does not fight an in-progress drag, then applies after cancel", () => {
  const p = panel();
  try {
    p.report(Object.fromEntries(allParameters().map(([name]) => [name, 2])));
    const row = p.row("Knee speed");
    row.slider.value = "9";
    row.slider.dispatchEvent(new p.element.ownerDocument.defaultView.Event("input"));
    p.report({ [parameter("knee", kinds[0])]: 1 });
    assert.equal(Number(row.slider.value), 9, "drag value is not overwritten");
    assert.match(row.section.textContent, /1 \(ROS\)/);
    row.slider.dispatchEvent(new p.element.ownerDocument.defaultView.Event("pointercancel"));
    assert.equal(Number(row.slider.value), 1, "authoritative value applies once editing ends");
  } finally { p.close(); }
});

test("external change supersedes a pending request instead of warning", () => {
  const p = panel();
  try {
    p.report(Object.fromEntries(allParameters().map(([name]) => [name, 2])));
    const row = p.row("Knee speed");
    p.change(row.slider, 8);
    assert.match(row.section.textContent, /awaiting ROS report/);
    // Stale snapshot of the pre-request value keeps waiting.
    p.report({ [parameter("knee", kinds[0])]: 2 });
    assert.match(row.section.textContent, /awaiting ROS report/);
    assert.equal(Number(row.slider.value), 8);
    // A different authoritative value supersedes the request.
    p.report({ [parameter("knee", kinds[0])]: 1 });
    assert.equal(Number(row.slider.value), 1);
    assert.doesNotMatch(row.section.textContent, /awaiting ROS report|didn't go through/);
  } finally { p.close(); }
});
