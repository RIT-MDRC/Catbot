const test = require("node:test");
const assert = require("node:assert/strict");
const { JSDOM } = require("jsdom");

const groups = ["abduction", "flexion", "knee"];
const parameter = (group) => `/foundation_node.${group}.speed_motor_turns_s`;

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

test("all speed controls display a 1 turn/s ROS report without warnings or writes", () => {
  const p = panel();
  try {
    p.report(Object.fromEntries(groups.map((group) => [parameter(group), 1])));
    for (const group of groups) {
      const row = p.row(`${group[0].toUpperCase()}${group.slice(1)} speed`);
      assert.equal(row.slider.disabled, false);
      assert.equal(Number(row.slider.value), 1);
      assert.equal(Number(row.number.value), 1);
      assert.match(row.section.textContent, /1 \(ROS\)/);
      assert.doesNotMatch(row.section.textContent, /outside slider range/);
    }
    assert.deepEqual(p.calls, []);
  } finally { p.close(); }
});

test("sliders and numeric inputs request low and high speeds and wait for ROS reports", () => {
  const p = panel();
  try {
    const values = Object.fromEntries(groups.map((group) => [parameter(group), 1]));
    p.report(values);
    for (const group of groups) {
      const row = p.row(`${group[0].toUpperCase()}${group.slice(1)} speed`);
      for (const [input, value] of [[row.slider, 0.1], [row.number, 0.5], [row.slider, 20]]) {
        p.change(input, value);
        assert.deepEqual(p.calls.at(-1), { name: parameter(group), value });
        assert.match(row.section.textContent, /awaiting ROS report/);
        values[parameter(group)] = value;
        p.report(values);
        assert.equal(Number(row.slider.value), value);
        assert.equal(Number(row.number.value), value);
        assert.doesNotMatch(row.section.textContent, /awaiting ROS report|outside slider range/);
      }
    }
    assert.equal(p.calls.length, 9);
  } finally { p.close(); }
});

const flush = async () => { await Promise.resolve(); await new Promise((resolve) => setImmediate(resolve)); };
const fetchedValues = { gain: 0.4, abduction: 2.5, flexion: 2.5, knee: 3 };
const getParametersResponse = (values) => ({
  values: [values.gain, values.abduction, values.flexion, values.knee].map((double_value) => ({ type: 3, double_value })),
});

test("startup fetch displays the speed and gain already set on Foundation", async () => {
  const requests = [];
  const p = panel({
    callService(name, req) { requests.push({ name, req }); return Promise.resolve(getParametersResponse(fetchedValues)); },
  });
  try {
    await flush();
    assert.deepEqual(requests, [{
      name: "/foundation_node/get_parameters",
      req: { names: ["policy_gain_scale", "abduction.speed_motor_turns_s", "flexion.speed_motor_turns_s", "knee.speed_motor_turns_s"] },
    }]);
    const gain = p.row("Global gain");
    assert.equal(gain.slider.disabled, false);
    assert.equal(Number(gain.number.value), 0.4);
    assert.match(gain.section.textContent, /0\.4 \(ROS\)/);
    assert.equal(Number(p.row("Abduction speed").number.value), 2.5);
    assert.equal(Number(p.row("Knee speed").number.value), 3);
    assert.deepEqual(p.calls, []);
  } finally { p.close(); }
});

test("startup fetch retries while Foundation is unavailable, then live reports override it", async () => {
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
    tick();
    await flush();
    assert.equal(attempts, 2);
    p.report({ [parameter("knee")]: 5 });
    assert.equal(Number(p.row("Knee speed").number.value), 5);
    assert.equal(Number(p.row("Global gain").number.value), 0.4);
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
    p.report({ [parameter("knee")]: 2 });
    assert.equal(Number(p.row("Knee speed").number.value), 2);
    p.render({ parameters: undefined });
    assert.equal(p.row("Knee speed").slider.disabled, false);
    assert.equal(Number(p.row("Knee speed").number.value), 2);
  } finally { p.close(); }
});

test("speed validation, mixed reports, and gain bounds remain visible", () => {
  const p = panel();
  try {
    p.report({ [parameter("abduction")]: -1, [parameter("flexion")]: 25, "/foundation_node.policy_gain_scale": 0.1 });
    const mixed = p.row("Abduction speed");
    assert.match(mixed.section.textContent, /Mixed.*Different configured values/);
    assert.doesNotMatch(mixed.section.textContent, /outside slider range/);
    assert.match(p.row("Flexion speed").section.textContent, /25 \(ROS\).*outside slider range/);
    for (const value of [0, -1, 20.1]) {
      p.change(mixed.number, value);
      assert.match(mixed.section.textContent, /Enter a value from 0.1 to 20/);
    }
    p.change(p.row("Global gain").number, 1.1);
    assert.match(p.row("Global gain").section.textContent, /Enter a value from 0.1 to 1/);
    assert.equal(p.row("Knee speed").slider.disabled, true);
    assert.deepEqual(p.calls, []);
  } finally { p.close(); }
});
