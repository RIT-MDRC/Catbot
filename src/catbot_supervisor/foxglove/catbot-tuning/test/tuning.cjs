const test = require("node:test");
const assert = require("node:assert/strict");
const { JSDOM } = require("jsdom");

const groups = ["abduction", "flexion", "knee"];
const parameter = (group) => `/foundation_node.${group}.speed_motor_turns_s`;

function panel() {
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
  };
  const cleanup = init(context);
  return {
    calls,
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
