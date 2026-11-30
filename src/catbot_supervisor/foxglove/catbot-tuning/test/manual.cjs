const test = require("node:test");
const assert = require("node:assert/strict");
const { JSDOM } = require("jsdom");

test("manual controls use live bounds, stream latest targets, and lock for policy", () => {
  const dom = new JSDOM('<div id="panel"></div>');
  const oldDocument = global.document,
    oldInterval = global.setInterval,
    oldClear = global.clearInterval,
    oldNow = Date.now;
  global.document = dom.window.document;
  let interval,
    now = 10000;
  global.setInterval = (fn) => {
    interval = fn;
    return 1;
  };
  global.clearInterval = () => {};
  Date.now = () => now;
  try {
    let init;
    require("../dist/extension.js").activate({
      registerPanel: (p) => {
        if (p.name === "actuator-positions") init = p.initPanel;
      },
    });
    const calls = [];
    const context = {
      panelElement: document.querySelector("#panel"),
      initialState: { commandMode: "drag" },
      saveState() {},
      subscribe() {},
      unsubscribeAll() {},
      watch() {},
      callService(name, req) {
        calls.push({ name, req });
        return Promise.resolve({ success: true });
      },
    };
    const cleanup = init(context);
    const event = (topic, message) =>
      context.onRender({ currentFrame: [{ topic, message }] }, () => {});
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
    event("/rpi/supervisor/status", { mode: "idle", script: "" });
    event("/body/state/limits", {
      data: JSON.stringify(
        Object.fromEntries(names.map((n) => [n, [-20, 60]])),
      ),
    });
    event("/body/state/error", {
      actuators: names.map((actuator_name) => ({
        actuator_name,
        heartbeat_available: true,
        axis_error_flags: 0,
        motor_error_flags: 0,
        encoder_error_flags: 0,
        sensorless_error_flags: 0,
        controller_error_flags: 0,
      })),
    });
    event("/body/state/position", {
      actuators: names.map((actuator_name) => ({
        actuator_name,
        valid: true,
        position_degrees: 0,
      })),
    });
    const slider = document.querySelector("input[type=range]");
    assert.equal(slider.disabled, false);
    assert.equal(Number(slider.value), -0.5);
    slider.dispatchEvent(new dom.window.Event("pointerdown"));
    slider.value = "0.5";
    slider.dispatchEvent(new dom.window.Event("input"));
    assert.equal(calls.length, 1);
    assert.equal(calls[0].req.position_degrees, 40);
    assert.equal(calls[0].req.streaming, true);
    now += 20;
    slider.value = "0.6";
    slider.dispatchEvent(new dom.window.Event("input"));
    assert.equal(calls.length, 1);
    now += 30;
    interval();
    assert.equal(calls.length, 2);
    assert.equal(calls[1].req.position_degrees, 44);
    slider.dispatchEvent(new dom.window.Event("pointerup"));
    assert.equal(calls.length, 3);
    assert.equal(calls[2].req.streaming, false);
    event("/rpi/supervisor/status", { mode: "running", script: "" });
    assert.equal(slider.disabled, true);
    interval();
    assert.equal(calls.length, 3);
    cleanup();
  } finally {
    global.document = oldDocument;
    global.setInterval = oldInterval;
    global.clearInterval = oldClear;
    Date.now = oldNow;
  }
});
