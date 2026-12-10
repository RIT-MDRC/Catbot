const test = require("node:test");
const assert = require("node:assert/strict");
const { JSDOM } = require("jsdom");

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

function panel(options = {}) {
  const dom = new JSDOM('<div id="panel"></div>');
  const oldDocument = global.document,
    oldInterval = global.setInterval,
    oldClear = global.clearInterval,
    oldNow = Date.now;
  global.document = dom.window.document;
  let interval,
    now = 10000,
    init;
  global.setInterval = (fn) => {
    interval = fn;
    return 1;
  };
  global.clearInterval = () => {};
  Date.now = () => now;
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
    ...options,
  };
  const cleanup = init(context);
  const event = (topic, message) =>
    context.onRender({ currentFrame: [{ topic, message }] }, () => {});
  const positions = () =>
    event("/body/state/position", {
      actuators: names.map((actuator_name) => ({
        actuator_name,
        valid: true,
        position_degrees: 0,
      })),
    });
  const limits = () =>
    event("/body/state/limits", {
      data: JSON.stringify(
        Object.fromEntries(names.map((n) => [n, [-20, 60]])),
      ),
    });
  const health = (overrides = {}) =>
    event("/body/state/error", {
      actuators: names.map((actuator_name) => ({
        actuator_name,
        heartbeat_available: true,
        axis_error_flags: 0,
        motor_error_flags: 0,
        encoder_error_flags: 0,
        sensorless_error_flags: 0,
        controller_error_flags: 0,
        ...(actuator_name === "fla" ? overrides : {}),
      })),
    });
  return {
    context,
    event,
    calls,
    dom,
    positions,
    limits,
    health,
    status: (mode = "idle", extra = {}) =>
      event("/rpi/supervisor/status", { mode, script: "", ...extra }),
    healthy() {
      this.status();
      limits();
      health();
      positions();
    },
    advance: (ms) => {
      now += ms;
    },
    tick: () => interval(),
    get slider() {
      return context.panelElement.querySelector("input[type=range]");
    },
    get message() {
      return context.panelElement.querySelector('[role="status"]').textContent;
    },
    get text() {
      return context.panelElement.textContent;
    },
    close() {
      cleanup();
      global.document = oldDocument;
      global.setInterval = oldInterval;
      global.clearInterval = oldClear;
      Date.now = oldNow;
      dom.window.close();
    },
  };
}

test("positions content lives in a scroll region that handles wheel events itself", () => {
  const p = panel();
  const root = p.slider.closest("[data-scroll-region]")?.parentElement;
  const scroller = root?.querySelector("[data-scroll-region]");
  assert.ok(scroller, "scroll region exists (Foxglove does not scroll panels natively)");
  assert.equal(root.style.overflow, "hidden");
  assert.equal(scroller.style.overflowY, "auto");
  assert.ok(scroller.contains(p.slider), "joint rows render inside the scroll region");
  let assigned;
  Object.defineProperty(scroller, "scrollTop", {
    configurable: true,
    get: () => assigned ?? 0,
    set: (v) => { assigned = v; },
  });
  const WheelEvent = scroller.ownerDocument.defaultView.WheelEvent;
  const event = new WheelEvent("wheel", { deltaY: 90, bubbles: true, cancelable: true });
  scroller.dispatchEvent(event);
  assert.equal(assigned, 90, "wheel delta scrolls the region");
  assert.equal(event.defaultPrevented, true, "wheel is consumed so the app never sees it");
  p.close();
});

test("manual controls use live bounds, stream latest targets, and lock for policy", () => {
  const p = panel();
  try {
    p.healthy();
    const slider = p.slider;
    assert.equal(slider.disabled, false);
    assert.equal(Number(slider.value), -0.5);
    slider.dispatchEvent(new p.dom.window.Event("pointerdown"));
    slider.value = "0.5";
    slider.dispatchEvent(new p.dom.window.Event("input"));
    assert.equal(p.calls.length, 1);
    assert.equal(p.calls[0].req.position_degrees, 40);
    assert.equal(p.calls[0].req.streaming, true);
    p.advance(20);
    slider.value = "0.6";
    slider.dispatchEvent(new p.dom.window.Event("input"));
    assert.equal(p.calls.length, 1);
    p.advance(30);
    p.tick();
    assert.equal(p.calls.length, 2);
    assert.equal(p.calls[1].req.position_degrees, 44);
    slider.dispatchEvent(new p.dom.window.Event("pointerup"));
    assert.equal(p.calls.length, 3);
    assert.equal(p.calls[2].req.streaming, false);
    p.status("running");
    assert.equal(slider.disabled, true);
    assert.match(p.message, /Policy motion is active.*Pause or stop/);
    p.tick();
    assert.equal(p.calls.length, 3);
  } finally {
    p.close();
  }
});

test("disabled controls name missing or stale inputs and recover as updates arrive", () => {
  const p = panel();
  try {
    p.tick();
    assert.match(
      p.message,
      /Waiting for Pi supervisor status.*\/rpi\/supervisor\/status/,
    );
    assert.match(
      p.message,
      /Waiting for actuator positions.*\/body\/state\/position/,
    );
    p.healthy();
    assert.equal(p.slider.disabled, false);
    p.advance(2100);
    p.status();
    p.limits();
    p.health();
    assert.equal(p.slider.disabled, true);
    assert.match(
      p.message,
      /No recent actuator positions: last update 2.1 s.*\/body\/state\/position/,
    );
    assert.doesNotMatch(p.message, /No recent Pi supervisor status/);
    p.positions();
    assert.equal(p.slider.disabled, false);
    p.advance(3100);
    p.status();
    p.health();
    p.positions();
    assert.equal(p.slider.disabled, true);
    assert.match(
      p.message,
      /No recent configured position limits.*\/body\/state\/limits/,
    );
    p.limits();
    p.positions();
    assert.equal(p.slider.disabled, false);
    p.status("emergency", { reason: "operator emergency" });
    assert.match(
      p.message,
      /Emergency stop is latched: operator emergency.*recover the Pi supervisor/,
    );
    p.status("holding", { script: "home_robot" });
    assert.match(p.message, /Script "home_robot" is active.*finish or stop/);
    p.status();
    p.health({ heartbeat_available: false });
    assert.equal(p.slider.disabled, true);
    assert.match(p.text, /Motor heartbeat is missing.*controller power/);
    p.health();
    assert.equal(p.slider.disabled, false);
    assert.doesNotMatch(p.text, /Motor heartbeat is missing/);
    assert.equal(p.calls.length, 0);
  } finally {
    p.close();
  }
});

test("read-only connections explain the missing service capability", () => {
  const p = panel({ callService: undefined });
  try {
    p.healthy();
    assert.equal(p.slider.disabled, true);
    assert.match(
      p.message,
      /connection cannot call ROS services.*live Foxglove WebSocket/,
    );
    assert.match(p.message, /recordings are read-only/);
    assert.doesNotMatch(p.message, /Waiting for/);
  } finally {
    p.close();
  }
});

for (const [name, callService] of [
  ["asynchronous", () => Promise.reject(new Error("service not advertised"))],
  [
    "synchronous",
    () => {
      throw new Error("service not advertised");
    },
  ],
]) {
  test(`${name} service errors stay visible until a newer target succeeds`, async () => {
    const p = panel({ callService });
    try {
      p.healthy();
      p.slider.dispatchEvent(new p.dom.window.Event("pointerdown"));
      p.slider.dispatchEvent(new p.dom.window.Event("input"));
      await new Promise(setImmediate);
      assert.match(p.text, /Could not send the target: service not advertised/);
      assert.match(p.text, /\/rpi\/supervisor\/manual_position/);
      p.positions();
      assert.match(p.text, /service not advertised/);
      p.context.callService = () => Promise.resolve({ success: true });
      p.advance(50);
      p.tick();
      await new Promise(setImmediate);
      assert.doesNotMatch(p.text, /service not advertised/);
    } finally {
      p.close();
    }
  });
}

test("supervisor rejection includes its reason", async () => {
  const p = panel({
    callService: () =>
      Promise.resolve({ success: false, message: "actuator not homed" }),
  });
  try {
    p.healthy();
    p.slider.dispatchEvent(new p.dom.window.Event("pointerdown"));
    p.slider.dispatchEvent(new p.dom.window.Event("input"));
    await new Promise(setImmediate);
    assert.match(p.text, /Supervisor rejected the target: actuator not homed/);
  } finally {
    p.close();
  }
});
