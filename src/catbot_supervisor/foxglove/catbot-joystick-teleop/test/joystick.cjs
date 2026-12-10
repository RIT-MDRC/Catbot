'use strict';
/* Panel-level proof for the Joystick Teleop extension, in the same jsdom +
   node:test style as catbot-tuning's tests. Mounts the REAL shipped panel
   (dist/extension.js) with a mock PanelExtensionContext that records every
   advertise / publish / saveState / settings-tree call, then drives it with
   pointer events and settings updates exactly as Foxglove would.
 *
 * Covered, one test per requested feature:
 *  1. settings tree matches/exceeds the built-in Teleop panel's settings
 *  2. stick is centered (flex centering) and sized from min(width, height)
 *  3. dragging publishes analog Twist values at the configured rate
 *  4. releasing springs the knob back to 0 and publishes a zero Twist
 *  5. settings take effect: topic (re-advertise + publish target), per-axis
 *     max, and positional vs radial mode
 *  6. settings persist through saveState
 * jsdom has no layout engine, so element rects are stubbed from the panel
 * size the test sets; the diameter/flex assertions read the panel's own
 * rendered styles, which is what determines real-browser layout. */
const test = require('node:test');
const assert = require('node:assert/strict');
const { JSDOM } = require('jsdom');

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

let panelSize = { w: 520, h: 360 };
const resizeCallbacks = [];

function makePanel() {
  const dom = new JSDOM('<!DOCTYPE html><body><div id="panel"></div></body>', {
    pretendToBeVisual: true,
  });
  const { window } = dom;

  // Node 24 exposes some of these as getter-only globals; defineProperty
  // installs the jsdom versions regardless.
  for (const [key, value] of Object.entries({
    window,
    document: window.document,
    navigator: window.navigator,
    HTMLElement: window.HTMLElement,
    Element: window.Element,
    Node: window.Node,
    MouseEvent: window.MouseEvent,
    Event: window.Event,
  })) {
    Object.defineProperty(global, key, { value, configurable: true, writable: true });
  }
  global.IS_REACT_ACT_ENVIRONMENT = true;
  global.ResizeObserver = class {
    constructor(cb) { this.cb = cb; resizeCallbacks.push(this); }
    observe() {}
    unobserve() {}
    disconnect() {}
    fire() { this.cb([], this); }
  };

  // jsdom has no layout: derive rects from the test's panel size. The base
  // (role=application) is centered by the panel's flex layout in a real
  // browser; here its rect is computed centered so pointer math can run.
  window.HTMLElement.prototype.getBoundingClientRect = function () {
    if (this.getAttribute && this.getAttribute('role') === 'application') {
      const d = parseFloat(this.style.width) || 0;
      const x = (panelSize.w - d) / 2;
      const y = (panelSize.h - d) / 2;
      return { x, y, left: x, top: y, width: d, height: d, right: x + d, bottom: y + d, toJSON() {} };
    }
    return {
      x: 0, y: 0, left: 0, top: 0,
      width: panelSize.w, height: panelSize.h,
      right: panelSize.w, bottom: panelSize.h, toJSON() {},
    };
  };

  delete require.cache[require.resolve('../dist/extension.js')];
  let init;
  require('../dist/extension.js').activate({
    registerPanel: (p) => { if (p.name === 'joystick-teleop') init = p.initPanel; },
  });
  assert.ok(init, 'panel registered as joystick-teleop');

  const calls = { advertised: [], unadvertised: [], published: [], saved: [], tree: undefined };
  const context = {
    panelElement: document.querySelector('#panel'),
    initialState: undefined,
    watch() {},
    subscribe() {},
    saveState(state) { calls.saved.push(state); },
    updatePanelSettingsEditor(tree) { calls.tree = tree; },
    advertise(topic, schemaName) { calls.advertised.push({ topic, schemaName }); },
    unadvertise(topic) { calls.unadvertised.push(topic); },
    publish(topic, message) { calls.published.push({ topic, message }); },
  };
  const cleanup = init(context);
  const base = () => context.panelElement.querySelector('[role="application"]');
  const knob = () => base().lastElementChild;

  function pointer(type, clientX, clientY) {
    const ev = new window.MouseEvent(type, { bubbles: true, clientX, clientY });
    Object.defineProperty(ev, 'pointerId', { value: 7 });
    base().dispatchEvent(ev);
  }
  async function dragTo(fracX, fracY, holdMs) {
    const d = parseFloat(base().style.width);
    const travel = (d - Math.round(d * 0.44)) / 2;
    const cx = panelSize.w / 2;
    const cy = panelSize.h / 2;
    calls.published.length = 0;
    pointer('pointerdown', cx, cy);
    pointer('pointermove', cx + fracX * travel, cy + fracY * travel);
    await sleep(holdMs);
    return {
      during: calls.published.slice(),
      async release() {
        pointer('pointerup', cx + fracX * travel, cy + fracY * travel);
        await sleep(30);
      },
    };
  }
  function applySetting(path, value) {
    const field = calls.tree.nodes[path[0]].fields[path[1]];
    calls.tree.actionHandler({ action: 'update', payload: { path, input: field.input, value } });
  }

  return {
    calls, context, base, knob, dragTo, applySetting, window,
    async resize(w, h) {
      panelSize = { w, h };
      for (const ro of resizeCallbacks) ro.fire();
      // Poll instead of a fixed sleep: under parallel test load React's
      // async render can take longer than a short timeout.
      const expected = `${Math.max(96, Math.floor(Math.min(w, h - 28)))}px`;
      for (let i = 0; i < 100 && (!base() || base().style.width !== expected); i++) {
        await sleep(20);
      }
    },
    async close() { cleanup(); window.close(); },
  };
}

const near = (a, b, tol = 0.08) => Math.abs(a - b) <= tol;
let p;

test.before(async () => {
  p = makePanel();
  for (let i = 0; i < 100 && (!p.base() || p.base().style.width !== '332px'); i++) {
    await sleep(20);
  }
  assert.ok(p.base(), 'panel rendered');
  assert.equal(p.base().style.width, '332px', 'panel sized itself on mount');
});
test.after(async () => { if (p) await p.close(); });

test('1. settings tree covers the built-in Teleop settings and the joystick extras', () => {
  const nodes = p.calls.tree.nodes;
  const g = nodes.general.fields;
  assert.equal(g.topic.input, 'string');
  assert.equal(g.topic.value, '/cmd_vel', 'topic configurable');
  assert.deepEqual(g.schemaName.options.map((o) => o.value),
    ['geometry_msgs/msg/Twist', 'geometry_msgs/Twist'], 'both Twist schemas');
  assert.equal(g.publishRate.value, 20, 'publish rate');
  assert.equal(g.stopOnRelease.value, true, 'stop on release');
  assert.ok(g.deadzone, 'deadzone');
  for (const axis of ['xAxis', 'yAxis']) {
    const f = nodes[axis].fields;
    assert.deepEqual(f.field.options.map((o) => o.value),
      ['none', 'linear-x', 'linear-y', 'linear-z', 'angular-x', 'angular-y', 'angular-z'],
      `${axis} field choices like the built-in panel's button fields`);
    assert.ok(f.maxPositive && f.maxNegative, `${axis} has a max for each direction`);
    assert.deepEqual(f.mode.options.map((o) => o.value), ['positional', 'radial'],
      `${axis} offers positional and radial control`);
    assert.equal(f.invert.input, 'boolean', `${axis} invert`);
  }
  assert.equal(nodes.yAxis.fields.field.value, 'linear-x');
  assert.equal(nodes.yAxis.fields.maxPositive.value, 1.2);
  assert.equal(nodes.xAxis.fields.field.value, 'angular-z');
});

test('2. stick is centered and sized from the smaller panel dimension', async () => {
  const root = p.context.panelElement.firstElementChild;
  assert.equal(root.style.display, 'flex');
  assert.equal(root.style.alignItems, 'center');
  assert.equal(root.style.justifyContent, 'center');
  // 520x360 panel: diameter = min(520, 360-28) = 332
  assert.equal(p.base().style.width, '332px');
  assert.equal(p.base().style.height, '332px');
  assert.equal(p.base().style.borderRadius, '50%');
  await p.resize(260, 520);
  // 260x520 panel: width is now smaller -> diameter = min(260, 520-28) = 260
  assert.equal(p.base().style.width, '260px');
  await p.resize(520, 360);
  assert.equal(p.base().style.width, '332px');
});

test('3. panel advertises the configured topic/schema on mount', () => {
  assert.deepEqual(p.calls.advertised[0], { topic: '/cmd_vel', schemaName: 'geometry_msgs/msg/Twist' });
});

test('4. dragging right publishes analog Twist at the publish rate; release zeroes', async () => {
  const d = await p.dragTo(1, 0, 230);
  assert.ok(d.during.length >= 3, `expected several publishes at 20 Hz, got ${d.during.length}`);
  const last = d.during[d.during.length - 1];
  assert.equal(last.topic, '/cmd_vel');
  assert.ok(near(last.message.angular.z, -1.0), `full right angular.z = ${last.message.angular.z}`);
  assert.ok(near(last.message.linear.x, 0), `full right linear.x = ${last.message.linear.x}`);
  assert.ok(p.knob().style.transform.includes('translate(93.0px, 0.0px)'),
    `knob displaced while dragging: ${p.knob().style.transform}`);
  await d.release();
  const after = p.calls.published[p.calls.published.length - 1];
  assert.equal(after.message.linear.x, 0, 'zero Twist on release (linear)');
  assert.equal(after.message.angular.z, 0, 'zero Twist on release (angular)');
  assert.ok(p.knob().style.transform.includes('translate(0.0px, 0.0px)'),
    `knob sprang back to center: ${p.knob().style.transform}`);
  assert.ok(p.knob().style.transition.includes('0.18s'), 'spring-back is animated, like the web sim');
});

test('5. dragging up publishes +Y max; half deflection is proportional', async () => {
  let d = await p.dragTo(0, -1, 200);
  let last = d.during[d.during.length - 1];
  assert.ok(near(last.message.linear.x, 1.2), `full up linear.x = ${last.message.linear.x}`);
  await d.release();
  d = await p.dragTo(0, -0.5, 200);
  last = d.during[d.during.length - 1];
  assert.ok(last.message.linear.x > 0.4 && last.message.linear.x < 0.75,
    `half up linear.x = ${last.message.linear.x} (analog, ~0.568 expected)`);
  await d.release();
});

test('6. settings take effect: new topic, new max, radial mode', async () => {
  p.applySetting(['general', 'topic'], '/policy/cmd_vel');
  await sleep(60);
  assert.ok(p.calls.advertised.some((a) => a.topic === '/policy/cmd_vel'),
    'topic change re-advertised');
  let d = await p.dragTo(0, -1, 180);
  assert.ok(d.during.length > 0 && d.during.every((m) => m.topic === '/policy/cmd_vel'),
    'publishes go to the new topic');
  await d.release();

  p.applySetting(['yAxis', 'maxPositive'], 1.6);
  await sleep(40);
  d = await p.dragTo(0, -1, 180);
  let last = d.during[d.during.length - 1];
  assert.ok(near(last.message.linear.x, 1.6), `full up now = ${last.message.linear.x}`);
  await d.release();

  // diagonal: positional baseline, then radial Y must exceed it, X unchanged
  d = await p.dragTo(0.35, -0.35, 180);
  const pos = d.during[d.during.length - 1];
  await d.release();
  p.applySetting(['yAxis', 'mode'], 'radial');
  await sleep(40);
  d = await p.dragTo(0.35, -0.35, 180);
  const rad = d.during[d.during.length - 1];
  await d.release();
  assert.ok(rad.message.linear.x > pos.message.linear.x + 0.1,
    `radial diag ${rad.message.linear.x} > positional diag ${pos.message.linear.x}`);
  assert.ok(near(rad.message.angular.z, pos.message.angular.z, 0.05),
    'X axis (still positional) unchanged by the Y mode change');
});

test('7. settings persist through saveState for reuse across layouts', () => {
  const saved = p.calls.saved[p.calls.saved.length - 1];
  assert.equal(saved.topic, '/policy/cmd_vel');
  assert.equal(saved.yAxis.maxPositive, 1.6);
  assert.equal(saved.yAxis.mode, 'radial');
  assert.equal(saved.xAxis.field, 'angular-z');
});
