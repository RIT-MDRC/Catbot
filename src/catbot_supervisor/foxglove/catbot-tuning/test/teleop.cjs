'use strict';
/* Pure stick -> Twist mapping checks for src/teleop.ts.
   Compiles the single TS module with the repo's typescript and exercises it
   directly: center/full/half deflection, deadzone, per-direction maxima,
   invert, positional vs radial, and persisted-config merging. */
const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const ts = require('typescript');

const outDir = fs.mkdtempSync(path.join(os.tmpdir(), 'teleop-test-'));
const source = fs.readFileSync(path.join(__dirname, '..', 'src', 'teleop.ts'), 'utf8');
const { outputText } = ts.transpileModule(source, {
  compilerOptions: { module: ts.ModuleKind.CommonJS, target: ts.ScriptTarget.ES2020 },
});
const modPath = path.join(outDir, 'teleop.js');
fs.writeFileSync(modPath, outputText);
const { computeTwist, DEFAULT_CONFIG, withDefaults } = require(modPath);

const near = (a, b, msg) => assert.ok(Math.abs(a - b) < 1e-6, `${msg}: ${a} != ${b}`);
const clone = () => JSON.parse(JSON.stringify(DEFAULT_CONFIG));

test('center publishes an all-zero Twist', () => {
  const t = computeTwist(DEFAULT_CONFIG, 0, 0);
  near(t.linear.x, 0, 'vx');
  near(t.angular.z, 0, 'yaw');
});

test('full up = +Y max on linear-x, full down = -Y max', () => {
  near(computeTwist(DEFAULT_CONFIG, 0, 1).linear.x, 1.2, 'full up');
  near(computeTwist(DEFAULT_CONFIG, 0, -1).linear.x, -1.2, 'full down');
});

test('full right = -X max on angular-z (inverted by default), full left = +X max', () => {
  near(computeTwist(DEFAULT_CONFIG, 1, 0).angular.z, -1.0, 'full right');
  near(computeTwist(DEFAULT_CONFIG, -1, 0).angular.z, 1.0, 'full left');
});

test('half deflection is analog and deadzone-rescaled', () => {
  // (0.5 - 0.05) / (1 - 0.05) = 0.4737 of travel -> x 1.2 max
  near(computeTwist(DEFAULT_CONFIG, 0, 0.5).linear.x, 0.473684 * 1.2, 'half up');
});

test('inside the deadzone the output is zero', () => {
  const t = computeTwist(DEFAULT_CONFIG, 0.03, 0.03);
  near(t.linear.x, 0, 'vx');
  near(t.angular.z, 0, 'yaw');
});

test('positional diagonal gives each axis its own component (0.707 x max at full diagonal)', () => {
  const t = computeTwist(DEFAULT_CONFIG, Math.SQRT1_2, Math.SQRT1_2);
  near(t.linear.x, Math.SQRT1_2 * 1.2, 'diag vx');
});

test('radial mode scales an axis by total deflection, exceeding positional on a diagonal', () => {
  const cfg = clone();
  cfg.yAxis.mode = 'radial';
  const diag = { x: 0.35, y: 0.35 }; // r = 0.495
  const positional = computeTwist(DEFAULT_CONFIG, diag.x, diag.y);
  const radial = computeTwist(cfg, diag.x, diag.y);
  assert.ok(radial.linear.x > positional.linear.x, `${radial.linear.x} > ${positional.linear.x}`);
  near(radial.linear.x, ((Math.hypot(0.35, 0.35) - 0.05) / 0.95) * 1.2, 'radial value');
  // X stays positional in both, so yaw is unchanged.
  near(radial.angular.z, positional.angular.z, 'yaw unchanged');
});

test('per-direction maxima are independent (slower reverse)', () => {
  const cfg = clone();
  cfg.yAxis.maxNegative = 0.5;
  near(computeTwist(cfg, 0, -1).linear.x, -0.5, 'asymmetric back');
  near(computeTwist(cfg, 0, 1).linear.x, 1.2, 'forward unchanged');
});

test('axes can be remapped to any Twist field', () => {
  const cfg = clone();
  cfg.yAxis.field = 'linear-y';
  cfg.xAxis.field = 'linear-x';
  cfg.xAxis.invert = false;
  near(computeTwist(cfg, 0, 1).linear.y, 1.2, 'Y axis now drives linear-y');
  near(computeTwist(cfg, 1, 0).linear.x, 1.0, 'X axis now drives linear-x at its own max');
});

test('withDefaults merges a partial persisted config over the defaults', () => {
  const merged = withDefaults({ topic: '/policy/cmd_vel', yAxis: { maxPositive: 1.6 } });
  assert.equal(merged.topic, '/policy/cmd_vel');
  near(merged.yAxis.maxPositive, 1.6, 'merged max');
  assert.equal(merged.xAxis.field, 'angular-z');
  assert.equal(withDefaults(undefined).topic, '/cmd_vel');
});
