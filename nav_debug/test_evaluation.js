'use strict';
// node --test nav_debug/test_evaluation.js；不依赖浏览器或 ROS。
const assert = require('node:assert/strict');
const test = require('node:test');
const fs = require('node:fs');
const vm = require('node:vm');
const zlib = require('node:zlib');
const load = (file, name) => vm.runInNewContext(fs.readFileSync(`${__dirname}/web/${file}.js`, 'utf8') + `\n${name}`);
const evaluate = load('evaluation', 'evaluateReplay');
const samples = (fn, n = 41) => Array.from({ length: n }, (_, i) => [50 * i, ...fn(i)]);

test('空包不评分；所有内置回放独立计算五张三指标卡', () => {
  assert.ok(evaluate({}).every((m) => m.score === null));
  for (const [, , , , raw] of load('examples', 'EXAMPLES')) {
    const cards = evaluate(JSON.parse(zlib.gunzipSync(Buffer.from(raw, 'base64'))));
    assert.equal(cards.length, 5);
    for (const card of cards) {
      assert.equal(card.metrics.length, 3);
      if (card.count < 2) assert.equal(card.score, null);
      else assert.ok(Number.isFinite(card.score) && card.score >= 0 && card.score <= 100);
    }
  }
});

test('仿真按同一坐标系和时间比较，实车、异系、长断流不伪造真值', () => {
  const odom = samples((i) => [i * 0.051 + 1, 0, 0, 'map']);
  const truth = samples((i) => [i * 0.05, 0, 0, 'map']);
  const front = (data) => evaluate({ mode: 'sim', truth, odom, ...data })[0];
  assert.ok(Math.abs(front({}).metrics[0].value - 2) < 1e-6);
  assert.ok(Math.abs(front({}).metrics[1].value - 4) < 1e-6);
  assert.match(front({ mode: 'real' }).scope, /稳定性/);
  assert.match(front({ odom: samples(() => [0, 0, 0, 'odom']) }).scope, /稳定性/);
  assert.equal(front({ truth: [truth[0], truth.at(-1)] }).metrics[1].score, null);
});

test('后端只对同一里程计切换 TF；持续 LOST 不重复计数', () => {
  const data = {
    mode: 'sim', odom: samples(() => [0, 0, 0, 'odom']), truth: samples(() => [1, 0, 0, 'map']),
    correction: samples((i) => [i ? 1 : 0, 0, 0, 'map']),
    loc: samples((i) => [i < 4 || i === 8 ? 'LOST' : 'NORMAL']),
  };
  const [global, gain, lost] = evaluate(data)[1].metrics;
  assert.ok(Math.abs(global.value - 100 / Math.sqrt(41)) < 1e-6);
  assert.ok(Math.abs(gain.value - 4000 / 41) < 1e-6);
  assert.equal(lost.value, 2);
  assert.equal(lost.issues[1][0], 400);
  assert.match(evaluate({ ...data, staticTF: true })[1].scope, /稳定性/);
});

test('检查路径段中间的占用格；未知区域、异系地图不算净空', () => {
  const grid = { frame: 'map', res: 0.1, w: 10, h: 10, a: [0, 0, 0], values: new Uint8Array(100) };
  const data = { grid: [[0, grid]], plan: [[80, [[0.05, 0.55], [0.95, 0.55]], 'map']], goal: [[0, 0.95, 0.55]] };
  grid.values[55] = 100;
  const [ratio, clearance, delay] = evaluate(data)[2].metrics;
  assert.equal(ratio.value, 1);
  assert.equal(clearance.value, 0);
  assert.equal(delay.value, 80);
  grid.values[55] = 255;
  assert.equal(evaluate(data)[2].metrics[1].value, null);
  grid.frame = 'odom';
  assert.equal(evaluate(data)[2].metrics[1].value, null);
});

test('诊断占位不算样本，连续异常只列峰值，真值速度不参与实车评分', () => {
  const data = {
    mode: 'real', chassis: samples(() => [1, 0]), feedback: samples(() => [0.8, 0]), truthVel: samples(() => [1, 0]),
    mpc: samples((i) => [{ external_validation_result: i < 2 ? 'stale' : 'accepted', cross_track_error: '0', planning_time_ms: i < 2 ? '0' : '5' }]),
  };
  const cards = evaluate(data);
  assert.equal(cards[3].metrics[1].issues.length, 1);
  assert.equal(cards[3].metrics[2].points.length, 39);
  assert.equal(cards[4].metrics[0].score, null);
  assert.ok(Math.abs(cards[4].metrics[1].value - 0.2) < 1e-6);
  assert.equal(cards[4].score, null);
});
