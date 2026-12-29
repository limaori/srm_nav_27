'use strict';
const assert = require('node:assert/strict');
const fs = require('node:fs');
const test = require('node:test');
const vm = require('node:vm');

function dashboard() {
  const source = fs.readFileSync(__dirname + '/web/tools.js', 'utf8');
  const panel = {};
  const ctx = vm.createContext({mode: 'sim', d: {}, esc: String, deg: Number,
    fmt: (n, p) => Number.isFinite(n) ? n.toFixed(p) : '—',
    $: () => panel, liveHealth: () => ({}), fresh: () => null, signals: {}, panel,
    csv: (name, header, rows) => { ctx.exported = {header, rows}; }});
  vm.runInContext(source.slice(source.indexOf('function seriesRows('), source.indexOf('function plot(')), ctx);
  vm.runInContext(source.slice(source.indexOf('function liveMetrics('), source.indexOf('const planningStages')), ctx);
  return ctx;
}

test('整机资源展示温度与仿真倍速，实车隐藏倍速，缺失温度留空', () => {
  const ctx = dashboard();
  ctx.d.host = [70, 82, 12.3, 15, 74.5, .414];
  ctx.liveMetrics();
  assert.match(ctx.panel.innerHTML, /CPU 温度 <b>74.5<\/b> °C/);
  assert.match(ctx.panel.innerHTML, /仿真倍速 0.41×/);
  ctx.mode = 'real';
  for (const host of [null, [42, 56, 8, 15], [42, 56, 8, 15, null, null]]) {
    ctx.d.host = host;
    ctx.liveMetrics();
    assert.match(ctx.panel.innerHTML, /CPU 温度 <b>—<\/b>/);
    assert.doesNotMatch(ctx.panel.innerHTML, /仿真倍速|NaN|undefined °C/);
  }
});

test('资源曲线与 CSV 兼容旧录制，温度和仿真倍速独立缺测', () => {
  const ctx = dashboard();
  ctx.d.resources = [[0, 23, 74, 11.1, 15]];
  const waves = ctx.resourceWaves();
  assert.equal(waves.filter(ctx.hasWaveData).length, 2);
  ctx.d.resources.push([1000, 24, 74, 11.1, 15, 62.5, null]);
  assert.equal(waves.filter(ctx.hasWaveData).length, 3);
  ctx.d.resources.push([2000, 26, 74, 11.1, 15, null, .42]);
  assert.equal(waves.filter(ctx.hasWaveData).length, 4);
  assert.equal(ctx.series(...waves[2].traces[0]).points[0][1], 62.5);
  assert.equal(ctx.series(...waves[3].traces[0]).points[0][1], .42);
  ctx.exportResources(ctx.d.resources);
  const {header, rows} = ctx.exported;
  assert.equal(header[5], 'cpu_temperature_C');
  assert.ok(rows.every(r => r.length === header.length));
  assert.equal(rows[0][5], null);
  assert.equal(rows[1][5], 62.5);
  assert.equal(rows[2][6], .42);
});

test('进程表按 CPU 排序，保留缺测值、复用 PID 的身份和采样间隔', () => {
  const ctx = dashboard();
  ctx.note = String;
  ctx.table = (head, rows) => JSON.stringify(rows);
  const first = [1000, [[20, 11, 'node', null, 22, 1, null, null],
    [21, 10, 'Gazebo', 152, 310, 8, 25, 9]], 1001.5, 2.25];
  const next = [2000, [[20, 30, 'node', null, 23, 1, null, null]], 999, 3];
  const original = JSON.stringify(first);
  assert.equal(ctx.processRows(first)[0][2], 'Gazebo');
  assert.match(ctx.processTable(first, 1200), /Gazebo.*152.0.*node.*—/);
  assert.match(ctx.processTable(first, 4200), /没有近期/);
  assert.equal(JSON.stringify(first), original);
  assert.equal(ctx.processRows(null).length, 0);
  ctx.exportProcesses([first, next]);
  const {header, rows} = ctx.exported;
  assert.equal(rows.length, 3);
  assert.ok(rows.every(r => r.length === header.length));
  assert.equal(rows[0][1], 1001.5);
  assert.equal(rows[0][6], 152);
  assert.equal(rows[1][6], null);
  assert.deepEqual([...rows].filter(r => r[3] === 20).map(r => r[4]), [11, 30]);
});
