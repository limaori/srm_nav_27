'use strict';
// node --test nav_debug/test_clearance.js
const assert = require('node:assert/strict');
const test = require('node:test');
const fs = require('node:fs');
const vm = require('node:vm');
const source = fs.readFileSync(`${__dirname}/web/tools.js`, 'utf8');
const context = vm.createContext({d: {}, fmt: (n, p = 2) => Number.isFinite(n) ? n.toFixed(p) : '—'});
vm.runInContext(source.slice(source.indexOf('function gapClearanceRow()'), source.indexOf('function moduleRows()')), context);
const row = gap => {
  context.d = {live: true, gapClearance: gap};
  return vm.runInContext('gapClearanceRow()', context);
};

test('按当前栈参数显示宽度并注明配置估算', () => {
  const current = row({status: 'ok', width_m: 0.8, age_ms: 1000, bottleneck: '全局代价地图'});
  assert.equal(current[1], '0.800 m');
  assert.match(current[3], /配置估算/);
  assert.equal(row({status: 'ok', width_m: 0.85})[1], '0.850 m');
});

test('缺失、无效和过期参数不显示可通过宽度', () => {
  assert.equal(row(null)[1], '待确认');
  assert.equal(row({status: 'unavailable', width_m: null})[1], '待确认');
  assert.equal(row({status: 'ok', width_m: null})[1], '待确认');
  assert.equal(row({status: 'ok', width_m: 0.8, age_ms: 10001})[1], '已过期');
  assert.equal(row({status: 'stale', width_m: 0.8})[1], '已过期');
});

test('点击宽度项显示分项公式，诊断文本安全转义', () => {
  const elements = {
    detail: {open: false, dataset: {}, showModal() {this.open = true;}},
    detailBody: {}, detailTitle: {},
  };
  const escape = text => String(text ?? '').replaceAll('&', '&amp;').replaceAll('<', '&lt;').replaceAll('>', '&gt;');
  const ctx = vm.createContext({
    d: {gapClearance: {status: 'ok', width_m: 0.8, namespace: '/red_standard_robot1', age_ms: 1000,
      components: [{label: '全局代价地图', width_m: 0.8, source: 'global_costmap/global_costmap', formula: '2 × 0.4'}],
      errors: ['<script>bad</script>'], scope: '普通圆形足迹的直缝配置估算。'}},
    rows: [['最窄缝宽', '0.800 m', 'info', '配置估算', 'gapClearance', '', 'minco']],
    $: id => elements[id], pause() {}, sample() {}, esc: escape,
    fmt: (n, p = 2) => n.toFixed(p),
  });
  vm.runInContext(source.slice(0, source.indexOf('const table =')), ctx);
  vm.runInContext(source.slice(source.indexOf('function openDetail('), source.indexOf('function save(')), ctx);
  vm.runInContext('openDetail(0)', ctx);
  assert.equal(elements.detail.open, true);
  assert.match(elements.detailBody.innerHTML, /2 × 0.4/);
  assert.match(elements.detailBody.innerHTML, /global_costmap\/global_costmap/);
  assert.match(elements.detailBody.innerHTML, /&lt;script&gt;/);
  assert.doesNotMatch(elements.detailBody.innerHTML, /<script>/);
});
