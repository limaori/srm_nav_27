'use strict';
const assert = require('node:assert/strict');
const fs = require('node:fs');
const test = require('node:test');
const vm = require('node:vm');

function load(file) {
  return fs.readFileSync(__dirname + '/web/' + file + '.js', 'utf8');
}

function desk() {
  const ctx = vm.createContext({mode: 'sim', t: 0, norm: () => 0, fmt: String, TextDecoder});
  const app = load('app'), tools = load('tools'), decision = load('decision');
  vm.runInContext(decision.slice(0, decision.indexOf('(() =>')), ctx);
  vm.runInContext(app.slice(app.indexOf('function lastIndex('), app.indexOf('async function unzip(')), ctx);
  vm.runInContext(app.slice(app.indexOf('function lengthOf('), app.indexOf('function pause(')), ctx);
  vm.runInContext(app.slice(app.indexOf('function normalizeDebugRecording('), app.indexOf('function liveEmptyData(')), ctx);
  vm.runInContext(tools.slice(tools.indexOf('function passageLane('), tools.indexOf('function openDetail(')), ctx);
  ctx.d = {mode: 'sim', truth: [], nav: [[0, 2]], events: [], format: '调试台录制'};
  ctx.row = ms => {
    ctx.t = ms;
    return ctx.moduleRows().find(r => r[4] === 'passage');
  };
  return ctx;
}

test('梁下保护、通道零、断流和任务结束后的空闲分开显示', () => {
  const {d, row} = desk();
  const idle = {phase: 0, lane_index: -1, committed: false, under_beam: false, lower_gimbal_requested: false};
  d.passage = [[10, {...idle, phase: 3, lane_index: 0, direction: -1, under_beam: true}],
    [800, {...idle, under_beam: true}], [1500, idle]];
  d.nav.push([750, 4]);
  assert.equal(row(0)[1], '等待');
  assert.equal(row(610)[1], '穿越');
  assert.match(row(610)[3], /通道 1 · 反向 · 梁下/);
  assert.equal(row(611)[1], '陈旧');
  assert.equal(row(800)[1], '梁下保护');
  assert.equal(row(1401)[1], '陈旧');
  assert.equal(row(2101)[1], '空闲');
  assert.match(row(2101)[3], /末帧/);
});

test('只有缺少独立采集字段的旧录制才回退到决策转述', () => {
  const ctx = desk();
  const data = {kind: 'srm27_nav_debug_recording', version: 1, mode: 'sim',
    decision: [[10, {tree: 'rmul_2027', route: 'bypass', passage_phase: 2, passage_lane: 0}]]};
  ctx.d = ctx.normalizeDebugRecording({...data});
  assert.equal(ctx.row(10)[1], '对齐');
  assert.match(ctx.row(10)[3], /决策转述/);
  ctx.d = ctx.normalizeDebugRecording({...data, passage: []});
  assert.equal(ctx.row(10)[1], '全程绕行');
  assert.equal(ctx.row(1511)[1], '未录制');
  ctx.d.decision[0][1].route = 'passage';
  assert.equal(ctx.row(10)[1], '未录制');
});

test('回放事件跳转与毫秒游标的末帧一致，保留原始帧', () => {
  const ctx = desk();
  ctx.d.passage = [[10, {phase: 4}], [20, {phase: 0}], [20, {phase: 5}], [40, {phase: 0}]];
  ctx.d.events = [[20, '过洞阶段', '空闲'], [20, '备注', '保留'], [20, '过洞阶段', '受阻']];
  ctx.prepare(ctx.d);
  assert.equal(ctx.d.passage.length, 4);
  assert.ok(ctx.d.events.some(e => e[1] === '备注'));
  const events = ctx.d.events.filter(e => e[1] === '过洞阶段');
  assert.deepEqual(events.map(e => e[2]), ['退回', '受阻', '空闲']);
  for (const [ms, , label] of events) assert.equal(ctx.row(ms)[1], label);
});

test('动态避障回放兼容历史影子包并显示当前预测状态', () => {
  const ctx = desk();
  const get = ms => {
    ctx.t = ms;
    return ctx.moduleRows().find(r => r[4] === 'avoidance');
  };
  assert.equal(get(0), undefined);
  ctx.d.avoidance = [[20, {mode: 'shadow', reason: 'yield', output: 1.8, proposed: .9}],
                     [800, {mode: 'predictive', reason: 'passage', output: 1}]];
  assert.equal(get(0)[1], '等待');
  assert.equal(get(20)[1], '影子 · 错峰');
  assert.match(get(20)[3], /输出 1.8 m\/s · 候选 0.9/);
  assert.equal(get(621)[1], '陈旧');
  assert.equal(get(800)[1], '过洞接管');
  assert.equal(get(800)[0], '动态避障');
  ctx.d.avoidance.push([900, {mode: 'predictive', minco_avoidance: true, reason: 'yield', output: .6}]);
  assert.equal(get(900)[0], 'MINCO 避障保护');
  assert.equal(get(900)[1], '错峰');
});

test('ROS 2 SQLite 小端 CDR 读取有符号方向、对齐填充和执行器字段', async () => {
  const ctx = desk();
  vm.runInContext(load('bag'), ctx);
  const wasm = vm.runInNewContext(load('vendor/wasm') + '\nsqliteWasm');
  const SQL = await require('./web/vendor/sql-wasm.js')({wasmBinary: Buffer.from(wasm, 'base64')});
  const db = new SQL.Database();
  db.run('CREATE TABLE topics (id INTEGER, name TEXT, type TEXT)');
  db.run("INSERT INTO topics VALUES (1, '/robot/passage/state', 'srm27_minco_interfaces/msg/PassageState')");
  db.run('CREATE TABLE messages (id INTEGER, topic_id INTEGER, timestamp INTEGER, data BLOB)');
  // rclpy.serialization.serialize_message(PassageState(...))，保留非零 CDR 对齐字节。
  const cdr = Buffer.from('000100000e000000530300000300000000000000ff733a3a6d73673a000000000000f83f000000000000c03f0101010007000000', 'hex');
  db.run('INSERT INTO messages VALUES (1, 1, 1000000, ?)', [cdr]);
  db.run('INSERT INTO messages VALUES (2, 1, 2000000, ?)', [cdr.subarray(0, 32)]);
  db.run("INSERT INTO topics VALUES (2, '/robot/avoidance/status', 'std_msgs/msg/String')");
  const payload = Buffer.from(JSON.stringify({mode: 'predictive', reason: 'follow', ttc: null, output: .8}) + '\0');
  const prefix = Buffer.alloc(8);
  prefix[1] = 1;
  prefix.writeUInt32LE(payload.length, 4);
  db.run('INSERT INTO messages VALUES (3, 2, 3000000, ?)', [Buffer.concat([prefix, payload])]);
  const bytes = db.export();
  db.close();
  ctx.d = ctx.prepare(ctx.readBag(SQL, bytes, 'state.db3', 'sim'));
  assert.equal(ctx.d.skipped, 1);
  assert.equal(ctx.d.avoidance[0][1].output, .8);
  assert.equal(ctx.d.avoidance[0][1].ttc, null);
  assert.equal(ctx.d.passage.length, 1);
  assert.deepEqual({...ctx.d.passage[0][1]}, {phase: 3, lane_index: 0, direction: -1, target_yaw: 1.5,
    distance_to_entry: .125, committed: true, under_beam: true, lower_gimbal_requested: true,
    chassis_ready: false, blocked_lane: 7});
  assert.equal(ctx.d.events[0][2], '穿越');
  assert.equal(ctx.row(0)[1], '穿越');
});
