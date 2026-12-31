'use strict';
// Exercise the production renderer against the same cursor contract as app.js.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const test = require('node:test');
const vm = require('node:vm');

function desk() {
  const nodes = {};
  function $(id) {
    return nodes[id] ??= {
      style: {}, textContent: '', classList: { toggle() {} },
      setAttribute(k, v) {this[k] = v;}, removeAttribute(k) {delete this[k];},
    };
  }
  $('dcDamage').elements = [$('dcOne')];
  const state = {
    tree: 'rmul_2027', route: 'bypass', mode: 'control', game_progress: 4, robot_id: 7,
    status_valid: true, hp: 120, max_hp: 400, spin_mode: 'ARRIVED_FAST', wz: 8,
    states: '120', goal: [5.6, 4.3], finished: true, arrived: true, motion_permit: true,
  };
  const data = {
    mode: 'sim', events: [], frame: 'map', ulSession: 'match1',
    simIdentity: [[1000, {current_hp: 120, maximum_hp: 400, robot_id: 7}]],
    decision: [[1000, state]], truth: [[1000, 5.6, 4.3], [1200, 5.2, 4.1]],
    truthVel: [[1000, 0, 0, .4, null, 'gimbal_yaw']], gimbalRate: [[1000, -7.6]],
    decisionTree: [[900, {id: state.tree, nodes: [[-1, 'Sequence', '比赛'],
      [0, 'Action', '转速'], [0, 'Action', '返家']]}]],
  };
  const lastIndex = (rows, ms) => rows?.findLastIndex(row => row[0] <= ms) ?? -1;
  const ctx = vm.createContext({
    $, all: () => [], d: data, t: 1000, page: 'decision', view: 'replay', window: {},
    active: {serverId: 'record1'}, launchApi: {status: {state: 'running', ul_session: 'match1'}},
    liveState: {active: true}, lastIndex, URLSearchParams, esc: x => String(x ?? '—'),
    fmt: (n, p = 2) => Number.isFinite(n) ? n.toFixed(p) : '—',
    sample(k) {return data[k]?.[lastIndex(data[k], ctx.t)];},
    pathAt() {return [[1, 1], [5.6, 4.3]];},
  });
  vm.runInContext(fs.readFileSync(__dirname + '/web/decision.js', 'utf8'), ctx);
  return {ctx, $, data, state, render: ctx.window.renderDecision};
}

test('决策回放只读，游标使用当时的车位、反馈和行为树', () => {
  const {$, render} = desk();
  $('dcActive').checked = true;
  render();
  assert.equal($('dcOne').disabled, true);
  assert.match($('dcStats').innerHTML, /中央驻守/);
  assert.match($('dcStats').innerHTML, /8\.00<\/b><small>云台对地/);
  assert.equal($('dcTrail').points, '5.60,4.30');
  assert.equal($('dcLink').href, '?decision=record1&ms=1000');
  assert.match($('dcNodes').innerHTML, /转速/);
  assert.doesNotMatch($('dcNodes').innerHTML, /返家/);
  $('dcActive').checked = false;
  render();
  assert.match($('dcNodes').innerHTML, /返家/);
  $('dcNodes').onclick({target: {closest: () => ({dataset: {node: '0'}})}});
  assert.doesNotMatch($('dcNodes').innerHTML, /转速|返家/);
});

test('防御回放分别显示原因、平移许可、扫头和实际出口', () => {
  const {$, data, state, render} = desk();
  Object.assign(state, {spin_mode: 'DEFENSE', defense_reason: 'localization',
    motion_permit: false, localization_ready: false, inputs_ready: true});
  data.loc = [[950, 'LOST', 'false']];
  data.sim = [[950, 0, 0, 7.8]];
  data.gimbalCommand = [[950, -Math.PI * 5 / 6]];
  data.mpc = [[950, {command_owner: 'stop', recovery_enter_count: '2', recovery_trigger: 'no_escape_direction'}]];
  data.planner = [[950, {planning_result: 'no_path'}]];
  render();
  assert.match($('dcStats').innerHTML, /防御自转.*定位不可信/);
  assert.match($('dcFacts').innerHTML, /平移许可.*是 \/ 否.*LOST.*0.00 m\/s · 7.80 rad\/s.*-150.0/);
  assert.match($('dcFacts').innerHTML, /no_path.*MPC 脱困次数<\/dt><dd>2/);
  assert.match($('dcFacts').innerHTML, /无安全方向/);
  state.defense_reason = 'recovery';
  render();
  assert.match($('dcStats').innerHTML, /防御自转.*正在脱困/);
});

test('混合路线按游标显示本程方向和实际选路，兼容旧录制', () => {
  const {ctx, $, data, state, render} = desk();
  Object.assign(state, {route: 'passage', sortie: 1, active_route: 'bypass', bypass_sector: 1});
  data.decision.push(
    [1200, {...state, mode: 'recover', spin_mode: 'MOVING_SLOW', returning: true}],
    [1500, {...state, sortie: 2, active_route: 'passage'}],
    [1800, {...state, sortie: 2, mode: 'recover', returning: true, spin_mode: 'MOVING_SLOW',
      active_route: 'bypass', bypass_sector: 3}],
  );
  render();
  assert.match($('dcFacts').innerHTML, /第 1 次出家 · 绕行/);
  assert.match($('dcFacts').innerHTML, /绕行位置/);
  ctx.t = 1200;
  render();
  assert.match($('dcFacts').innerHTML, /第 1 次回家 · 绕行/);
  ctx.t = 1500;
  render();
  assert.match($('dcFacts').innerHTML, /第 2 次出家 · 己方洞/);
  assert.doesNotMatch($('dcFacts').innerHTML, /绕行位置/);
  ctx.t = 1800;
  render();
  assert.match($('dcFacts').innerHTML, /第 2 次回家 · 绕行/);
  assert.match($('dcFacts').innerHTML, /中央侧/);
  assert.equal($('dcRoute').value, 'passage');
  ctx.t = 1000;
  delete state.active_route;
  delete state.sortie;
  render();
  assert.match($('dcStats').innerHTML, /己方洞往返/);
  assert.doesNotMatch($('dcFacts').innerHTML, /本程路线/);
});

test('只有新鲜、匹配且存活的仿真裁判会话才可扣血', () => {
  const {ctx, $, data, state, render} = desk();
  data.live = true;
  ctx.view = 'live';
  render();
  assert.equal($('dcOne').disabled, false);
  ctx.t = 2600;
  render();
  assert.equal($('dcOne').disabled, true);
  ctx.t = 1000;
  data.ulSession = 'match2';
  render();
  assert.equal($('dcOne').disabled, true);
  data.ulSession = 'match1';
  state.hp = 0;
  render();
  assert.equal($('dcOne').disabled, true);
  assert.match($('dcStats').innerHTML, /等待复活/);
  state.hp = 120;
  data.mode = 'real';
  render();
  assert.equal($('dcOne').disabled, true);
  assert.equal($('dcField').hidden, true);
});

test('低血改目标后隐藏上一个目标的规划，断流时不伪造树状态', () => {
  const {$, data, state, render} = desk();
  state.finished = false;
  render();
  assert.match($('dcPlan').points, /5.60,4.30/);
  Object.assign(state, {goal: [2.26, 2.89], hp: 119, returning: true, mode: 'recover', spin_mode: 'MOVING_SLOW'});
  delete data.decisionTree;
  render();
  assert.equal($('dcPlan').points, '');
  assert.match($('dcNodes').textContent, /没有行为树数据/);
  assert.match($('dcStats').innerHTML, /返家补血/);
});

test('补血记录分轮跳转，梁下锁存独立于换目标，缺失阶段留空', () => {
  const {ctx, $, state, data, render} = desk();
  const low = {...state, returning: true, hp: 119, spin_mode: 'PASSAGE_ALIGN', passage_under_beam: true};
  const home = {...low, mode: 'recover', passage_under_beam: false, spin_mode: 'RETURN_HOME', wz: 5, rfid_supply: true};
  data.decision.push(
    [1100, low], [1250, {...low, hp: 110}], [2000, home], [2200, {...home, hp: 379}],
    [2300, {...home, hp: 380, returning: false}], [4000, {...state, hp: 400, returning: false, rfid_center: true}],
    [5000, low], [6100, home],
  );
  render();
  assert.equal($('dcTrips').hidden, false);
  const html = $('dcTripRows').innerHTML;
  assert.deepEqual([...html.matchAll(/data-ms="(\d+)"/g)].map(r => Number(r[1])), [1100, 2000, 2300, 4000, 5000, 6100]);
  assert.equal(html.split('未记录').length - 1, 2);
  assert.match(html, /2\.30 s · 380 HP/);
  ctx.pause = () => {};
  ctx.render = render;
  $('dcTripRows').onclick({target: {closest: () => ({dataset: {ms: '2300'}})}});
  assert.equal(ctx.t, 2300);
  assert.equal($('dcLink').href, '?decision=record1&ms=2300');
  ctx.d = {...data, live: true};
  render();
  assert.equal($('dcTrips').hidden, true);
});

test('定位未就绪时允许本局赛前手动开赛，回放、断流、旧会话均禁止', () => {
  const {ctx, $, data, render} = desk();
  ctx.launchApi.status.config = {mode: 'sim', behavior_tree: 'rmul_2027', ul_sim_referee: true,
    delay_first_match: true};
  data.live = true;
  data.decision = [];
  data.simGameStatus = [[1000, {game_progress: 1, stage_remain_time: 300}]];
  render();
  assert.equal($('dcMatchStart').disabled, true);
  ctx.view = 'live';
  render();
  assert.equal($('dcMatchStart').disabled, false);
  assert.match($('dcDelayStatus').textContent, /请手动开赛/);
  ctx.t = 2600;
  render();
  assert.equal($('dcMatchStart').disabled, true);
  ctx.t = 1000;
  data.ulSession = 'old';
  render();
  assert.equal($('dcMatchStart').disabled, true);
  data.ulSession = 'match1';
  data.simGameStatus.push([12000, {game_progress: 4, stage_remain_time: 289}]);
  data.loc = [[12000, 'FRONTEND_FALLBACK']];
  ctx.t = 12000;
  render();
  assert.equal($('dcMatchStart').disabled, true);
  assert.match($('dcDelayStatus').textContent, /11 s.*前端里程计接管/);
  ctx.launchApi.status.config.mode = 'real';
  render();
  assert.equal($('dcMatchStart').hidden, true);
  assert.equal($('dcDelayStatus').hidden, true);
});

test('障碍车配置与种子随快捷启动发送，关闭后不发送隐藏值', async () => {
  const {ctx, $, render, data} = desk();
  ctx.launchApi.status = {state: 'stopped'};
  ctx.launchApi.options = {obstacle_profiles: {wander: '自由游走'}};
  let request;
  ctx.apiJson = async (url, options) => {
    request = {url, ...JSON.parse(options.body)};
    return {};
  };
  ctx.renderLaunchStatus = ctx.switchView = () => {};
  $('dcSeed').value = '0';
  $('dcSeed').valueAsNumber = 0;
  $('dcProfile').value = 'wander';
  $('dcObstacles').checked = true;
  $('dcObstacles').onchange();
  assert.equal($('dcProfileRow').hidden, false);
  ctx.all = selector => selector.includes('.dc-bar input') ? [$('dcSeed')] : [];
  $('dcSeed').reportValidity = () => !!$('dcSeed').disabled;
  await $('dcStart').onclick();
  assert.equal(request, undefined);
  $('dcSeed').reportValidity = () => true;
  await $('dcStart').onclick();
  assert.equal(request.url, '/api/launch/start');
  assert.equal(request.dynamic_obstacles, true);
  assert.equal(request.obstacle_profile, 'wander');
  assert.equal(request.obstacle_seed, 0);
  data.launch = request;
  render();
  $('dcObstacles').checked = false;
  $('dcObstacles').onchange();
  assert.equal($('dcSeedRow').hidden, true);
  await $('dcStart').onclick();
  assert.equal(request.dynamic_obstacles, false);
  assert.ok(!('obstacle_profile' in request || 'obstacle_seed' in request));
  render();
  assert.match($('dcFacts').innerHTML, /自由游走 #0/);
});

test('回放填入本场车流，拖动游标不会覆盖下一场的修改', () => {
  const {ctx, $, data, render} = desk();
  ctx.launchApi.status = {state: 'stopped'};
  data.launch = {mode: 'sim', dynamic_obstacles: true, obstacle_profile: 'patrol', obstacle_seed: 0};
  render();
  ctx.launchApi.options = {obstacle_profiles: {patrol: '环线巡游'}};
  render();
  assert.equal($('dcObstacles').checked, true);
  assert.equal($('dcProfile').value, 'patrol');
  assert.equal($('dcSeed').value, 0);
  $('dcProfile').value = 'wander';
  $('dcSeed').value = 123;
  ctx.t = 1100;
  render();
  assert.equal($('dcProfile').value, 'wander');
  assert.equal($('dcSeed').value, 123);
  assert.match($('dcFacts').innerHTML, /环线巡游 #0/);
});

test('UC 测试树无裁判也能回放障碍车，不显示 UL 区域或上一程的路径', () => {
  const {ctx, $, state, render, data} = desk();
  ctx.actions = {2: '执行中'};
  ctx.launchApi.options = {behavior_trees: ['test_rmul_avoidance'], obstacle_profiles: {classic: '经典随机'}};
  ctx.fillSelect = (el, values, labels, selected) => { el.value = selected; };
  ctx.launchApi.status = {state: 'stopped'};
  data.simIdentity = [];
  Object.assign(state, {tree: 'test_rmul_avoidance', mode: 'test', goal: null, robot_id: 0});
  data.launch = {mode: 'sim', map: 'rmuc_2027', world: 'rmuc_2027', dynamic_obstacles: true};
  data.events = [[990, '动态车接触', '2 号车 · 仿真 1.640 s', 'bad']];
  data.ulCars = [[990, [[2, 26, 14, true]]]];
  data.nav = [[940, 2, 'navigate_to_pose']];
  data.plan = [[980, [[1, 1], [5.6, 4.3]], 'map']];
  data.smooth = [[920, [[1, 1], [5.6, 4.3]], 'map']];
  render();
  assert.equal($('dcField').hidden, false);
  assert.equal($('dcTestMapRow').hidden, false);
  assert.equal($('dcTestMap').value, 'rmuc_2027');
  assert.equal($('dcArena').viewBox, '-15 -237 870 510');
  assert.equal($('dcUlZones').style.display, 'none');
  assert.match($('dcCars').innerHTML, /26 14.*#c73731/);
  assert.match($('dcContacts').innerHTML, /data-ms="990"/);
  assert.match($('dcGlobal').points, /5.60,4.30/);
  assert.equal($('dcPlan').points, '');
  data.mode = 'real';
  render();
  assert.equal($('dcField').hidden, true);
  data.mode = 'sim';
  data.launch.map = 'rmul_2027';
  render();
  assert.equal($('dcField').hidden, true);
});

test('自车近景跟随回放游标，保持地图纵横比和真实车位，边缘不留白', () => {
  const {ctx, $, data, render} = desk();
  render();
  assert.equal($('dcArena').viewBox, '0 0 378 258');
  $('dcCloseUp').checked = true;
  $('dcCloseUp').onchange();
  const [x, y, w, h] = $('dcArena').viewBox.split(' ').map(Number);
  assert.equal($('dcZoneLabels').style.display, 'none');
  assert.equal(w, 210);
  assert.ok(Math.abs(w / h - 378 / 258) < 1e-8);
  assert.equal(x + w / 2, 30 * 5.6);
  assert.equal(y + h / 2, 258 - 30 * 4.3);
  data.truth.push([1400, .3, 8.1], [1600, 12.1, .4]);
  ctx.t = 1400;
  render();
  assert.equal($('dcArena').viewBox, '0 0 210 ' + h);
  assert.equal($('dcRobot').cx, .3);
  ctx.t = 1600;
  render();
  assert.equal($('dcArena').viewBox, '168 ' + (258 - h) + ' 210 ' + h);
  $('dcCloseUp').checked = false;
  $('dcCloseUp').onchange();
  assert.equal($('dcArena').viewBox, '0 0 378 258');
  assert.equal($('dcRobot').cx, 12.1);
  assert.equal($('dcZoneLabels').style.display, '');
});

test('两张图的空场避障测试也能近看自车，不伪造障碍车或裁判区域', () => {
  const {ctx, $, state, render, data} = desk();
  ctx.launchApi.options = {behavior_trees: ['test_rmul_avoidance'], obstacle_profiles: {}};
  ctx.fillSelect = () => {};
  ctx.launchApi.status = {state: 'stopped'};
  data.simIdentity = [];
  Object.assign(state, {tree: 'test_rmul_avoidance', mode: 'test', goal: null, robot_id: 0});
  for (const arena of ['rmuc_2027', 'rmul_2027']) {
    data.launch = {mode: 'sim', map: arena, world: arena, dynamic_obstacles: false};
    $('dcCloseUp').checked = false;
    render();
    assert.equal($('dcField').hidden, false);
    assert.equal($('dcUlZones').style.display, 'none');
    assert.equal($('dcCars').innerHTML, '');
    assert.equal($('dcContacts').hidden, true);
    assert.equal($('dcArena').viewBox, arena === 'rmuc_2027' ? '-15 -237 870 510' : '0 0 378 258');
    $('dcCloseUp').checked = true;
    $('dcCloseUp').onchange();
    assert.equal($('dcArena').viewBox.split(' ')[2], '210');
  }
});

test('避障测试树在 UC 场地启动时配对地图、世界和定位先验，不依赖 UL 裁判', async () => {
  const {ctx, $, state, data, render} = desk();
  ctx.launchApi.status = {state: 'stopped'};
  ctx.launchApi.options = {behavior_trees: ['test_rmul_avoidance'], obstacle_profiles: {patrol: '环线巡游'}};
  ctx.fillSelect = (el, values, labels, selected) => { el.value = selected; };
  data.launch = {mode: 'sim', map: 'rmuc_2027', world: 'rmuc_2027', dynamic_obstacles: true,
    obstacle_profile: 'patrol', obstacle_seed: 2700};
  Object.assign(state, {tree: 'test_rmul_avoidance', robot_id: 0});
  $('dcSeed').reportValidity = () => true;
  $('dcSeed').valueAsNumber = 2700;
  let sent;
  ctx.apiJson = async (url, options) => { sent = JSON.parse(options.body); return {}; };
  ctx.renderLaunchStatus = ctx.switchView = () => {};
  render();
  await $('dcStart').onclick();
  assert.equal(sent.behavior_tree, 'test_rmul_avoidance');
  assert.equal(sent.world, 'rmuc_2027');
  assert.equal(sent.map, sent.world);
  assert.equal(sent.zloc_prior_map, 'maps/pcd/map_bundles/rmuc_2027_dongshao');
  assert.equal(sent.obstacle_profile, 'patrol');
  assert.ok(!('ul_sim_referee' in sent));
  $('dcTest').value = 'test_chassis_spin';
  $('dcTest').onchange();
  assert.equal($('dcTestMapRow').hidden, true);
  await $('dcStart').onclick();
  assert.equal(sent.world, 'rmul_2027');
});
