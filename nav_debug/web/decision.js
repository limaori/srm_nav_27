'use strict';
function passagePhaseName(phase) {
  return ['空闲', '预瞄', '对齐', '穿越', '退回', '受阻'][phase] ?? '未知';
}
// One cursor and one data source for both live telemetry and local/server recordings.
(() => {
  const leagues = { ul: 'UL', uc: 'UC', test: 'test' };
  const states = ['未执行', '运行中', '成功', '失败', '跳过'];
  const spins = { MOVING_SLOW: '导航中', ARRIVED_FAST: '到点驻守', SUPPLY_HOLD: '补给驻留', RETURN_HOME: '返家补血',
    PASSAGE_ALIGN: '过洞接管', MATCH_STOP: '停止', TEST_CONSTANT_SPIN: '恒速自转', DEFENSE: '防御自转' };
  const defenseReasons = { localization: '定位不可信', recovery: '正在脱困', planning: '规划失败',
    retry: '导航重试', no_translation: '持续无平移指令' };
  const modes = { wait: '等待放行', recover: '返家补血', control: '前往中央' };
  const post = (path, body) => apiJson('/api/' + path, {
    method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body),
  });
  const value = (key) => sample(key)?.[1];
  const flag = (v) => v == null ? '—' : v ? '是' : '否';
  const units = (v, suffix) => v == null ? '—' : v + ' ' + suffix;
  const fields = (id, entries) => {
    $(id).innerHTML = entries.map(([k, v]) => '<dt>' + esc(k) + '</dt><dd>' + esc(v) + '</dd>').join('');
  };
  const notice = (msg = '', error = false) => {
    $('dcNotice').textContent = msg;
    $('dcNotice').classList.toggle('error', error);
  };
  let league = 'ul', busy = false, lastTree = '', lastSession = '', eventsKey = '', matchStartQueued = '';
  let contactData = null, tripData = null, restoredTraffic = null;
  const folded = new Set();

  // A live map is much larger than the telemetry delta. Fetch once per map
  // version and ignore completions from a previous simulation or replay.
  let floorGrid = null, liveGrid = null, pendingMap = 0;
  function renderFloor() {
    const version = d.live && d.mapVersion;
    if (version && liveGrid?.version !== version && pendingMap !== version) {
      pendingMap = version;
      apiJson('/api/live/map').then(map => {
        if (!d?.live || d.mapVersion !== version || map.version !== version) return;
        liveGrid = {version, grid: liveGridFromMap(map)};
        renderFloor();
      }).catch(() => {}).finally(() => { if (pendingMap === version) pendingMap = 0; });
    }
    const grid = d.live ? (version === liveGrid?.version ? liveGrid?.grid : null) : value('grid');
    const floor = $('dcFloor');
    if (!grid || grid.frame !== 'map' || !grid.values || Math.abs(grid.a[2] || 0) > 1e-6) {
      floor.removeAttribute('href');
      floorGrid = null;
      return;
    }
    if (grid === floorGrid) return;
    floorGrid = grid;
    floor.setAttribute('x', 30 * grid.a[0]);
    floor.setAttribute('y', 258 - 30 * (grid.a[1] + grid.h * grid.res));
    floor.setAttribute('width', 30 * grid.w * grid.res);
    floor.setAttribute('height', 30 * grid.h * grid.res);
    floor.setAttribute('href', raster(grid, 'grid').toDataURL());
  }

  // The avoidance test tree runs without a simulated referee or robot ID.
  function renderField(v, sim, setup) {
    const pose = sample('truth');
    const redUl = sim && v.tree === 'rmul_2027' && v.robot_id === 7;
    const arena = setup?.world;
    const paired = d.mode === 'sim' && setup?.mode === 'sim' &&
      (setup.dynamic_obstacles || v.tree === 'test_rmul_avoidance') &&
      setup.map === arena && ['rmul_2027', 'rmuc_2027'].includes(arena);
    $('dcField').hidden = !(pose && (redUl || paired));
    if ($('dcField').hidden) return;
    // Both maps and all ground-truth markers use the same 30 px/m projection.
    const uc = paired && arena === 'rmuc_2027';
    $('dcFieldTitle').textContent = (uc ? 'UC' : 'UL') + ' 仿真轨迹';
    // Zoom the SVG viewport, keeping all paths, stamps and marker sizes in
    // map coordinates. Keep the same aspect ratio so the timeline stays put.
    const view = uc ? [-15, -237, 870, 510] : [0, 0, 378, 258];
    if ($('dcCloseUp').checked) {
      const w = 210, h = w * view[3] / view[2];  // seven metres across
      const x = Math.max(view[0], Math.min(30 * pose[1] - w / 2, view[0] + view[2] - w));
      const y = Math.max(view[1], Math.min(258 - 30 * pose[2] - h / 2, view[1] + view[3] - h));
      $('dcArena').setAttribute('viewBox', [x, y, w, h].join(' '));
    } else {
      $('dcArena').setAttribute('viewBox', view.join(' '));
    }
    $('dcUlZones').style.display = redUl && !uc ? '' : 'none';
    $('dcZoneLabels').style.display = $('dcCloseUp').checked ? 'none' : '';
    const carpet = uc ? [0, -222, 840, 480] : [9, 9, 360, 240];
    ['x', 'y', 'width', 'height'].forEach((name, i) => $('dcCarpet').setAttribute(name, carpet[i]));
    renderFloor();
    const circle = (id, x, y) => {
      $(id).setAttribute('cx', x);
      $(id).setAttribute('cy', y);
    };
    $('dcPosition').textContent = fmt(pose[1]) + ', ' + fmt(pose[2]) + ' m';
    circle('dcRobot', pose[1], pose[2]);
    const cars = sample('ulCars');
    const values = cars && t - cars[0] < 200 && Array.isArray(cars[1]) ? cars[1] : [];
    $('dcCars').innerHTML = values.slice(0, 5).filter(row =>
      Array.isArray(row) && row.length >= 4 && row.slice(0, 3).every(Number.isFinite)).map(([n, x, y, hit]) =>
      '<g transform="translate(' + x + ' ' + y + ') scale(1 -1)">' +
      '<circle r=".275" fill="' + (hit ? '#c73731' : '#657d96') + '"/>' +
      '<text text-anchor="middle" y=".12" font-size=".34" fill="white">' + n + '</text></g>').join('');
    if (contactData !== d) {
      contactData = d;
      const contacts = d.events.filter(e => e[1] === '动态车接触');
      const warning = d.events.find(e => ['动态车回放截断', '缺少动态车回放'].includes(e[1]));
      const host = $('dcContacts');
      host.hidden = !d.ulCars?.length && !warning;
      host.innerHTML = (warning ? '<small>五车数据不全 · ' + esc(warning[2]) + '</small>' : '') +
        (d.ulCars?.length ? '<small>灰点为障碍车，接触时变红 · 共 ' + contacts.length + ' 段接触</small>' : '') +
        contacts.map(([ms, , note]) => '<button data-ms="' + Number(ms) + '" title="' + esc(note) +
          '">' + fmt(ms / 1000, 2) + ' s · ' + esc(String(note).split(' · ')[0]) + '</button>').join('');
    }
    const routePoints = Array.isArray(v.waypoints) ? v.waypoints.filter(p =>
      Array.isArray(p) && p.length === 2 && p.every(Number.isFinite)) : [];
    $('dcVia').innerHTML = routePoints.slice(0, -1).map(([x, y], i) =>
      '<g transform="translate(' + x + ' ' + y + ') scale(1 -1)">' +
      '<circle r=".235" fill="#85420f" stroke="white" stroke-width=".035"/>' +
      '<text text-anchor="middle" y=".107" font-size=".32" fill="white">' + (i + 1) + '</text></g>').join('');
    $('dcRoutePoints').innerHTML = routePoints.map(([x, y], i) => '<span>' +
      (i === routePoints.length - 1 ? '终' : i + 1) + ' · ' + fmt(x) + ', ' + fmt(y) + '</span>').join('');
    $('dcTarget').style.display = v.goal ? '' : 'none';
    if (v.goal) circle('dcTarget', ...v.goal);
    $('dcLanes').classList.toggle('closed', v.route === 'bypass');
    const points = [], end = lastIndex(d.truth, t);
    for (let i = Math.max(0, end - 1500); i <= end; i++) {
      const [, x, y] = d.truth[i];
      points.push(fmt(x) + ',' + fmt(y));
    }
    $('dcTrail').setAttribute('points', points.join(' '));
    // A clear or replaced goal can arrive before its first path. Never show
    // the outgoing path as the return route during a low-HP preemption.
    for (const [id, key] of [['dcGlobal', 'plan'], ['dcPlan', 'smooth']]) {
      const external = v.tree === 'test_rmul_avoidance' && !v.goal && value('nav') === 2;
      const plan = (external || (v.goal && !v.finished)) && d.frame === 'map' ? pathAt(key) : [];
      const last = plan.at(-1);
      const current = last && (external ? sample(key)?.[0] >= sample('nav')[0] :
        Math.hypot(last[0] - v.goal[0], last[1] - v.goal[1]) < .4);
      $(id).setAttribute('points', current ? plan.map(([x, y]) => fmt(x) + ',' + fmt(y)).join(' ') : '');
    }
  }

  function renderTree(tree, status) {
    const host = $('dcNodes');
    const valid = tree && status && tree.id === status.tree && Array.isArray(tree.nodes) &&
      typeof status.states === 'string' && status.states.length && tree.nodes.length === status.states.length;
    $('dcTreeName').textContent = status?.tree || '—';
    if (!valid) {
      lastTree = '';
      host.textContent = d.live ? '等待决策节点发布行为树…' : '此时刻没有行为树数据。可拖动时间轴或选择含决策数据的录制。';
      return;
    }
    const onlyActive = $('dcActive').checked;
    const key = [tree.id, status.states, onlyActive, ...folded].join(':');
    if (key === lastTree) return;
    lastTree = key;
    // Preorder traversal. Hide descendants of collapsed nodes, not their siblings.
    const rows = [], depths = [], hidden = [];
    for (let i = 0; i < tree.nodes.length; i++) {
      const [parent, type, label] = tree.nodes[i];
      const state = Number(status.states[i]);
      depths[i] = parent < 0 ? 0 : depths[parent] + 1;
      hidden[i] = hidden[parent] || folded.has(parent);
      if (hidden[i] || (onlyActive && !state)) continue;
      const branch = tree.nodes[i + 1]?.[0] === i;
      const arrow = branch ? (folded.has(i) ? '▸' : '▾') : '·';
      rows.push('<button class="dc-node" data-state="' + state + '" style="--level:' + depths[i] + '" ' +
        (branch ? 'data-node="' + i + '" aria-expanded="' + !folded.has(i) + '"' : 'disabled') +
        '><span>' + arrow + '</span><b>' + esc(label || type) + '</b>' +
        '<small>' + (label !== type ? esc(type) : '') + '</small><em>' + esc(states[state]) + '</em></button>');
    }
    host.innerHTML = rows.join('');
  }

  function renderEvents() {
    const items = d.events.filter(e => e[0] <= t && /^(决策 · |过洞阶段|扣血|导航动作|定位状态|动态车接触|动态车回放截断|缺少动态车回放)/.test(e[1])).slice(-6).reverse();
    const key = JSON.stringify(items) + d.live;
    if (key === eventsKey) return;
    eventsKey = key;
    $('dcEvents').innerHTML = items.map(([ms, title, note]) =>
      '<button data-ms="' + Number(ms) + '"' + (d.live ? ' disabled' : '') + '><time>' +
      fmt(ms / 1000, 2) + ' s</time><span>' + esc(title) + '<small>' + esc(note) + '</small></span></button>'
    ).join('') || '<p class="muted">当前还没有状态切换。</p>';
  }

  // Keep all trips accessible after the six recent events have scrolled off.
  // Record the latch independently of the goal change, which can wait for beam exit.
  function renderTrips() {
    if (d === tripData) return;
    tripData = d;
    $('dcTrips').hidden = true;
    $('dcTripRows').innerHTML = '';
    if (d.live) return;
    const trips = [];
    let returning = false, trip;
    for (const [ms, v] of d.decision || []) {
      if (v?.tree !== 'rmul_2027' || !v.status_valid || v.game_progress !== 4) continue;
      if (v.returning && !returning) {
        trip = [[ms, v.hp]];
        trips.push(trip);
      }
      if (trip && v.returning && v.mode === 'recover' && v.rfid_supply && v.motion_permit)
        trip[1] ??= [ms, v.hp];
      if (trip && returning && !v.returning && v.max_hp > 0 && v.hp * 100 >= 95 * v.max_hp)
        trip[2] = [ms, v.hp];
      if (trip?.[2] && !v.returning && v.motion_permit && v.mode === 'control' &&
          v.spin_mode === 'ARRIVED_FAST' && v.rfid_center)
        trip[3] ??= [ms, v.hp];
      returning = v.returning;
    }
    if (!trips.length) return;
    const labels = ['返家锁存', '补给读卡', '补血放行', '中央驻守'];
    $('dcTripRows').innerHTML = trips.map((stages, i) =>
      '<div><b>第 ' + (i + 1) + ' 轮</b>' + labels.map((label, j) => {
        const row = stages[j];
        if (!row) return '<button disabled>' + label + '<small>未记录</small></button>';
        return '<button data-ms="' + Number(row[0]) + '">' + label + '<small>' +
          fmt(row[0] / 1000, 2) + ' s · ' + esc(row[1]) + ' HP</small></button>';
      }).join('') + '</div>'
    ).join('');
    $('dcTrips').hidden = false;
  }

  function showTestArena() {
    $('dcTestMapRow').hidden = league !== 'test' || $('dcTest').value !== 'test_rmul_avoidance';
  }
  $('dcTest').onchange = showTestArena;

  function selectLeague(next, tree, world) {
    league = next;
    for (const el of all('[data-league]')) el.setAttribute('aria-pressed', el.dataset.league === league);
    $('dcRouteRow').hidden = league !== 'ul';
    $('dcDelayRow').hidden = league !== 'ul';
    $('dcTestRow').hidden = league !== 'test';
    showTestArena();
    $('dcHealth').hidden = league !== 'ul';
    $('dcStart').textContent = '启动 ' + leagues[league] + ' 仿真';
    $('dcPreset').textContent = {
      ul: '常态洞哨 · ZLIO 先验定位 · 仿真裁判',
      uc: 'RMUC 2027 · 需接入 UC 裁判，未放行时等待',
      test: '测试树跳过比赛许可，仅供仿真',
    }[league];
    if (league === 'test') {
      const update = o => {
        if (league !== 'test') return;
        const trees = o.behavior_trees.filter(name => name.startsWith('test_'));
        if (trees.length) fillSelect($('dcTest'), trees, null, $('dcTest').value);
        if (trees.includes(tree)) $('dcTest').value = tree;
        if (tree === 'test_rmul_avoidance' && ['rmul_2027', 'rmuc_2027'].includes(world))
          $('dcTestMap').value = world;
        showTestArena();
      };
      if (launchApi.options?.behavior_trees) update(launchApi.options);
      else apiJson('/api/launch/options').then(update).catch(() => {});
    }
  }

  function renderDecision() {
    if (page !== 'decision' || !d) return;
    const row = sample('decision'), status = row?.[1], v = status || {};
    const tree = value('decisionTree');
    const traffic = d.live ? launchApi.status?.config : d.launch;
    const session = [d.live, d.session || d.name, v.tree, v.route, traffic?.world].join(':');
    if (session !== lastSession) {
      lastSession = session;
      matchStartQueued = '';
      folded.clear();
      lastTree = '';
      if (v.tree) selectLeague(v.tree.startsWith('test_') ? 'test' : v.tree.startsWith('rmuc') ? 'uc' : 'ul',
        v.tree, traffic?.world);
      if (v.tree === 'rmul_2027') $('dcRoute').value = v.route;
    }
    const running = launchApi.status?.state === 'running';
    const launchConfig = launchApi.status?.config || {};
    const ulSim = running && launchConfig.mode === 'sim' && launchConfig.ul_sim_referee &&
      (launchConfig.behavior_tree || launchConfig.map) === 'rmul_2027';
    const fresh = row && t - row[0] <= 1500 && (!d.live || liveState.active);
    const sim = !!sample('simIdentity') && d.mode === 'sim';
    renderField(v, sim, traffic);
    const idRow = sample(sim ? 'simIdentity' : 'robotIdentity');
    const id = idRow?.[1] || {};
    const agg = value(sim ? 'simRobotStatus' : 'refRobotStatus') || {};
    const hp = v.hp ?? id.current_hp, max = v.max_hp ?? id.maximum_hp;
    const canDamage = !busy && d.live && view === 'live' && running && d.ulSession &&
      d.ulSession === launchApi.status.ul_session && v.tree === 'rmul_2027' && fresh && sim &&
      v.game_progress === 4 && v.status_valid && hp > 0;
    $('dcStart').disabled = busy || running;
    $('dcStop').disabled = busy || !running || launchApi.status?.config?.mode !== 'sim';
    // 裁判独立于导航启动。无 map→odom 时决策节点可能还没启动。
    const game = sample('simGameStatus');
    const gameFresh = game?.[1] && t - game[0] <= 1500;
    $('dcMatchStart').hidden = !ulSim;
    $('dcMatchStart').disabled = busy || !ulSim || !d.live || view !== 'live' || !liveState.active ||
      !d.ulSession || d.ulSession !== launchApi.status?.ul_session || !gameFresh ||
      game[1].game_progress !== 1 || matchStartQueued === d.ulSession;
    const test = $('dcDelayStatus');
    test.hidden = !(ulSim && launchConfig.delay_first_match && d.live);
    if (!test.hidden) {
      const loc = sample('loc');
      const state = loc && t - loc[0] <= 1500 ? loc[1] : '等待定位';
      const phase = !gameFresh ? '等待模拟裁判' : game[1].game_progress === 1 ? '请手动开赛' :
        game[1].game_progress === 4 ? '已赛 ' + (300 - game[1].stage_remain_time) + ' s' : '比赛结束';
      test.textContent = phase + ' · 10 s 前端回退 / 18 s 恢复匹配 · ' +
        (state === 'FRONTEND_FALLBACK' ? '前端里程计接管' : state === 'NORMAL' ? '后端已匹配' : state);
    }
    for (const el of all('.dc-bar select, .dc-bar input, [data-league]')) el.disabled = busy || running;
    // Restore the recorded setup once. Scrubbing must preserve edits for the next run.
    if (running || d.live) restoredTraffic = null;
    const restore = !d.live && d.launch !== restoredTraffic && launchApi.options?.obstacle_profiles;
    const setup = running ? launchConfig : restore ? d.launch : null;
    if (setup?.mode === 'sim' && typeof setup.dynamic_obstacles === 'boolean') {
      if (!running) restoredTraffic = setup;
      $('dcObstacles').checked = setup.dynamic_obstacles;
      if (setup.dynamic_obstacles) {
        $('dcProfile').value = setup.obstacle_profile || 'classic';
        $('dcSeed').value = setup.obstacle_seed ?? '';
      }
    }
    $('dcProfileRow').hidden = $('dcSeedRow').hidden = !$('dcObstacles').checked;
    for (const el of $('dcDamage').elements) el.disabled = !canDamage;
    $('dcDamageNote').textContent = !d.live ? '回放只读，拖动下方时间轴查看每帧状态。' :
      canDamage ? '仅修改本次仿真裁判，每次可扣 1–400 HP。' : '扣血仅在本机 UL 仿真对局存活期间可用。';
    $('dcHp').textContent = max > 0 ? hp + ' / ' + max + ' HP · ' + fmt(100 * hp / max, 1) + '%' : '—';
    $('dcFill').style.width = (max > 0 ? Math.min(100, 100 * hp / max) : 0) + '%';
    $('dcFill').style.background = v.returning || hp < .3 * max ? 'var(--red)' : 'var(--green)';
    if (fresh && $('dcNotice').textContent.startsWith('正在启动')) notice();
    $('dcAge').textContent = !row ? '暂无数据' : fmt((t - row[0]) / 1000, 2) + ' s 前';
    const goal = v.goal?.map(x => fmt(x)).join(', ');
    const auto = v.tree === 'rmul_2027';
    const currentRoute = v.active_route || v.route;
    const route = !auto ? v.tree : v.route === 'bypass' ? '全程绕行' :
      v.active_route ? (currentRoute === 'passage' ? '己方洞' : '绕行') : '己方洞往返';
    const leg = auto && v.sortie ? '第 ' + v.sortie + ' 次' + (v.mode === 'recover' ? '回家' : '出家') + ' · ' + route : '';
    // Display the backend feed, decision interlock and downstream command independently.
    const location = sample('loc'), output = sample(d.mode === 'sim' ? 'sim' : 'chassis');
    const trusted = location && t - location[0] < 1000 && ['true', 'false'].includes(String(location[2]))
      ? String(location[2]) === 'true' : null;
    const command = output && t - output[0] < 500 && output.slice(1, 4).every(Number.isFinite) && output.length >= 4
      ? fmt(Math.hypot(output[1], output[2])) + ' m/s · ' + fmt(output[3]) + ' rad/s' : '—';
    const defense = fresh && auto && v.spin_mode === 'DEFENSE';
    const cause = defenseReasons[v.defense_reason] || v.defense_reason || '原因未记录';
    const action = !fresh ? (status ? '数据陈旧' : '等待数据') :
      auto && v.hp === 0 && v.status_valid ? '等待复活' :
      defense ? spins.DEFENSE :
      trusted === false || v.localization_ready === false ? '定位不可信' :
      auto && v.spin_mode === 'ARRIVED_FAST' ? (v.arrived === false ? '中央区内行进' : '中央驻守') :
      league !== 'test' && v.mode === 'wait' ? '等待放行' : spins[v.spin_mode] || v.spin_mode || modes[v.mode] || v.mode;
    const why = defense ? cause :
      auto && v.returning && v.mode === 'control' && (v.passage_committed || v.passage_under_beam) ? '出洞后返家' :
      leg || (v.mode === 'recover' ? '返家补血' : route);
    const speed = sample('feedback');
    // In this Gazebo model chassis_odometry_gt tracks gimbal_yaw. Subtract the
    // joint's relative rate. Wheel odometry is unreliable on freely rolling wheels.
    const absolute = sample('truthVel'), relative = sample('gimbalRate');
    const observed = d.mode === 'sim' && absolute?.[5]?.endsWith('gimbal_yaw') && relative &&
      t - Math.min(absolute[0], relative[0]) < 500 && Math.abs(absolute[0] - relative[0]) < 150;
    const measured = observed ? absolute[3] - relative[1] : speed && t - speed[0] < 1000 ? speed[3] : null;
    const stats = [
      ['当前动作', action, why],
      ['导航终点 · m', goal || '—', '距终点直线 ' + (goal ? fmt(v.distance) + ' m' : '—')],
      ['决策自转请求 · rad/s', fmt(v.wz), v.spin_mode],
      ['底盘反馈 · rad/s', fmt(measured), observed ? '云台对地 − 关节相对转速' : 'chassis_speed'],
      ['比赛剩余', units(v.remain_time, 's'), v.game_progress === 4 ? '比赛中' : '阶段 ' + (v.game_progress ?? '—')],
    ];
    $('dcStats').innerHTML = stats.map(([k, val, sub]) =>
      '<div class="panel"><span>' + esc(k) + '</span><b>' + esc(val) + '</b><small>' + esc(sub) + '</small></div>'
    ).join('');
    $('dcSource').textContent = idRow ? (sim ? '仿真裁判' : '下位机') + (t - idRow[0] > 3000 ? ' · 已过期' : '') : '未收到身份帧';
    if ($('dcRaw').open) {
      const keys = [sim ? 'simIdentity' : 'robotIdentity', ...['RobotStatus', 'GameStatus', 'EventData',
        'RfidStatus', 'ProjectileAllowance'].map(k => (sim ? 'sim' : 'ref') + k)];
      $('dcPayload').textContent = keys.map(key => {
        const frame = sample(key);
        if (!frame) return key + ' · 未收到';
        return key + ' · ' + fmt((t - frame[0]) / 1000) + ' s 前\n' + JSON.stringify(frame[1], null, 2);
      }).join('\n\n');
    }
    fields('dcIdentity', [
      ['机器人 ID / 等级', [id.robot_id ?? '—', id.robot_level ?? '—'].join(' / ')],
      ['当前 / 上限 HP', [id.current_hp ?? '—', id.maximum_hp ?? '—'].join(' / ')],
      ['底盘功率上限', units(id.chassis_power_limit, 'W')],
      ['枪口热量 / 上限', [agg.heat_valid ? agg.shooter_heat : '—', id.shooter_barrel_heat_limit ?? '—'].join(' / ')],
      ['冷却值', id.shooter_barrel_cooling_value],
      ['17 mm 弹量', v.ammo_valid ? v.ammo : value(sim ? 'simProjectileAllowance' : 'refProjectileAllowance')?.projectile_allowance_17mm],
      ['底盘 / 云台 / 发射供电', ['chassis', 'gimbal', 'shooter'].map(k =>
        flag(id['power_management_' + k + '_output'])).join(' / ')],
      ['受击装甲', agg.damage_info_valid ? agg.armor_id : '无有效帧'],
    ]);
    const diagnostics = key => {
      const msg = sample(key);
      return msg && t - msg[0] < 1000 ? msg[1] : null;
    };
    const plan = diagnostics('planner'), mpc = diagnostics('mpc');
    const nav = sample('nav'), scan = sample('gimbalCommand');
    const yawDegrees = rate => fmt(rate * 180 / Math.PI, 1);
    const scanCommand = scan && t - scan[0] < 500 ? yawDegrees(scan[1]) : '—';
    const groundRate = absolute?.[5]?.endsWith('gimbal_yaw') && t - absolute[0] < 500 ? yawDegrees(absolute[3]) : '—';
    const navName = nav?.[2] === 'navigate_through_poses' ? '整程' : nav?.[2] === 'navigate_to_pose' ? '单点' : '导航';
    const profile = traffic?.obstacle_profile || 'classic';
    const label = launchApi.options?.obstacle_profiles?.[profile] || profile;
    fields('dcFacts', [
      ['行为模式', defense || action === '中央驻守' ? action : modes[v.mode] || v.mode],
      ...(traffic?.dynamic_obstacles ? [['障碍车配置', label +
        (traffic.obstacle_seed == null ? '' : ' #' + traffic.obstacle_seed)]] : []),
      ...(defense ? [['防御原因', cause]] : []),
      ['输入就绪 / 平移许可', flag(v.inputs_ready) + ' / ' + flag(v.motion_permit)],
      ['定位状态 / 可信', (location?.[1] || '—') + ' / ' + flag(trusted)],
      ...(v.localization_required ? [['定位放行', flag(v.localization_ready)]] : []),
      ['底盘出口', command],
      ...(d.mode === 'sim' ? [['大 yaw 指令 / 对地实测', scanCommand + ' / ' + groundRate + ' °/s']] : []),
      ...(leg ? [['本程路线', leg]] : []),
      ['Nav2 动作', nav ? navName + ' · ' + (actions[nav[1]] || '未知') +
        (nav[3] ? ' · ' + String(nav[3]).slice(0, 8) : '') : '—'],
      ...(v.waypoints?.length ? [['路线', (v.waypoints.length - 1) + ' 个途经点 + 终点']] : []),
      ...(plan?.planning_result ? [['规划结果', plan.planning_result]] : []),
      ...(plan ? [['规划耗时 / 动态目标', fmt(Number(plan.planning_time_ms)) + ' ms / ' +
        fmt(Number(plan.velocity_field_targets), 0)]] : []),
      ...(mpc ? [['MPC 指令来源', mpc.command_owner], ['停车原因', mpc.stop_reason === 'none' ? '—' : mpc.stop_reason]] : []),
      ...(mpc?.recovery_enter_count != null ? [['MPC 脱困次数', mpc.recovery_enter_count]] : []),
      ...(mpc?.recovery_trigger === 'no_escape_direction' ? [['脱困检查', '无安全方向，等待重试']] : []),
      ['导航完成 / 到点', flag(v.finished) + ' / ' + flag(v.arrived)],
      ['返家锁存', auto ? flag(v.returning) : '—'],
      ['补给 / 中央 RFID', flag(v.rfid_supply) + ' / ' + flag(v.rfid_center)],
      ['中央控制', v.ul_center_valid ? ['中立', '己方', '对方'][v.ul_center_control] : '—'],
      ...(auto && currentRoute === 'bypass' && v.bypass_sector
        ? [['绕行位置', ['—', '家侧', '两转角之间', '中央侧'][v.bypass_sector]]] : []),
      ['过洞阶段', v.passage_phase == null ? '—' : passagePhaseName(v.passage_phase)],
      ['已进入通道 / 底盘就绪', flag(v.passage_committed) + ' / ' + flag(v.passage_chassis_ready)],
      ['梁下 / 低头请求', flag(v.passage_under_beam) + ' / ' + flag(v.passage_lower_gimbal)],
      ['导航故障', v.nav_fault || '—'],
    ]);
    $('dcTime').textContent = fmt(t / 1000, 2) + ' s';
    $('dcLink').hidden = d.live || !active?.serverId;
    if (!$('dcLink').hidden) {
      $('dcLink').href = '?' + new URLSearchParams({decision: active.serverId, ms: Math.round(t)});
    }
    renderTree(tree, status);
    renderTrips();
    renderEvents();
  }

  async function run(job) {
    if (busy) return;
    busy = true;
    notice();
    renderDecision();
    try { await job(); }
    catch (error) { notice(error.message, true); }
    finally { busy = false; renderDecision(); }
  }
  $('dcObstacles').onchange = () => {
    $('dcProfileRow').hidden = $('dcSeedRow').hidden = !$('dcObstacles').checked;
  };
  $('dcStart').onclick = () => {
    // run() disables the inputs, which would skip native range validation.
    if ($('dcObstacles').checked && !$('dcSeed').reportValidity()) return;
    return run(startSimulation);
  };
  async function startSimulation() {
    const ul = league === 'ul';
    const testUc = league === 'test' && $('dcTest').value === 'test_rmul_avoidance' &&
      $('dcTestMap').value === 'rmuc_2027';
    const map = league === 'uc' || testUc ? 'rmuc_2027' : 'rmul_2027';
    const config = {
      mode: 'sim', task: 'navigation', robot_model: 'dongshao', dongshao_mode: 'normal',
      map, world: map, localization_mode: 'lio', localization_frontend: 'zlio',
      backend_enabled: true, localization_backend: 'zloc_backend', backend_optimization: 'prior',
      zloc_prior_map: 'maps/pcd/map_bundles/' + map + '_dongshao',
      planner_frontend: 'yastar', planner_backend: 'minimum_snap', controller: 'minco_mpc',
      rviz: true, gazebo_gui: false, dynamic_obstacles: $('dcObstacles').checked,
      ...($('dcObstacles').checked ? {
        obstacle_profile: $('dcProfile').value,
        obstacle_seed: $('dcSeed').value === '' ? undefined : $('dcSeed').valueAsNumber,
      } : {}),
      behavior: true, behavior_tree: league === 'test' ? $('dcTest').value : map,
      ...(ul ? { ul_route: $('dcRoute').value, ul_sim_referee: true, delay_first_match: $('dcDelay').checked } : {}),
    };
    renderLaunchStatus(await post('launch/start', config), true);
    switchView('live');
    notice('正在启动 ' + config.behavior_tree + '，等待导航和决策就绪。');
  }
  $('dcStop').onclick = () => run(async () => {
    notice('正在停止仿真…');
    renderLaunchStatus(await post('launch/stop', {}), true);
    notice('仿真已停止。');
  });
  $('dcMatchStart').onclick = () => run(async () => {
    const session = d.ulSession;
    const result = await post('decision/start-match', { session });
    if (result.queued) {
      matchStartQueued = session;
      notice('已发送手动开赛请求，裁判确认后开始比赛计时。');
    }
  });
  function damage(amount) {
    const session = d.ulSession;
    return run(async () => {
      const result = await post('decision/damage', { session, amount });
      notice('已发送扣除 ' + result.queued + ' HP 的请求，生命值以裁判反馈为准。');
    });
  }
  $('dcDamage').onsubmit = event => { event.preventDefault(); damage($('dcAmount').valueAsNumber); };
  $('dcOne').onclick = () => damage(1);
  $('dcNodes').onclick = event => {
    const item = event.target.closest('[data-node]');
    if (!item) return;
    const index = Number(item.dataset.node);
    if (folded.has(index)) folded.delete(index);
    else folded.add(index);
    renderDecision();
  };
  $('dcTripRows').onclick = $('dcContacts').onclick = $('dcEvents').onclick = event => {
    const item = event.target.closest('[data-ms]');
    if (d.live || !item) return;
    pause();
    t = Number(item.dataset.ms);
    render(true);
  };
  $('dcActive').onchange = renderDecision;
  $('dcCloseUp').onchange = renderDecision;
  $('dcRaw').ontoggle = renderDecision;
  all('[data-league]').forEach(el => el.onclick = () => selectLeague(el.dataset.league));
  selectLeague('ul');
  window.renderDecision = renderDecision;
})();
