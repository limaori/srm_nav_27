'use strict';
const $ = (id) => document.getElementById(id),
  all = (s) => Array.from(document.querySelectorAll(s));
const esc = (x) =>
  String(x ?? '—').replace(
    /[&<>"']/g,
    (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' })[c],
  );
const fmt = (n, p = 2) => (Number.isFinite(n) ? n.toFixed(p) : '—'),
  sec = (t) => fmt(t / 1000, 3),
  deg = (x) => (x * 180) / Math.PI;
const norm = (r) => (r ? (r[4] ?? Math.hypot(r[1], r[2])) : NaN);
const library = EXAMPLES.map(([title, mode, end, start, raw]) => ({ title, mode, end, start, raw }));
const remembered = {};
let d,
  t = 0,
  active,
  mode = 'sim',
  view = 'replay',
  replayEntry = null,
  page = 'desk',
  tool = 'speed',
  playbackClock = 'record',
  clockSourceData = null,
  clockSimData = null,
  clockMap = null,
  playing = false,
  frameId,
  lastTick = 0,
  loading = 0;
let rows = [],
  eventIndex = -1,
  cam,
  drag,
  following = false;
const liveState = {
  timer: null,
  busy: false,
  active: false,
  error: null,
  mode: 'real',
};
const recordApi = { status: null, connected: null, busy: false, busyAction: null };
const teleop = createTeleop(apiJson, () => {
  // 实时工作台已有轮询；回放页或主窗口切到后台时由控制窗补充。
  if (view !== 'live' || document.hidden) pollLive();
});
const serverRecordings = [];
let recordingBarDismissed = false;
const colors = ['#1260d4', '#008e7a', '#cf6c15', '#8645c2', '#bf425d', '#467784'];
const layerDefs = [
  ['plan', '全局', '#ff0000', 0.03, 'plan'],
  ['smooth', '平滑', '#ffd700', 0.06, 'plan_smoothed'],
  ['local', 'MINCO', '#000cff', 0.1, 'FollowPath/minco_trajectory'],
  ['track', '行驶轨迹', '#008871', 0.048, 'odometry'],
  ['input', '规划输入', '#19be5a', 0.03, 'FollowPath/planning_input_path'],
  ['prediction', 'MPC 预测', '#ff8d00', 0.03, 'FollowPath/mpc_prediction'],
  ['costmap', '局部代价图', '#0098b5', 0, 'local_costmap/costmap'],
  ['globalGrid', '全局代价图', '#844fc0', 0, 'global_costmap/costmap'],
  ['localBounds', '局部地图范围', '#006477', 0, 'local_costmap/costmap · 窗口边界'],
];
const enabled = new Set(['plan', 'smooth', 'local', 'track', 'costmap', 'globalGrid', 'localBounds']);
const signals = {
  fake: '平滑输出',
  controller: '控制器',
  body: '变换输出',
  sim: '仿真指令',
  rotation: '底盘自转请求',
  chassis: '底盘指令',
  feedback: '底盘反馈',
  odomVel: '里程计',
  truthVel: '仿真真值',
};
const blank = (msg) => `<div class="empty">${esc(msg)}</div>`;
function lastIndex(a, at = t) {
  let l = 0,
    h = a?.length || 0;
  while (l < h) {
    const i = (l + h) >> 1;
    if (a[i][0] <= at) l = i + 1;
    else h = i;
  }
  return l - 1;
}
function sample(k, at = t, data = d) {
  const a = data[k];
  return a?.[lastIndex(a, at)];
}
function tf(data, at) {
  return sample('correction', at, data) || data.fixed?.[0];
}
function project(x, y, tf) {
  const [, tx, ty, yaw] = tf,
    c = Math.cos(yaw),
    s = Math.sin(yaw);
  return [tx + x * c - y * s, ty + x * s + y * c];
}
function pathAt(k, at = t, data = d) {
  const row = sample(k, at, data);
  if (!row) return [];
  const [time, points, frame] = row,
    goal = sample('goal', at, data);
  if (goal && goal[0] > time) return [];
  if (['local', 'prediction', 'input'].includes(k) && at - time > 800) return [];
  if (frame === data.frame) return points;
  const tr = tf(data, at);
  return tr && frame === 'odom' && data.frame === 'map' ? points.map(([x, y]) => project(x, y, tr)) : [];
}
function prepare(data) {
  if (data.ready) return data;
  data.local ??= data.trajectory;
  data.odom ??= data.tfPose;
  data.nav ??= data.through;
  if (!data.localBounds?.length) data.localBounds = data.costmap;
  // Gazebo 真值可能在 world 系；导航轨迹应使用能变换到 map 的里程计。
  data.trackSource = data.truth?.length && (!data.odom?.length || data.truth[0][4] === 'map')
    ? 'truth' : data.odom?.length ? 'odom' : 'backendPose';
  const poses = data[data.trackSource] || [];
  data.frame =
    data.fixed || data.correction
      ? 'map'
      : poses[0]?.[4] || data.plan?.[0]?.[2] || data.local?.[0]?.[2] || data.grid?.[0]?.[1].frame || data.localBounds?.[0]?.[1].frame || 'map';
  data.track = [];
  for (const row of poses) {
    const [ms, x, y, yaw, ref, , z] = row;
    const tr = tf(data, ms);
    if (ref === data.frame) data.track.push(row);
    else if (ref === 'odom' && tr) {
      // The map is planar. Retain the full rotation's third row for transformed height.
      let height = null;
      if (Number.isFinite(z) && Number.isFinite(tr[6]) && tr[5]) {
        const [a, b, c, w] = tr[5];
        height = tr[6] + 2 * (a * c - w * b) * x + 2 * (b * c + w * a) * y + (1 - 2 * (a * a + b * b)) * z;
      }
      data.track.push([ms, ...project(x, y, tr), yaw + tr[3], data.frame, null, height]);
    }
  }
  // 旧包不含代价图：仅提示当前 MINCO 默认窗口，绝不合成栅格或当作实测值。
  data.estimatedBounds = !data.live && !data.localBounds?.length && data.track.length > 0;
  data.cmd = ['sim', 'chassis', 'body', 'fake', 'controller'].find((k) => data[k]);
  const candidates = data.mode === 'sim' ? ['truthVel', 'feedback', 'odomVel'] : ['feedback'];
  data.measured = candidates.find((k) => data[k]?.length && (!data.live || data.end - data[k].at(-1)[0] <= 500));
  if (!data.live) data.measured ??= data.odomVel?.length ? 'odomVel' : undefined;
  if (!data.live && (!data.events.length || data.format.includes('SQLite') || data.format.includes('相对记录'))) {
    function mark(k, title, desc, cl = 'info') {
      const ms = data[k]?.[0]?.[0];
      if (ms != null) data.events.push([ms, title, desc, cl]);
    }
    mark('track', '首帧位姿', data.frame + ' 坐标系');
    mark('loc', '定位状态', data.loc?.[0]?.[1]);
    data.plan?.forEach(([ms, ps], i) =>
      data.events.push([
        ms,
        i ? '全局路径更新' : '收到全局路径',
        `${ps.length} 个路径点 · 第 ${i + 1} 次`,
        'info',
      ]),
    );
    mark('smooth', '收到平滑路径', 'plan_smoothed');
    mark(
      'local',
      '收到 MINCO 轨迹',
      data.trajectory && !data.topics.some((r) => r[0].endsWith('FollowPath/minco_trajectory'))
        ? 'planning/minco_trajectory'
        : 'FollowPath/minco_trajectory',
      'ok',
    );
    const speed = data[data.measured]?.filter((x) => norm(x) > 0.1);
    if (speed?.length)
      data.events.push([speed[0][0], '首次观测到运动', signalName(data.measured, data) + ' > 0.1 m/s', 'ok']);
    data.nav?.forEach(([ms, code], i) => {
      if (data.nav[i - 1]?.[1] !== code || data.nav[i - 1]?.[3] !== data.nav[i][3])
        data.events.push([ms, '导航动作', actions[code] || code, code > 4 ? 'warn' : 'info']);
    });
    data.loc?.forEach(([ms, state], i) => {
      if (i && data.loc[i - 1][1] !== state)
        data.events.push([ms, '定位状态变化', state, state === 'NORMAL' ? 'ok' : 'warn']);
    });
  }
  if (!data.live && data.passage?.length) {
    // 录制与 SQLite 回放的游标都取同一毫秒的末帧。按可跳转的执行器帧
    // 重建阶段事件，避免收到两帧时点“空闲”却跳到“受阻”。原始采样仍保留。
    data.events = data.events.filter(e => e[1] !== '过洞阶段');
    let previous = 0;
    data.passage.forEach(([ms, state], i) => {
      if (data.passage[i + 1]?.[0] === ms || state.phase === previous) return;
      previous = state.phase;
      data.events.push([ms, '过洞阶段', passagePhaseName(state.phase), state.phase >= 4 ? 'warn' : 'info']);
    });
  }
  data.events.sort((a, b) => a[0] - b[0]);
  data.distance = [0];
  for (let i = 1; i < data.track.length; i++) {
    const a = data.track[i],
      b = data.track[i - 1];
    data.distance.push(data.distance[i - 1] + Math.hypot(a[1] - b[1], a[2] - b[2]));
  }
  data.ready = true;
  return data;
}
const actions = ['未知', '已接收', '执行中', '取消中', '成功', '已取消', '中止'];
async function unzip(bytes, max = 64 * 1024 * 1024) {
  const reader = new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip')).getReader();
  let n = 0;
  const parts = [];
  while (true) {
    const { value, done } = await reader.read();
    if (done) break;
    n += value.length;
    if (n > max) {
      await reader.cancel();
      throw Error('解压后数据过大，请截取较短片段');
    }
    parts.push(value);
  }
  return new Blob(parts).text();
}
async function dataFor(entry) {
  if (!entry.data) {
    if (entry.serverId) {
      const res = await fetch(
        '/api/recordings/data?id=' + encodeURIComponent(entry.serverId),
        { cache: 'no-store' },
      );
      if (!res.ok) throw Error('读取服务端录制失败（HTTP ' + res.status + '）');
      entry.data = normalizeDebugRecording(await res.json(), entry.mode);
    } else {
      const bytes = Uint8Array.from(atob(entry.raw), (c) => c.charCodeAt(0));
      entry.data = JSON.parse(await unzip(bytes));
    }
  }
  return prepare(entry.data);
}
function drawEventList(emptyMessage = '未记录关键事件') {
  $('count').textContent = d.events.length;
  $('events').innerHTML =
    d.events
      .slice(0, 500)
      .map(
        ([time, title, note, cl], i) =>
          `<button class="event" data-i="${i}"><time class="${['err', 'warn', 'bad', 'ok'].includes(cl) ? cl : 'info'}">${sec(time)}</time><span><b>${esc(title === 'srm27_minco_controller: MincoMpcController' ? 'MPC 控制诊断' : title)}</b><small>${esc(note === 'no validated trajectory available yet' ? '等待首条有效轨迹' : note)}</small></span></button>`,
      )
      .join('') || blank(emptyMessage);
  if (d.events.length > 500)
    $('events').insertAdjacentHTML('beforeend', '<small>仅列出前 500 条，完整数据见工具页。</small>');
  $('ticks').innerHTML = d.events
    .slice(0, 500)
    .map(
      ([ms, , , c]) =>
        `<i style="left:${(ms / d.end) * 100}%" class="${['err', 'bad', 'warn'].includes(c) ? 'warn' : 'info'}"></i>`,
    )
    .join('');
}
function updateViewChrome() {
  all('[data-view]').forEach((el) => el.classList.toggle('on', el.dataset.view === view));
  const tab = $('pageDesk');
  if (tab) tab.textContent = view === 'live' ? '实时工作台' : '回放工作台';
  const live = view === 'live';
  if ($('scene')) $('scene').hidden = live;
  if (live) $('title').removeAttribute('title');
  if ($('openBag')) $('openBag').hidden = live;
  if ($('geoPanel')) $('geoPanel').hidden = live;
  $('liveMetrics').hidden = $('livePlots').hidden = !live;
  if ($('workspace')) $('workspace').classList.toggle('no-geo', live);
  if ($('bar')) $('bar').hidden = page === 'perf' || live;
  if ($('session')) $('session').hidden = page === 'perf';
  updateRecordChrome();
  updateRecordingBar();
  renderDisturbance();
}
function stopLivePolling() {
  if (liveState.timer) {
    clearInterval(liveState.timer);
    liveState.timer = null;
  }
}
function activateReplayView() {
  if (view !== 'replay') {
    view = 'replay';
    stopLivePolling();
  }
  $('context').title = '';
  updateViewChrome();
}
async function load(entry) {
  activateReplayView();
  const serial = ++loading;
  pause();
  const data = await dataFor(entry);
  if (serial !== loading || !library.includes(entry)) return;
  clockSourceData = data;
  clockMap = entry.simClockMap || createSimulationClock(data);
  if (clockMap) entry.simClockMap = clockMap;
  clockSimData = clockMap?.data || null;
  playbackClock = playbackClock === 'sim' && clockMap ? 'sim' : 'record';
  d = playbackClock === 'sim' ? clockSimData : clockSourceData;
  active = entry;
  recordingBarDismissed = false;
  replayEntry = entry;
  mode = d.mode;
  remembered[mode] = entry;
  const savedCursor = Number.isFinite(entry.cursor) ? entry.cursor : entry.start;
  const savedClock = entry.cursorMode || 'record';
  const selectedCursor = !clockMap || playbackClock === savedClock
    ? savedCursor
    : playbackClock === 'sim'
      ? clockMap.toSimulation(savedCursor)
      : clockMap.toRecording(savedCursor);
  t = Math.min(d.end, Math.max(0, Number(selectedCursor) || 0));
  eventIndex = -2;
  following = false;
  $('layers').hidden = true;
  $('detail').close();
  rebuildSceneOptions(entry);
  $('title').textContent = entry.title;
  $('title').title = entry.title;
  $('context').textContent = `${mode === 'sim' ? '仿真' : '实车'}　/　${d.site || d.name}　/　${d.format}`;
  $('context').title = $('context').textContent;
  updateOrigin();
  updatePlaybackClockUi();
  $('seek').max = d.end;
  $('frame').textContent = d.frame;
  drawEventList();
  $('modules').scrollTop = 0;
  layers();
  setPage(page);
  setView(
    entry.raw && !enabled.has('localBounds') && d.mapName === 'hall' && mode === 'sim' && t >= 8900 && t <= 12600 ? 'corner' : 'fit',
  );
  render(true);
  updateRecordingBar();
}
function rebuildSceneOptions(selected = active) {
  const select = $('scene');
  if (!select) return;
  select.replaceChildren();
  library.forEach((x, i) =>
    select.add(new Option(`${x.mode === 'sim' ? '仿真' : '实车'} · ${x.title}`, i, false, x === selected)),
  );
  const index = selected ? library.indexOf(selected) : -1;
  if (index >= 0) select.value = String(index);
}
function setPage(target) {
  pause();
  page = target;
  for (const name of ['desk', 'tools', 'perf', 'decision']) $(name).hidden = name !== page;
  all('nav button').forEach((el) => el.classList.toggle('on', el.dataset.page === page));
  updateViewChrome();
  if (page === 'decision') window.renderDecision?.();
  else if (page === 'perf') performancePage();
  else if (page === 'tools') showTool(tool);
  else if (page === 'desk' && d) {
    deskCharts();
    displayScoreStrip();
    render(true);
  }
}
const liveDataKeys = [
  'avoidance', 'passage', 'decision', 'decisionTree', 'robotIdentity', 'simIdentity', 'ulCars',
  ...['ref', 'sim'].flatMap(source => ['RobotStatus', 'RfidStatus', 'GameStatus', 'EventData', 'ProjectileAllowance']
    .map(name => source + name)),
  'plan',
  'smooth',
  'local',
  'trajectory',
  'input',
  'prediction',
  'goal',
  'resources',
  'processes',
  'lidar',
  'bridge',
  'transform',
  'odom',
  'odomVel',
  'truth',
  'truthVel',
  'sim',
  'rotation',
  'gimbalCommand',
  'gimbalRate',
  'chassis',
  'body',
  'fake',
  'controller',
  'feedback',
  'mpc',
  'planner',
  'loc',
  'nav',
  'matches',
  'terrain',
  'registered',
  'imu',
  'joint',
  'offset',
  'correction',
  'fixed',
  'tfPose',
  'through',
];
function liveBytes(value) {
  const binary = atob(String(value || ''));
  const bytes = new Uint8Array(binary.length);
  for (let i = 0; i < binary.length; i++) bytes[i] = binary.charCodeAt(i);
  return bytes;
}
function liveGridFromMap(map) {
  if (!map || !Number.isFinite(+map.w) || !Number.isFinite(+map.h)) return null;
  const w = +map.w,
    h = +map.h,
    values = liveBytes(map.values_b64);
  if (!w || !h || values.length !== w * h) return null;
  return {
    frame: map.frame || 'map',
    res: +map.res,
    w,
    h,
    a: Array.isArray(map.a) ? map.a : [0, 0, 0],
    values,
  };
}
function normalizeDebugRecording(data, mode) {
  if (!data || data.kind !== 'srm27_nav_debug_recording' || data.version !== 1)
    throw Error('不是 SRM27 调试台录制包');
  // 旧包只有决策黑板的转述。新包缺帧或断流时不能用决策默认值覆盖执行器。
  if (!data.passage && data.decision?.length) {
    data.passage = data.decision.filter(([, v]) => Number.isInteger(v?.passage_phase)).map(([ms, v]) =>
      [ms, {phase: v.passage_phase, lane_index: v.passage_lane, committed: v.passage_committed,
        under_beam: v.passage_under_beam, lower_gimbal_requested: v.passage_lower_gimbal,
        chassis_ready: v.passage_chassis_ready}]);
    data.passageFromDecision = data.passage.length > 0;
  }
  for (const key of ['grid', 'costmap', 'globalGrid']) {
    if (!Array.isArray(data[key])) continue;
    data[key] = data[key]
      .map((row) => {
        if (!Array.isArray(row) || !row[1]) return null;
        const [ms, grid] = row;
        if (grid.values_b64 != null) {
          const decoded = liveGridFromMap(grid);
          return decoded ? [ms, decoded] : null;
        }
        return [ms, grid];
      })
      .filter(Boolean);
  }
  if (mode) data.mode = mode;
  if (!data.mode) data.mode = 'real';
  if (!data.format) data.format = '调试台录制';
  data.live = false;
  return data;
}
function liveEmptyData() {
  const data = {
    name: '实时栈',
    mode: liveState.mode || 'real',
    format: 'ROS 实时',
    events: [],
    topics: [],
    end: 1,
    live: true,
    ready: true,
    track: [],
    distance: [0],
    frame: 'map',
  };
  return data;
}
function setLiveError(error) {
  const text = String(error || '').trim();
  const tail = text.split('\n').filter(Boolean).pop() || '实时数据不可用';
  $('title').textContent = '实时数据';
  $('context').textContent = ('实时　/　' + tail).slice(0, 180);
  $('context').title = text;
}
function buildLiveData(payload) {
  const data = {
    name: '实时栈',
    mode: payload.mode === 'sim' ? 'sim' : 'real',
    session: `${payload.mode}:${payload.session}`,
    host: payload.host,
    launch: payload.launch,
    ulSession: payload.ul_session,
    mapVersion: payload.map_version,
    gapClearance: payload.gap_clearance && {
      ...payload.gap_clearance,
      age_ms: (payload.gap_clearance.age_ms || 0) + (payload.snapshot_age_ms || 0),
    },
    staticTF: payload.tf_static,
    tfAge: payload.tf_age_ms == null ? null : payload.tf_age_ms + (payload.snapshot_age_ms || 0),
    format: 'ROS 实时',
    events: Array.isArray(payload.events) ? payload.events : [],
    topics: Array.isArray(payload.topics) ? payload.topics : [],
    end: Math.max(1, (Number(payload.end) || 0) + (payload.snapshot_age_ms || 0)),
    live: true,
  };
  for (const key of liveDataKeys) {
    const rows = payload[key];
    if (Array.isArray(rows) && rows.length) data[key] = rows;
  }
  return prepare(data);
}
function applyLiveData(data) {
  d = data;
  mode = data.mode;
  liveState.mode = data.mode;
  t = data.end;
  eventIndex = -2;
  $('title').textContent = '实时数据';
  $('context').textContent = `实时　/　${data.mode === 'sim' ? '仿真' : '实车'}　/　ROS 实时`;
  $('context').title = '';
  $('origin').textContent =
    `实时数据 · ${sec(data.end)} s${data.events.length ? ' · ' + data.events.length + ' 条关键事件' : ''}`;
  $('seek').max = data.end;
  $('frame').textContent = data.frame || '';
  drawEventList();
  if (page === 'desk') {
    deskCharts();
  } else if (page === 'tools' && ['speed', 'lio', 'yaw', 'correction', 'paths', 'minco', 'resources', 'cloud'].includes(tool)) {
    showTool(tool);
  }
  render(true);
  if ($('detail').open) {
    const index = rows.findIndex(r => r[0] === $('detailTitle').textContent);
    if (index >= 0) openDetail(index);
    else $('detail').close();
  }
}
async function pollLive() {
  if (liveState.busy || ((document.hidden || view !== 'live') && !teleop.visible())) return;
  liveState.busy = true;
  try {
    const payload = await apiJson('/api/live');
    teleop.feedback(payload);
    updateDisturbance(payload);
    if (document.hidden || view !== 'live') return;
    liveState.error = payload.error || null;
    if (payload.active) {
      liveState.active = true;
      applyLiveData(buildLiveData(payload));
    } else {
      liveState.active = false;
      applyLiveData(buildLiveData({ mode: payload.mode, host: payload.host, launch: payload.launch,
        gap_clearance: payload.gap_clearance, snapshot_age_ms: payload.snapshot_age_ms }));
      if (payload.error) setLiveError(payload.error);
      else {
        $('title').textContent = '实时数据';
        $('context').textContent = '实时　/　等待 ROS 实时数据…';
        $('context').title = '';
      }
    }
  } catch (e) {
    teleop.feedback(null);
    updateDisturbance(null);
    if (document.hidden || view !== 'live') return;
    liveState.active = false;
    liveState.error = e.message;
    applyLiveData(buildLiveData({ mode: liveState.mode }));
    setLiveError(e.message);
  } finally {
    liveState.busy = false;
  }
}
function switchView(next) {
  if (next === view) return;
  if (next === 'live') {
    pause();
    loading++;
    stopLivePolling();
    view = 'live';
    active = null;
    mode = liveState.mode || 'real';
    playbackClock = 'record';
    clockSourceData = clockSimData = clockMap = null;
    d = liveEmptyData();
    t = d.end;
    eventIndex = -2;
    $('title').textContent = '实时数据';
    $('context').textContent = '实时　/　正在连接实时数据…';
    $('context').title = '';
    $('origin').textContent = '实时数据';
    updatePlaybackClockUi();
    $('seek').max = d.end;
    $('frame').textContent = d.frame || '';
    drawEventList('等待实时数据…');
    setPage(page === 'decision' ? page : 'desk');
    updateViewChrome();
    render(true);
    liveState.timer = setInterval(pollLive, 500);
    pollLive();
  } else {
    stopLivePolling();
    view = 'replay';
    updateViewChrome();
    if (page === 'perf') setPage('desk');
    const entry = replayEntry || library[0];
    if (entry) load(entry);
  }
}
function showEvent(i) {
  if (i < 0) {
    $('events').scrollTop = $('events').scrollLeft = 0;
    return;
  }
  const el = $('events').children[i];
  if (!el) return;
  const list = $('events');
  list.scrollTop = el.offsetTop - list.offsetTop - list.clientHeight / 2 + el.offsetHeight / 2;
  list.scrollLeft = el.offsetLeft - list.clientWidth / 2 + el.offsetWidth / 2;
}
function render(scroll = false) {
  if (!d) return;
  if (active) {
    active.cursor = t;
    active.cursorMode = playbackClock;
  }
  $('elapsed').textContent = `${sec(t)} / ${sec(d.end)} s`;
  $('seek').value = t;
  if (page === 'decision') window.renderDecision?.();
  if (page === 'desk') {
    rows = moduleRows();
    const host = $('modules');
    if (host.children.length !== rows.length)
      host.innerHTML = rows
        .map(
          (r, i) =>
            `<button class="module" data-i="${i}"><span><b></b><small></small></span><span></span></button>`,
        )
        .join('');
    rows.forEach(([label, state, cl, sub], i) => {
      const b = host.children[i];
      b.querySelector('b').textContent = label;
      b.querySelector('small').textContent = sub;
      b.lastChild.textContent = state;
      b.lastChild.className = 'status ' + cl;
    });
    const i = lastIndex(d.events);
    if (i !== eventIndex || scroll) {
      $('events').children[eventIndex]?.classList.remove('current');
      $('events').children[i]?.classList.add('current');
      eventIndex = i;
      if (scroll || playing) showEvent(i);
    }
    const loc = sample('loc'),
      reason = sample('mpc')?.[1].stop_reason,
      ev = d.events[i];
    const hint =
      loc && t - loc[0] > (d.live ? 1200 : 250)
        ? '定位状态已陈旧'
        : reason && reason !== 'none' && t - sample('mpc')[0] < 700
          ? reason
          : ev && t - ev[0] < 650 && ['warn', 'bad', 'err'].includes(ev[3])
            ? ev[1]
            : null;
    const failure = d.name === 'smoke/first' && t >= 14020;
    $('state').textContent = failure
      ? '去程超时，往返未通过'
      : hint || (d.track.length ? `轨迹长度 ${fmt(d.distance[lastIndex(d.track)])} m` : '未录制位姿');
    $('state').className = failure ? 'bad' : hint ? 'warn' : 'muted';
    if (view !== 'live') drawMap();
  }
  if (!d.live) all('.plot:not([data-static])').forEach(drawPlot);
  if (page === 'tools') updateTools();
}
function lengthOf(a, start = 0) {
  let n = 0;
  for (let i = 1; i < a.length; i++)
    n += Math.hypot(a[i][start] - a[i - 1][start], a[i][start + 1] - a[i - 1][start + 1]);
  return n;
}
function updateOrigin() {
  if (!$('origin') || !d) return;
  $('origin').textContent =
    `${d.name} · ${sec(d.end)} s${playbackClock === 'sim' ? ` · 仿真时钟 1× · 录制推进率 ${clockMap.recordSpeed.toFixed(2)}×` : ''}${d.decimated ? ' · 内置局部路径按 1/3 抽样' : ''}${d.skipped ? ' · 跳过 ' + d.skipped + ' 条不兼容消息' : ''}${d.gridLimit ? ' · 栅格仅保留前 12 MB' : ''}`;
}
function updatePlaybackClockUi() {
  const select = $('clockMode'), option = $('simClockOption');
  if (!select || !option) return;
  const available = !!clockMap && !d?.live;
  option.disabled = !available;
  option.textContent = '仿真时钟 1×';
  option.title = available
    ? `以 Gazebo 真值中的仿真时间推进回放。该包录制时仿真推进率约 ${clockMap.recordSpeed.toFixed(2)}×。倍速下拉仍可叠加调整。`
    : '仅支持包含足够 Gazebo 真值时间戳的仿真录制。';
  select.value = playbackClock;
}
function switchPlaybackClock(next) {
  if (!d || d.live || !clockMap || !['record', 'sim'].includes(next) || next === playbackClock) return;
  pause();
  t = next === 'sim' ? clockMap.toSimulation(t) : clockMap.toRecording(t);
  playbackClock = next;
  d = next === 'sim' ? clockSimData : clockSourceData;
  t = Math.min(d.end, Math.max(0, Math.round(t)));
  eventIndex = -2;
  if (active) {
    active.cursor = t;
    active.cursorMode = playbackClock;
  }
  $('seek').max = d.end;
  updateOrigin();
  updatePlaybackClockUi();
  drawEventList();
  render(true);
}
function pause() {
  playing = false;
  cancelAnimationFrame(frameId);
  $('play').textContent = '▶';
  $('play').setAttribute('aria-label', '播放');
}
function jump(ms) {
  if (!d || view === 'live') return;
  pause();
  t = Math.min(d.end, Math.max(0, Math.round(ms)));
  if (cam?.overview && page === 'desk' && (t < 8400 || t > 13800)) setView('fit');
  render(true);
}
function animate(now) {
  if (!playing) return;
  if (now - lastTick >= 40) {
    t = Math.min(d.end, t + Math.round((now - lastTick) * parseFloat($('rate').value)));
    lastTick = now;
    if (cam?.overview && t > 13800) setView('fit');
    render();
  }
  if (t >= d.end) pause();
  else frameId = requestAnimationFrame(animate);
}
$('play').onclick = () => {
  if (!d) return;
  if (playing) return pause();
  if (t >= d.end) {
    t = 0;
    setView('fit');
  }
  playing = true;
  lastTick = performance.now();
  $('play').textContent = 'Ⅱ';
  $('play').setAttribute('aria-label', '暂停');
  frameId = requestAnimationFrame(animate);
};
$('seek').oninput = (e) => jump(+e.target.value);
$('clockMode').onchange = (e) => switchPlaybackClock(e.target.value);
$('prev').onclick = () => jump(t - 100);
$('next').onclick = () => jump(t + 100);
$('events').onclick = (e) => {
  if (view === 'live') return;
  const el = e.target.closest('button');
  if (el) jump(d.events[el.dataset.i][0]);
};
$('locate').onclick = () => showEvent(eventIndex);
$('modules').onclick = (e) => {
  const el = e.target.closest('button');
  if (el) openDetail(+el.dataset.i);
};
$('scene').onchange = () => load(library[+$('scene').value]);
all('[data-view]').forEach((el) => (el.onclick = () => switchView(el.dataset.view)));
all('[data-page]').forEach(
  (el) =>
    (el.onclick = () => {
      if (d) setPage(el.dataset.page);
    }),
);
all('dialog .close').forEach((el) => (el.onclick = () => el.closest('dialog').close()));
all('dialog').forEach((el) =>
  el.addEventListener('click', (e) => {
    if (e.target === el) {
      const r = el.getBoundingClientRect();
      if (e.clientX < r.left || e.clientY < r.top || e.clientY > r.bottom || e.clientX > r.right)
        el.close();
    }
  }),
);
function layers() {
  if (view === 'live') return;
  const mark = ([k, title, color, width, topic], check = false) => {
    if (k === 'localBounds' && d.estimatedBounds) {
      title += '（估算）';
      topic = '未录制局部地图，按默认 MINCO 滚动窗口估算';
    }
    const off = !d[k]?.length && !(k === 'localBounds' && d.estimatedBounds);
    const missing = d.live ? '未接收' : '未录制';
    const icon = `<i style="height:${Math.max(2, width * 55)}px;background:${color}"></i>`;
    return check
      ? `<label title="${topic}"><input type="checkbox" data-layer="${k}" ${enabled.has(k) ? 'checked' : ''} ${off ? 'disabled' : ''}>${icon}${title}<small>${off ? missing : width ? width.toFixed(2) + ' m' : '栅格'}</small></label>`
      : `<button data-layer="${k}" title="${topic}${off ? ' · ' + missing : ''}" class="${off || !enabled.has(k) ? 'off' : ''}" ${off ? 'disabled' : ''}>${icon}${title}${off ? ' · 无' : ''}</button>`;
  };
  $('legend').innerHTML = layerDefs
    .filter((x, i) => i < 4 || (enabled.has(x[0]) && (d[x[0]] || (x[0] === 'localBounds' && d.estimatedBounds))))
    .map((x) => mark(x))
    .join('');
  $('layers').innerHTML =
    layerDefs.map((x) => mark(x, true)).join('') +
    `<small>膨胀层：全局紫色、局部青色。${d.estimatedBounds ? '未录制局部地图，虚线框仅示意默认 14 × 14 m 窗口。' : '虚线框按录制的局部栅格范围绘制。'}</small>`;
}
function toggleLayer(e) {
  const el = e.target.closest('[data-layer]');
  if (!el || el.disabled) return;
  const k = el.dataset.layer;
  enabled.has(k) ? enabled.delete(k) : enabled.add(k);
  layers();
  drawMap();
}
$('legend').onclick = toggleLayer;
$('layers').onchange = toggleLayer;
$('toggleLayers').onclick = () => ($('layers').hidden = !$('layers').hidden);
const images = {};
for (const [k, [url]] of Object.entries(REF.maps)) {
  const img = new Image();
  images[k] = img;
  img.onload = () => {
    if (d) drawMap();
  };
  img.src = url;
}
function canvas(el) {
  const w = el.clientWidth,
    h = el.clientHeight;
  if (!w || !h) return;
  const ratio = Math.min(devicePixelRatio, 2);
  if (el.width !== Math.round(w * ratio) || el.height !== Math.round(h * ratio)) {
    el.width = Math.round(w * ratio);
    el.height = Math.round(h * ratio);
  }
  const c = el.getContext('2d');
  c.setTransform(ratio, 0, 0, ratio, 0, 0);
  c.clearRect(0, 0, w, h);
  return [c, w, h];
}
function fitPoints(points, w, h, pad = 0.8) {
  let l = Infinity,
    r = -Infinity,
    b = Infinity,
    u = -Infinity;
  for (const [x, y] of points) {
    if (Number.isFinite(x) && Number.isFinite(y)) {
      l = Math.min(x, l);
      r = Math.max(x, r);
      b = Math.min(y, b);
      u = Math.max(y, u);
    }
  }
  if (!Number.isFinite(l)) return { x: 0, y: 0, s: 40 };
  return {
    x: (l + r) / 2,
    y: (b + u) / 2,
    s: Math.max(0.25, Math.min(440, (w - 30) / (r - l + pad * 2), (h - 32) / (u - b + pad * 2))),
  };
}
function setView(next) {
  if (!d) return;
  if (view === 'live') return;
  const w = $('map').clientWidth || 700,
    h = $('map').clientHeight || 420;
  following = next === 'follow';
  const points = d.track.map((r) => r.slice(1));
  for (const row of d.plan || []) if (row[2] === d.frame) for (const pt of row[1]) points.push(pt);
  if (!points.length) for (const pt of pathAt('local')) points.push(pt);
  if (!points.length && d.grid?.length) points.push(...gridCorners(d.grid[0][1], 0));
  if (enabled.has('localBounds')) {
    for (const [ms, g] of d.localBounds || []) points.push(...gridCorners(g, ms));
    const estimate = d.estimatedBounds && localWindow();
    if (estimate) points.push(...gridCorners(estimate, t));
  }
  cam =
    next === 'corner'
      ? { x: -11.45, y: 13.25, s: Math.min(w / 10, h / 7.6), overview: true }
      : fitPoints(points, w, h, mode === 'real' ? 0.58 : 0.78);
  if (following) {
    const g = enabled.has('localBounds') && (localWindow() || d.localBounds?.[0]?.[1]);
    if (g) {
      const angle = gridTransform(g, t)?.[3] || 0;
      const c = Math.abs(Math.cos(angle)), s = Math.abs(Math.sin(angle));
      cam.s = Math.min((w - 40) / ((g.w * c + g.h * s) * g.res), (h - 55) / ((g.h * c + g.w * s) * g.res));
    } else cam.s = Math.min(w, h) / 6;
  }
  drawMap();
}
function zoom(f, x = $('map').clientWidth / 2, y = $('map').clientHeight / 2) {
  if (!cam) return;
  cam.overview = false;
  const s = cam.s;
  cam.s = Math.max(0.25, Math.min(900, cam.s * f));
  cam.x += (x - $('map').clientWidth / 2) * (1 / s - 1 / cam.s);
  cam.y -= (y - $('map').clientHeight / 2) * (1 / s - 1 / cam.s);
  drawMap();
}
$('plus').onclick = () => zoom(1.4);
$('minus').onclick = () => zoom(1 / 1.4);
$('fit').onclick = () => setView('fit');
$('follow').onclick = () => {
  if (following) {
    following = false;
    drawMap();
  } else setView('follow');
};
$('map').onwheel = (e) => {
  e.preventDefault();
  zoom(e.deltaY < 0 ? 1.16 : 1 / 1.16, e.offsetX, e.offsetY);
};
$('map').onpointerdown = (e) => {
  if (!cam) return;
  $('layers').hidden = true;
  drag = [e.clientX, e.clientY, cam.x, cam.y];
  $('map').setPointerCapture(e.pointerId);
};
$('map').onpointermove = (e) => {
  if (!drag) return;
  cam.overview = false;
  following = false;
  cam.x = drag[2] - (e.clientX - drag[0]) / cam.s;
  cam.y = drag[3] + (e.clientY - drag[1]) / cam.s;
  drawMap();
};
$('map').onlostpointercapture = () => (drag = null);
function poly(c, points, X, Y, color, width, dash = []) {
  if (!points?.length) return;
  c.beginPath();
  c.setLineDash(dash);
  c.lineWidth = width;
  c.lineJoin = c.lineCap = 'round';
  c.strokeStyle = color;
  for (const [x, y] of points) c.lineTo(X(x), Y(y));
  c.stroke();
  c.setLineDash([]);
}
function localWindow() {
  if (!d.estimatedBounds) return sample('localBounds')?.[1];
  const pose = sample('track');
  if (!pose) return null;
  // simulation/current/nav2_params_srm_minco 与 real/current/..._minco_fakeyaw 默认均为 14 m。
  const angle = tf(d, t)?.[3] || 0;
  const [x, y] = project(-7, -7, [t, pose[1], pose[2], angle]);
  return { frame: d.frame, w: 14, h: 14, res: 1, a: [x, y, angle] };
}
function gridTransform(g, ms) {
  const tr = g.frame === 'odom' && d.frame === 'map' && tf(d, ms);
  if (g.frame !== d.frame && !tr) return null;
  const [x, y] = tr ? project(g.a[0], g.a[1], tr) : g.a;
  return [ms, x, y, (g.a[2] || 0) + (tr ? tr[3] : 0)];
}
function gridCorners(g, ms) {
  const transform = gridTransform(g, ms), w = g.w * g.res, h = g.h * g.res;
  return transform ? [[0, 0], [w, 0], [w, h], [0, h]].map(([x, y]) => project(x, y, transform)) : [];
}
const gridCache = new WeakMap();
function raster(grid, key) {
  if (gridCache.has(grid)) return gridCache.get(grid);
  const el = document.createElement('canvas');
  el.width = grid.w;
  el.height = grid.h;
  const c = el.getContext('2d'),
    pix = c.createImageData(el.width, el.height);
  grid.values.forEach((v, i) => {
    const dst = ((grid.h - 1 - Math.floor(i / grid.w)) * grid.w + (i % grid.w)) * 4;
    pix.data.set(
      key === 'grid'
        ? v === 255
          ? [0, 0, 0, 0]
          : v >= 65
            ? [68, 88, 103, 255]
            : [248, 251, 254, 255]
        : v === 255 || !v
          ? [0, 0, 0, 0]
          : v >= 99 ? [34, 59, 82, 220]
            : key === 'costmap' ? [0, 152, 181, 38 + v] : [132, 79, 192, 30 + v],
      dst,
    );
  });
  c.putImageData(pix, 0, 0);
  gridCache.set(grid, el);
  return el;
}
function drawMap() {
  if (!cam || !d || page !== 'desk') return;
  if (view === 'live') return;
  const a = canvas($('map'));
  if (!a) return;
  const [c, w, h] = a,
    pose = sample('track');
  $('follow').classList.toggle('on', following);
  if (following && pose) {
    cam.x = pose[1];
    cam.y = pose[2];
  }
  const scale = cam.s,
    X = (x) => w / 2 + (x - cam.x) * scale,
    Y = (y) => h / 2 - (y - cam.y) * scale;
  c.fillStyle = '#d6e1e9';
  c.fillRect(0, 0, w, h);
  c.imageSmoothingEnabled = false;
  if (d.mapName && images[d.mapName].complete) {
    const [, x, y, m, n] = REF.maps[d.mapName];
    c.drawImage(images[d.mapName], X(x), Y(y + n), m * scale, n * scale);
  }
  const noTF = [];
  for (const k of ['grid', 'globalGrid', 'costmap', 'localBounds']) {
    if (k !== 'grid' && !enabled.has(k)) continue;
    const g = k === 'localBounds' ? localWindow() : sample(k)?.[1];
    if (!g) continue;
    const transform = gridTransform(g, t);
    if (!transform) {
      noTF.push(layerDefs.find(([key]) => key === k)?.[1] || '地图');
      continue;
    }
    const [, x, y, angle] = transform, gw = g.w * g.res, gh = g.h * g.res;
    c.save();
    c.translate(X(x), Y(y));
    c.rotate(-angle);
    if (k === 'localBounds') {
      c.setLineDash([7, 4]);
      c.strokeStyle = c.fillStyle = '#006477';
      c.lineWidth = 1.8;
      c.strokeRect(0, -gh * scale, gw * scale, gh * scale);
      c.font = 'bold 12px system-ui';
      c.fillText(`局部${d.estimatedBounds ? '（估算）' : ''} ${fmt(gw, 1)} × ${fmt(gh, 1)} m`, 4, -gh * scale - 5);
    } else c.drawImage(raster(g, k), 0, -gh * scale, gw * scale, gh * scale);
    c.restore();
  }
  const step =
    [0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50, 100, 200, 500].find((x) => scale * x >= 38) || 1000;
  c.beginPath();
  for (let x = X(0) % (step * scale); x < w; x += step * scale) {
    c.moveTo(x, 0);
    c.lineTo(x, h);
  }
  for (let y = Y(0) % (step * scale); y < h; y += step * scale) {
    c.moveTo(0, y);
    c.lineTo(w, y);
  }
  c.strokeStyle = '#47638022';
  c.lineWidth = 1;
  c.stroke();
  for (const i of [3, 0, 1, 2, 4, 5]) {
    const [k, title, col, width] = layerDefs[i];
    if (!enabled.has(k)) continue;
    const pts = k === 'track' ? d.track.slice(0, lastIndex(d.track) + 1).map((r) => r.slice(1)) : pathAt(k);
    const row = sample(k);
    if (k !== 'track' && row && row[2] !== d.frame && !(row[2] === 'odom' && tf(d, t))) noTF.push(title);
    poly(
      c,
      pts,
      X,
      Y,
      col,
      Math.max(width * scale, [1.5, 3, 5, 2.4, 1.6, 1.7][i]),
      k === 'track' ? [5, 4] : [],
    );
  }
  const target = sample('goal')?.slice(1) || pathAt('plan').at(-1);
  function dot(x, y, r, col) {
    c.beginPath();
    c.arc(X(x), Y(y), r, 0, Math.PI * 2);
    c.fillStyle = col;
    c.fill();
    c.strokeStyle = 'white';
    c.lineWidth = 2;
    c.stroke();
  }
  if (target) dot(...target, 6, '#e04f36');
  if (pose) {
    const [, x, y, yaw] = pose;
    dot(x, y, Math.max(8, Math.min(scale * 0.25, 19)), '#008373');
    c.save();
    c.translate(X(x), Y(y));
    c.rotate(-yaw);
    c.beginPath();
    c.moveTo(6, 0);
    c.lineTo(-4, 4);
    c.lineTo(-2, 0);
    c.lineTo(-4, -4);
    c.fillStyle = 'white';
    c.fill();
    c.restore();
  }
  $('coords').textContent = pose
    ? `X ${fmt(pose[1])}   Y ${fmt(pose[2])}   Z ${fmt(pose[6], 3)} m   ${fmt(deg(pose[3]), 1)}°`
    : '尚无可用位姿';
  $('mapHint').textContent = noTF.length
    ? noTF.join('、') + ' 缺少坐标变换'
    : !d.track.length && !d.plan && !d.local && !d.grid && !d.localBounds
      ? '未录制地图或轨迹'
      : pose && t - pose[0] > 600
        ? '显示上次位姿'
        : pose && (X(pose[1]) < 0 || X(pose[1]) > w || Y(pose[2]) < 0 || Y(pose[2]) > h)
          ? '车辆在视野外，点「全程」或「跟随」'
          : '';
  c.fillStyle = '#314f64';
  c.font = '12px system-ui';
  c.fillText(step + ' m', 17, h - 22);
  c.fillRect(17, h - 16, step * scale, 2);
}
function pauseResize() {
  if (!d) return;
  drawMap();
  all('.plot').forEach(drawPlot);
  if (page === 'tools' && tool === 'overlay') drawOverlay();
}
window.addEventListener('resize', pauseResize);
// Only accepted telemetry event fields are retained. No ROS messages are published.
function telemetry(text, name, mode) {
  const data = { name, mode, format: '验收遥测 · 相对记录起点', events: [], topics: [], end: 0 };
  let origin,
    prevReason,
    points = 0,
    number = 0;
  const add = (k, ...fields) => {
    if (++number > 350000) throw Error('采样量过大');
    (data[k] ??= []).push([time, ...fields]);
  };
  let time;
  const vector = (v, n) => Array.isArray(v) && v.length >= n && v.slice(0, n).every(Number.isFinite);
  for (const line of text.split('\n')) {
    if (!line.trim()) continue;
    const e = JSON.parse(line);
    if (!Number.isFinite(e.sim) || e.sim <= 0) continue;
    origin ??= e.sim;
    time = Math.round((e.sim - origin) * 1000);
    if (time < 0) continue;
    data.end = Math.max(data.end, time);
    if (e.event === 'truth' && vector([e.x, e.y, e.yaw], 3)) {
      add('truth', e.x, e.y, e.yaw, 'map', null, Number.isFinite(e.z) ? e.z : null);
      if (vector(e.actual_vel, 2)) add('truthVel', ...e.actual_vel.slice(0, 2), null, e.speed);
    } else if (e.event === 'map_pose' && vector(e.xy, 2))
      add('odom', ...e.xy.slice(0, 2), e.yaw ?? null, 'map', null, Number.isFinite(e.z) ? e.z : null);
    else if (e.event === 'command' && vector(e.velocity, 3)) {
      const k = new Map([
        ['cmd_vel_sim', 'sim'],
        ['cmd_vel_chassis', 'chassis'],
        ['cmd_vel_nav_fake', 'fake'],
        ['cmd_vel_nav_body', 'body'],
      ]).get(e.topic);
      if (k) add(k, ...e.velocity.slice(0, 3));
    } else if (e.event === 'localization_state')
      add(
        'loc',
        String(e.status),
        String(e.pose_trusted),
        e.epoch,
        e.reason,
        e.tf_frozen,
        e.generation,
        e.pose_revision,
        e.estimator_failure_count,
      );
    else if (e.event === 'status' && ['navigate_to_pose', 'navigate_through_poses'].includes(e.action) && Number.isInteger(e.state))
      add('nav', e.state, e.action, e.goal_id);
    else if (e.event === 'zlio_frame') add('matches', e.matches, +e.lidar_updated, e.epoch);
    else if (e.event === 'cloud' && Number.isFinite(e.points)) {
      const k = new Map([
        ['terrain_map', 'terrain'],
        ['raw', 'raw'],
        ['registered', 'registered'],
        ['sensor_scan', 'scan'],
      ]).get(e.name);
      if (k) add(k, e.points);
    } else if (['controller', 'planner'].includes(e.event) && e.values) {
      const v = Object.fromEntries(
        Object.entries(e.values).filter(([, v]) => ['number', 'string', 'boolean'].includes(typeof v)),
      );
      add(e.event === 'controller' ? 'mpc' : 'planner', v);
      if (e.event === 'controller' && v.stop_reason !== prevReason) {
        prevReason = v.stop_reason;
        if (prevReason && prevReason !== 'none') data.events.push([time, '控制状态', prevReason, 'warn']);
      }
    } else if (
      ['goal_sent', 'plan'].includes(e.event) &&
      Array.isArray(e.points) &&
      e.points.length &&
      e.points.every((p) => vector(p, 2))
    ) {
      points += e.points.length;
      if (points > 600000) throw Error('路径点过多');
      if (e.event === 'goal_sent') {
        add('goal', ...e.points.at(-1).slice(0, 2));
        data.events.push([time, '发出导航目标', e.points.at(-1).slice(0, 2).join(', '), 'info']);
      } else add('plan', e.points, 'map');
    }
  }
  if (!number || !data.end) throw Error('未读到项目遥测，请使用 telemetry.jsonl 或 telemetry.jsonl.gz');
  for (const a of Object.values(data)) if (Array.isArray(a)) a.sort((x, y) => x[0] - y[0]);
  return data;
}
async function readFile(file, kind) {
  if (file.size > 128 * 1024 * 1024) throw Error('超过 128 MiB，请先切分');
  if (/\.json$/i.test(file.name)) {
    const text = await file.text();
    let data;
    try {
      data = JSON.parse(text);
    } catch {
      throw Error('调试台录制 JSON 解析失败');
    }
    return normalizeDebugRecording(data, kind);
  }
  if (!/\.(?:db3|jsonl|jsonl\.gz)$/i.test(file.name))
    throw Error('目前支持 .db3、.jsonl、.jsonl.gz 和调试台 .json');
  // The SQL heap lives only for this import. A timed-out worker is discarded.
  const src =
    `let initSqlJsPromise;const initSqlJs=${initSqlJs.toString()};${readBag}\n${unzip}\n${telemetry}\n` +
    `
 self.onmessage=async({data:{file,kind,wasm}})=>{try{
  const bytes=new Uint8Array(await file.arrayBuffer());let data;
  if(/\\.db3$/i.test(file.name)){
   if(new TextDecoder().decode(bytes.slice(0,15))!=='SQLite format 3')throw Error('不是 SQLite3 回放包');
   const sql=await initSqlJs({wasmBinary:Uint8Array.from(atob(wasm),c=>c.charCodeAt(0))});
   data=readBag(sql,bytes,file.name,kind);
  }else data=telemetry(/\\.gz$/i.test(file.name)?await unzip(bytes):new TextDecoder().decode(bytes),file.name,kind);
  postMessage({data});
 }catch(e){postMessage({error:e.message||String(e)})}}`;
  return new Promise((resolve, reject) => {
    const url = URL.createObjectURL(new Blob([src], { type: 'text/javascript' })),
      worker = new Worker(url);
    const timeout = setTimeout(() => done(null, '解析超时，请截取较短片段'), 45000);
    function done(data, error) {
      clearTimeout(timeout);
      worker.terminate();
      URL.revokeObjectURL(url);
      if (error) reject(Error(error));
      else resolve(data);
    }
    worker.onmessage = (e) => done(e.data.data, e.data.error);
    worker.onerror = (e) => done(null, e.message || '本地解析失败');
    worker.postMessage({ file, kind, wasm: sqliteWasm });
  });
}
function listBags() {
  $('libraryList').innerHTML = library
    .map((e, i) => ({ e, i }))
    .filter(({ e }) => !e.serverId)
    .map(
      ({ e, i }) =>
        `<div class="pack"><button data-open="${i}">${esc(e.title)}<small>${e.mode === 'sim' ? '仿真' : '实车'} · ${sec(e.end)} s · ${e.raw ? '内置示例' : '本地导入'}</small></button>${e === active ? '<small>当前</small>' : ''}${e.raw ? '' : `<button data-remove="${i}" class="plain" title="仅从本页移除，保留本地文件">移除</button>`}</div>`,
    )
    .join('');
}
$('libraryList').onclick = (e) => {
  const b = e.target.closest('button');
  if (!b) return;
  if (b.dataset.open !== undefined) {
    $('library').close();
    if (page !== 'perf') setPage('desk');
    load(library[+b.dataset.open]);
  } else {
    const removed = library[+b.dataset.remove];
    if (removed && !removed.raw && !removed.serverId) removeReplayEntry(removed);
  }
};
$('openBag').onclick = () => {
  pause();
  $('importMode').value = mode;
  listBags();
  if ($('serverList')) $('serverList').innerHTML = '<div class="empty">正在读取服务端录制…</div>';
  $('library').showModal();
  refreshServerRecordings();
};
let busy = false;
async function importFiles(files) {
  if (busy || !files.length) return;
  busy = true;
  $('files').disabled = true;
  const kind = $('importMode').value,
    results = [];
  let first = null;
  try {
    for (const file of files) {
      $('progress').textContent = '正在本地解析 ' + file.name + ' …';
      if (library.filter((e) => !e.raw && !e.serverId).length >= 4) {
        results.push('本地包已满，请移除后再导入');
        break;
      }
      try {
        const data = await readFile(file, kind);
        const entry = {
          data,
          title: file.name,
          mode: kind,
          end: data.end,
          start: data.local?.[0]?.[0] ?? data.odom?.[0]?.[0] ?? 0,
        };
        library.push(entry);
        first ??= entry;
        results.push(
          `${file.name} · ${sec(data.end)} s${data.skipped ? ' · 跳过 ' + data.skipped + ' 条不兼容消息' : ''}`,
        );
      } catch (e) {
        results.push(file.name + '：' + e.message);
      }
    }
    if (first && $('library').open) {
      if (page !== 'perf') setPage('desk');
      await load(first);
      if (files.length === 1) $('library').close();
    }
  } finally {
    busy = false;
    $('files').disabled = false;
    $('files').value = '';
    $('progress').textContent = results.join('\n');
    listBags();
  }
}
$('files').onchange = (e) => importFiles([...e.target.files]);
$('drop').ondragover = (e) => {
  e.preventDefault();
  $('drop').classList.add('drag');
};
$('drop').ondragleave = () => $('drop').classList.remove('drag');
$('drop').ondrop = (e) => {
  e.preventDefault();
  $('drop').classList.remove('drag');
  importFiles([...e.dataTransfer.files]);
};

// Live recording -> temporary replay package -> explicit save/download.
let serverActionBusy = false;

function serverRecordingLabel(rec) {
  const saved = rec.saved ? '已保存' : '待保存';
  return `${rec.mode === 'sim' ? '仿真' : '实车'} · ${sec(Number(rec.end) || 0)} s · ${saved}${rec.truncated ? ' · 数据已截断' : ''}`;
}

function renderServerRecordings(error) {
  const box = $('serverList');
  if (!box) return;
  if (error) {
    box.innerHTML = `<div class="empty">${esc('读取服务端录制失败：' + error)}</div>`;
    return;
  }
  if (!serverRecordings.length) {
    box.innerHTML = '<div class="empty">还没有服务端录制；在“实时”视图点“开始录制”即可生成。</div>';
    return;
  }
  box.innerHTML = serverRecordings
    .map((rec) => {
      const id = esc(rec.id);
      const title = esc(rec.title || rec.id);
      const actions = rec.saved
        ? `<button data-server-download="${id}" class="plain">下载</button><button data-server-delete="${id}" class="plain danger">删除</button>`
        : `<button data-server-save="${id}" class="plain">保存</button><button data-server-discard="${id}" class="plain">丢弃</button>`;
      return `<div class="pack"><button data-server-open="${id}">${title}<small>${esc(serverRecordingLabel(rec))}</small></button><div class="flex">${actions}</div></div>`;
    })
    .join('');
}

async function refreshServerRecordings() {
  try {
    const j = await apiJson('/api/recordings');
    serverRecordings.splice(
      0,
      serverRecordings.length,
      ...(Array.isArray(j.recordings) ? j.recordings : []),
    );
    for (const rec of serverRecordings) {
      const entry = library.find((e) => e.serverId === rec.id);
      if (!entry) continue;
      entry.title = rec.title || entry.title;
      entry.mode = rec.mode || entry.mode;
      entry.end = rec.end ?? entry.end;
      entry.saved = !!rec.saved;
      entry.truncated = !!rec.truncated;
    }
    renderServerRecordings();
    updateRecordingBar();
    return true;
  } catch (e) {
    renderServerRecordings(e.message);
    return false;
  }
}

function ensureServerEntry(rec) {
  let entry = library.find((e) => e.serverId === rec.id);
  if (!entry) {
    entry = {
      title: rec.title || '实时录制',
      mode: rec.mode || 'real',
      end: rec.end ?? 1,
      start: 0,
      serverId: rec.id,
      saved: !!rec.saved,
      truncated: !!rec.truncated,
    };
    library.push(entry);
  } else {
    entry.title = rec.title || entry.title;
    entry.mode = rec.mode || entry.mode;
    entry.end = rec.end ?? entry.end;
    entry.saved = !!rec.saved;
    entry.truncated = !!rec.truncated;
  }
  return entry;
}

async function openServerRecording(id) {
  const rec = serverRecordings.find((r) => r.id === id);
  if (!rec) return;
  const entry = ensureServerEntry(rec);
  if ($('library').open) $('library').close();
  if (page === 'tools') setPage('desk');
  try {
    await load(entry);
  } catch (e) {
    alert('读取服务端录制失败：' + e.message);
  }
}

async function saveServerRecording(id) {
  const j = await apiJson('/api/recordings/save', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ id }),
  });
  let rec = serverRecordings.find((r) => r.id === id);
  if (rec) Object.assign(rec, j, { saved: true });
  else serverRecordings.push({ ...j, saved: true });
  for (const entry of library.filter((e) => e.serverId === id)) {
    entry.title = j.title || entry.title;
    entry.mode = j.mode || entry.mode;
    entry.end = j.end ?? entry.end;
    entry.saved = true;
    entry.truncated = !!j.truncated;
  }
  renderServerRecordings();
  updateRecordingBar();
  return j;
}

async function removeServerRecording(id, saved) {
  await apiJson(saved ? '/api/recordings/delete' : '/api/recordings/discard', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ id }),
  });
  for (let i = serverRecordings.length - 1; i >= 0; i--) {
    if (serverRecordings[i].id === id) serverRecordings.splice(i, 1);
  }
  renderServerRecordings();
  const entry = library.find((item) => item.serverId === id);
  if (entry) await removeReplayEntry(entry);
}

async function removeReplayEntry(entry) {
  const index = library.indexOf(entry);
  if (index < 0 || entry.raw) return;
  library.splice(index, 1);
  if (remembered[entry.mode] === entry) delete remembered[entry.mode];
  if (replayEntry === entry) replayEntry = null;
  if (review.baseline === entry) review.baseline = null;
  if (entry.serverId && new URLSearchParams(location.search).get('decision') === entry.serverId) {
    history.replaceState(null, '', '?decision');
  }
  if (active === entry) {
    active = null;
    if (library.length) {
      if (page !== 'desk') setPage('desk');
      await load(library[0]);
    }
  } else {
    rebuildSceneOptions(active);
    if (page === 'perf') performancePage();
    if (page === 'tools' && tool === 'overlay') showTool(tool);
  }
  listBags();
  updateRecordingBar();
}

async function handleRecordedPackage(meta) {
  if (!meta || !meta.id) return;
  const entry = ensureServerEntry(meta);
  if (!serverRecordings.some((r) => r.id === meta.id)) {
    serverRecordings.push({ ...meta, saved: false });
    renderServerRecordings();
  }
  if (page !== 'desk' && page !== 'decision') setPage('desk');
  try {
    await load(entry);
  } catch (e) {
    alert('回放实时录制失败：' + e.message);
  }
}

function recordStatusActive() {
  return ['starting', 'recording', 'stopping'].includes(recordApi.status?.state);
}

function updateRecordChrome() {
  const btn = $('recordToggle');
  if (!btn) return;
  const state = recordApi.status?.state || 'idle';
  const active = recordStatusActive();
  const live = view === 'live';
  btn.hidden = !(live || active);
  btn.classList.toggle('recording', active);
  btn.disabled = !!recordApi.busy || recordApi.connected === false;
  if (recordApi.busyAction === 'start') btn.textContent = '正在启动录制…';
  else if (recordApi.busyAction === 'stop' || state === 'stopping') btn.textContent = '正在生成回放包…';
  else if (state === 'recording') {
    const ms = Number(recordApi.status?.duration_ms) || 0;
    btn.textContent = `● 停止录制 ${fmt(ms / 1000, 1)} s`;
  } else if (state === 'starting') btn.textContent = '正在连接实时采集器…';
  else btn.textContent = '开始录制';
  btn.title =
    state === 'error'
      ? recordApi.status?.error || '启动服务：录制失败'
      : recordApi.status?.truncated
        ? '录制已达数据上限，后续数据未写入'
        : '录制当前实时导航数据为调试台回放包';
}

function updateRecordingBar() {
  const bar = $('recordingBar');
  if (!bar) return;
  const show = view === 'replay' && (page === 'desk' || (page === 'decision' && !active?.saved))
    && !!active?.serverId && !(active.saved && recordingBarDismissed);
  bar.hidden = !show;
  if (!show) return;
  const pending = !active.saved;
  bar.classList.toggle('saved', !pending);
  let text = `${pending ? '未保存的实时录制' : '已保存的实时录制'}：${active.title || active.serverId}`;
  if (active.truncated) text += '（数据达到录制上限，后续数据未写入）';
  $('recordingBarText').textContent = text;
  $('dismissRecordingBar').hidden = pending;
  $('saveRecording').hidden = !pending;
  $('discardRecording').hidden = !pending;
  $('downloadRecording').hidden = pending;
}

async function refreshRecordStatus() {
  try {
    const status = await apiJson('/api/record/status');
    recordApi.status = status;
    recordApi.connected = true;
    updateRecordChrome();
    return status;
  } catch (e) {
    recordApi.connected = false;
    updateRecordChrome();
    return null;
  }
}

async function startLiveRecording() {
  if (recordApi.busy) return;
  recordApi.busy = true;
  recordApi.busyAction = 'start';
  updateRecordChrome();
  try {
    const status = await apiJson('/api/record/start', { method: 'POST' });
    recordApi.status = status;
    recordApi.connected = true;
  } catch (e) {
    alert('启动实时录制失败：' + e.message);
  } finally {
    recordApi.busy = false;
    recordApi.busyAction = null;
    await refreshRecordStatus();
  }
}

async function stopLiveRecording() {
  if (recordApi.busy) return;
  recordApi.busy = true;
  recordApi.busyAction = 'stop';
  updateRecordChrome();
  try {
    const meta = await apiJson('/api/record/stop', { method: 'POST' });
    if (recordApi.status) recordApi.status = { ...recordApi.status, state: 'stopped' };
    recordApi.busyAction = null;
    updateRecordChrome();
    await handleRecordedPackage(meta);
  } catch (e) {
    alert('停止实时录制失败：' + e.message);
  } finally {
    recordApi.busy = false;
    recordApi.busyAction = null;
    await refreshRecordStatus();
  }
}

$('recordToggle').onclick = async () => {
  if (recordApi.busy) return;
  if (recordStatusActive() || recordApi.busyAction === 'stop') {
    if (recordApi.status?.state === 'starting' || recordApi.status?.state === 'stopping') return;
    await stopLiveRecording();
  } else {
    await startLiveRecording();
  }
};

$('dismissRecordingBar').onclick = () => {
  recordingBarDismissed = true;
  updateRecordingBar();
};

$('saveRecording').onclick = async () => {
  if (!active?.serverId || serverActionBusy) return;
  serverActionBusy = true;
  try {
    await saveServerRecording(active.serverId);
  } catch (e) {
    alert('保存录制失败：' + e.message);
  } finally {
    serverActionBusy = false;
    updateRecordingBar();
  }
};

$('downloadRecording').onclick = () => {
  if (!active?.serverId || !active.saved) return;
  location.href = '/api/recordings/download?id=' + encodeURIComponent(active.serverId);
};

$('discardRecording').onclick = async () => {
  if (!active?.serverId || active.saved || serverActionBusy) return;
  if (!confirm('丢弃这段尚未保存的实时录制？')) return;
  serverActionBusy = true;
  try {
    await removeServerRecording(active.serverId, false);
  } catch (e) {
    alert('丢弃录制失败：' + e.message);
  } finally {
    serverActionBusy = false;
    updateRecordingBar();
  }
};

$('serverList').onclick = async (e) => {
  const b = e.target.closest('button');
  if (!b) return;
  if (b.dataset.serverOpen) {
    await openServerRecording(b.dataset.serverOpen);
    return;
  }
  if (b.dataset.serverDownload) {
    location.href = '/api/recordings/download?id=' + encodeURIComponent(b.dataset.serverDownload);
    return;
  }
  if (serverActionBusy) return;
  if (b.dataset.serverDiscard && !confirm('丢弃这段尚未保存的实时录制？')) return;
  const id = b.dataset.serverDelete;
  if (id) {
    const rec = serverRecordings.find((r) => r.id === id && r.saved);
    if (!rec || !confirm(`确定永久删除服务端录制「${rec.title || id}」？\n将同时删除回放包和元数据，无法恢复。已下载的文件不受影响。`)) return;
  }
  serverActionBusy = true;
  try {
    if (b.dataset.serverSave) await saveServerRecording(b.dataset.serverSave);
    else if (b.dataset.serverDiscard) await removeServerRecording(b.dataset.serverDiscard, false);
    else if (id) await removeServerRecording(id, true);
  } catch (e) {
    alert('服务端录制操作失败：' + e.message);
  } finally {
    serverActionBusy = false;
  }
};

// Local launch control plane. The browser sends structured options to nav_debug_server.py.
const launchApi = { status: null, connected: null, options: null, poll: null };
let launchPcdMapKey = null;
let launchBehaviorMapKey = null;
const launchOptionLabels = {
  legacy: '老哨兵',
  cos: 'COS 哨兵',
  dongshao: '洞哨',
  zlio: 'ZLIO',
  point_lio: 'Point-LIO',
  none: '无 / 静态 map→odom',
  small_gicp: 'small_gicp',
  zloc_backend: 'Z-Localization backend',
  theta_star: 'Theta*',
  yastar: 'YAstar',
  minimum_snap: 'Minimum Snap',
  minco_mpc: 'MINCO + MPC',
  pid_pursuit: 'PID Pursuit（OmniPidPursuitController）',
  prior: '先验约束',
  loop: '回环优化',
  uwb: 'UWB 融合',
  prior_loop: '先验 + 回环',
};
const smootherLabels = { minimum_snap: 'Minimum Snap', none: '不使用（关闭）' };
const optimizationLabels = {
  none: '无',
  prior: '先验约束',
  loop: '回环优化',
  uwb: 'UWB 融合',
  prior_loop: '先验 + 回环',
};
const mapLabels = {
  '202to227': '202→227',
  '219_1121': '219_1121',
  '227_0916': '227_0916',
  '227_1006': '227_1006',
  '227_1113pro': '227_1113pro',
  '227_1116_remap': '227_1116_remap',
  rmul_2027: 'RMUL 2027',
  rmuc_2027: 'RMUC 2027',
  rmuc_2024: 'RMUC 2024',
  rmuc_2025: 'RMUC 2025',
  rmuc_2025_tunnel: 'RMUC 2025 Tunnel',
  rmul_2024: 'RMUL 2024',
  rmul_2025: 'RMUL 2025',
  rmul_slalom: 'RMUL Slalom',
  rmul_slalom_tunnel: 'RMUL Slalom Tunnel',
  '227to219_1125': '227→219 走廊',
  srm_empty: 'SRM Empty',
  srm_site_01: 'SRM Site 01',
};
let launchRender = () => {};

async function apiJson(url, options) {
  const res = await fetch(url, { cache: 'no-store', ...options });
  let data = null;
  try {
    data = await res.json();
  } catch {}
  if (!res.ok) throw Error(data?.error || `请求失败（HTTP ${res.status}）`);
  return data;
}

function launchShortState(j) {
  if (!j) return '未连接';
  if (j.state === 'running') return '运行中';
  if (j.state === 'stopping') return '正在停止';
  if (j.state === 'error') return '启动失败';
  return '空闲';
}

function launchDetailText(j, connected) {
  if (!connected) return '未连接本机启动服务：请在仓库根目录运行 ./nav_debug/start_nav_debug.sh';
  if (!j) return '已连接本机启动服务。';
  if (j.state === 'running') {
    const posture = j.config?.robot_model === 'dongshao' ? ' · 姿态随过洞状态切换' : '';
    return `运行中：${launchOptionLabels[j.config?.robot_model] || '未指定模型'}${posture} · PID ${j.pid ?? '—'}${j.started_at ? ' · 启动于 ' + new Date(j.started_at * 1000).toLocaleTimeString() : ''}`;
  }
  if (j.state === 'stopping') return '正在停止并清理进程…';
  if (j.state === 'error') return j.error || '上次启动失败，请查看终端日志。';
  return '已连接本机启动服务，当前没有运行中的任务。';
}

const disturbance = { info: null, busy: false, error: '' };

function updateDisturbance(payload) {
  const row = payload?.disturbance?.at(-1);
  const age = row && payload.end - row[0] + (payload.snapshot_age_ms || 0);
  disturbance.info = row && payload?.active && age >= 0 && age < 1500 ? row[1] : null;
  renderDisturbance();
}

function renderDisturbance() {
  const session = launchApi.status?.disturbance_session;
  const bar = $('disturbanceBar');
  bar.hidden = !session || view !== 'live' || page === 'perf';
  if (bar.hidden) return;
  const info = disturbance.info?.session === session ? disturbance.info : null;
  const last = info?.last;
  const button = $('disturbLocalization');
  button.disabled = !info || disturbance.busy || !!info.blocked || info.automatic;
  const parts = [info?.status || '等待仿真定位数据'];
  if (last) {
    const signed = (v, n) => (v >= 0 ? '+' : '') + v.toFixed(n);
    parts.push((last.automatic ? '启动扰动' : '手动扰动') + ' #' + last.sequence,
      'Δx ' + signed(last.dx, 3) + ' m　Δy ' + signed(last.dy, 3) + ' m　Δyaw ' + signed(last.yaw_deg, 1) + '°');
    if (last.lost_s != null) parts.push('经历 LOST');
    if (last.trusted_s != null) parts.push(last.trusted_s.toFixed(2) + ' s 后恢复可信');
    else if (last.frozen_s != null) parts.push(info.status === 'NORMAL' ? '正在复核定位' : '已冻结，等待恢复');
    else parts.push(info.sim_s - last.sim_s > 8 ? '未观测到冻结' : '观察中');
  } else if (info) {
    parts.push(info.automatic ? '定位稳定后将自动扰动一次' : '手动测试 · 车体留在原处');
  }
  if (disturbance.busy) parts.push('正在请求扰动…');
  else if (info?.blocked && (info.status === 'NORMAL' || !last)) parts.push(info.blocked);
  if (disturbance.error) parts.push(disturbance.error);
  bar.classList.toggle('saved', !!info && !disturbance.error && info.status === 'NORMAL'
    && (!last || last.trusted_s != null));
  $('disturbanceStatus').textContent = parts.join('　·　');
}

$('disturbLocalization').onclick = async () => {
  const session = launchApi.status?.disturbance_session;
  if (!session || $('disturbLocalization').disabled || disturbance.busy) return;
  disturbance.busy = true;
  disturbance.error = '';
  renderDisturbance();
  try {
    const last = await apiJson('/api/launch/disturb-localization', {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ session }),
    });
    if (disturbance.info?.session === session) {
      disturbance.info = { ...disturbance.info, last, blocked: '等待实时回执' };
    }
  } catch (e) {
    if (session === launchApi.status?.disturbance_session) disturbance.error = e.message;
  } finally {
    disturbance.busy = false;
    renderDisturbance();
  }
};

function renderLaunchStatus(j, connected) {
  if (launchApi.status?.disturbance_session !== j?.disturbance_session) {
    disturbance.info = null;
    disturbance.error = '';
  }
  launchApi.status = j;
  if (page === 'decision') window.renderDecision?.();
  renderDisturbance();
  $('saveMapping').hidden = !connected || !j?.mapping_session || j.state === 'stopping';
  teleop.setAllowed(connected && j?.state === 'running' && j.config?.mode === 'sim' && j.config?.task === 'mapping');
  launchApi.connected = connected;
  const failed = connected && j?.state === 'error';
  const pill = $('backendState');
  if (pill) {
    pill.textContent = connected ? `启动服务：已连接 · ${launchShortState(j)}` : '启动服务：未连接';
    pill.classList.toggle('online', connected && !failed);
    pill.classList.toggle('offline', connected === false || failed);
  }
  const badge = $('launchConnection');
  if (badge) {
    badge.textContent = connected ? `已连接 · ${launchShortState(j)}` : '未连接启动服务';
    badge.classList.toggle('online', connected && !failed && j?.state !== 'running');
    badge.classList.toggle('running', connected && j?.state === 'running');
    badge.classList.toggle('offline', connected === false || failed);
  }
  const statusEl = $('launchStatus');
  if (statusEl && !statusEl.dataset.manual) statusEl.textContent = launchDetailText(j, connected);
  if (statusEl) statusEl.title = connected && j?.command ? j.command : '';
}

async function refreshLaunchStatus() {
  try {
    const j = await apiJson('/api/launch/status');
    renderLaunchStatus(j, true);
    return j;
  } catch (e) {
    renderLaunchStatus(null, false);
    return null;
  }
}

function fillSelect(select, values, labels, preferred) {
  if (!select || !Array.isArray(values) || !values.length) return;
  const labelOf = (v) => labels?.[v] || launchOptionLabels[v] || v;
  const sig = values.map((v) => v + '\u0001' + labelOf(v)).join('\u0002');
  const current = select.value;
  if (select.dataset.sig !== sig) {
    select.innerHTML = values
      .map((v) => `<option value="${esc(v)}">${esc(labelOf(v))}</option>`)
      .join('');
    select.dataset.sig = sig;
  }
  if (values.includes(current)) select.value = current;
  else if (preferred && values.includes(preferred)) select.value = preferred;
  else select.value = values[0];
}

async function loadLaunchOptions() {
  try {
    const o = await apiJson('/api/launch/options');
    launchApi.options = o;
    const form = $('launchForm');
    if (form) {
      const profiles = Object.keys(o.obstacle_profiles || {});
      for (const select of [form.elements.obstacleProfile, $('dcProfile')])
        fillSelect(select, profiles, o.obstacle_profiles, 'classic');
      if (o.robot_models) fillSelect(form.elements.robotModel, o.robot_models, launchOptionLabels, 'dongshao');
      fillSelect(form.elements.namedItem('localizationFrontend'), o.frontends, launchOptionLabels);
      fillSelect(form.elements.namedItem('localizationBackend'), o.backends, launchOptionLabels);
      fillSelect(form.elements.namedItem('plannerFrontend'), o.planners, launchOptionLabels);
      fillSelect(form.elements.namedItem('plannerBackend'), o.smoothers, smootherLabels);
      fillSelect(form.elements.namedItem('controller'), o.controllers, launchOptionLabels);
      fillSelect(form.elements.namedItem('mappingFrontend'), o.frontends, launchOptionLabels);
      fillSelect(form.elements.namedItem('backendOptimization'), o.optimizations, optimizationLabels);
      if (Array.isArray(o.behavior_trees))
        fillSelect(form.elements.behaviorTree, o.behavior_trees, null,
          o.behavior_trees.includes('test_chassis_spin') ? 'test_chassis_spin' : o.behavior_trees[0]);
      if (Array.isArray(o.worlds))
        fillSelect(form.elements.namedItem('world'), ['', ...o.worlds], { '': '无', ...mapLabels });
      if (Array.isArray(o.pcds))
        fillSelect(form.elements.namedItem('priorPcd'), ['', ...o.pcds], {
          '': '（无默认，请选择）',
          ...(o.pcd_labels || {}),
        });
      if (Array.isArray(o.zloc_maps))
        fillSelect(form.elements.namedItem('zlocPriorMap'), ['', ...o.zloc_maps], {
          '': '（无默认，请选择）',
          ...(o.zloc_labels || {}),
        });
    }
    launchRender();
    return true;
  } catch (e) {
    return false;
  }
}

function setLaunchManual(text) {
  const el = $('launchStatus');
  if (!el) return;
  el.dataset.manual = '1';
  el.textContent = text;
}

function launchConfig() {
  const form = $('launchForm');
  if (!form) return;
  const val = (n) => form.elements[n]?.value;
  const checked = (n) => !!form.elements[n]?.checked;
  const values = () => {
    const loc = val('localizationMode');
    const useBackend = val('launchTask') === 'navigation' && loc === 'lio' && checked('backendEnabled');
    const backend = useBackend ? val('localizationBackend') : 'none';
    const optimization = backend === 'zloc_backend' ? val('backendOptimization') : 'none';
    const mappingSim = val('launchTask') === 'mapping' && val('launchMode') === 'sim';
    return {
      mode: val('launchMode'),
      robot_model: val('robotModel'),
      // 洞哨统一以常态启动，过洞时由 passage/state 驱动仿真姿态切换。
      dongshao_mode: val('robotModel') === 'dongshao' ? 'normal' : undefined,
      task: val('launchTask'),
      map: val('map'),
      // 留空表示不显式指定 Gazebo 世界。导航会使用地图配套场景，建图会使用启动脚本默认场景。
      world: val('world') || '',
      localization_mode: loc,
      localization_frontend: val('localizationFrontend'),
      localization_backend: backend,
      backend_enabled: useBackend,
      backend_optimization: optimization,
      prior_pcd: backend === 'small_gicp' ? val('priorPcd') : '',
      zloc_prior_map:
        backend === 'zloc_backend' && ['prior', 'prior_loop'].includes(optimization)
          ? val('zlocPriorMap')
          : '',
      planner_frontend: val('plannerFrontend'),
      planner_backend: val('plannerBackend'),
      controller: val('controller'),
      mapping_frontend: val('mappingFrontend'),
      mapping_name: val('mappingName'),
      behavior_tree: val('behaviorTree') || '',
      ...(val('launchTask') === 'navigation' && checked('behavior') && val('behaviorTree') === 'rmul_2027'
        ? { ul_route: val('ulRoute'), ul_sim_referee: val('launchMode') === 'sim' && checked('ulFixture') } : {}),
      save_pcd: checked('savePcd'),
      record_bag: checked('recordBag'),
      start_chassis: val('launchMode') === 'real' &&
        checked(val('launchTask') === 'navigation' ? 'navChassis' : 'startChassis'),
      rviz: checked('rviz'),
      gazebo_gui: val('launchMode') === 'sim' && checked('gazeboGui'),
      disturb_localization_on_start: !form.elements.disturbOnStart.disabled && checked('disturbOnStart'),
      dynamic_obstacles: !form.elements.dynamicObstacles.disabled && checked('dynamicObstacles'),
      ...(!form.elements.obstacleProfile.disabled ? {
        obstacle_profile: val('obstacleProfile'),
        obstacle_seed: val('obstacleSeed') === '' ? undefined : form.elements.obstacleSeed.valueAsNumber,
      } : {}),
      behavior: val('launchTask') === 'navigation' && checked('behavior'),
      joy: checked('joy'),
    };
  };
  const mappingChoices = { sim: 'point_lio', real: 'zlio' };
  let previousMode = val('launchMode');
  const updateVisibility = () => {
    const task = val('launchTask');
    const currentMode = val('launchMode');
    if (previousMode !== currentMode) {
      mappingChoices[previousMode] = val('mappingFrontend');
      form.elements.mappingFrontend.value = mappingChoices[currentMode];
      previousMode = currentMode;
    }
    const sim = val('launchMode') === 'sim';
    const dongshao = val('robotModel') === 'dongshao';
    $('dongshaoModeNotice').hidden = !dongshao;
    $('dongshaoModeNotice').textContent = '洞哨默认以常态启动，检测到过洞请求时仿真自动切换过洞姿态，驶出通道后恢复常态。实车仍需经过机构标定后接入执行器。';
    const mappingSim = task === 'mapping' && sim;
    const mappingReal = task === 'mapping' && !sim;
    if (!sim && form.elements.localizationMode.value === 'ground_truth')
      form.elements.localizationMode.value = 'lio';
    const groundTruthLabel = form
      .querySelector('input[name="localizationMode"][value="ground_truth"]')
      ?.closest('label');
    if (groundTruthLabel) groundTruthLabel.hidden = !sim;
    const nav = task === 'navigation';
    const lio = val('localizationMode') === 'lio';
    const backendOn = lio && checked('backendEnabled');
    const backend = backendOn ? val('localizationBackend') : 'none';
    const optimization = backendOn ? val('backendOptimization') : 'none';
    const controllerSelect = form.elements.controller;
    if (sim && controllerSelect.value === 'pid_pursuit') controllerSelect.value = 'minco_mpc';
    const pidOption = controllerSelect.querySelector('option[value="pid_pursuit"]');
    if (pidOption) pidOption.disabled = sim;
    const controller = controllerSelect.value;
    const plannerSelect = form.elements.plannerFrontend;
    const omni = !sim && controller === 'pid_pursuit';
    const yastarOption = plannerSelect.querySelector('option[value="yastar"]');
    if (yastarOption) yastarOption.disabled = omni;
    if (omni && plannerSelect.value === 'yastar') plannerSelect.value = 'theta_star';
    const smootherSelect = form.elements.plannerBackend;
    const noSmootherOption = smootherSelect.querySelector('option[value="none"]');
    if (noSmootherOption) noSmootherOption.disabled = false;
    smootherSelect.title = '';
    const mapSelect = form.elements.map;
    const mapOptions = launchApi.options;
    const mapValues = mapOptions
      ? mappingSim
        ? mapOptions.worlds || []
        : mapOptions.maps_by_mode?.[sim ? 'sim' : 'real'] || mapOptions.maps || []
      : null;
    if (mapValues && mapValues.length) fillSelect(mapSelect, mapValues, mapLabels, 'rmul_2027');
    if ($('launchWorldRow')) $('launchWorldRow').hidden = !sim;
    if ($('launchMapRow')) $('launchMapRow').hidden = mappingReal || mappingSim;
    if ($('launchMapLabel')) $('launchMapLabel').textContent = '地图';
    const hasObstacleMap = mapOptions?.dynamic_obstacle_maps?.includes(val('map')) ?? false;
    const pairedArena = hasObstacleMap && ['', val('map')].includes(val('world'));
    const obstacleSupported = sim && nav && hasObstacleMap && val('world') === val('map');
    $('dynamicObstaclesRow').hidden = !obstacleSupported;
    form.elements.dynamicObstacles.disabled = !obstacleSupported;
    const traffic = obstacleSupported && checked('dynamicObstacles');
    $('obstacleProfileRow').hidden = $('obstacleSeedRow').hidden = !traffic;
    form.elements.obstacleProfile.disabled = form.elements.obstacleSeed.disabled = !traffic;
    $('avoidanceModeRow').hidden = !nav;
    $('avoidanceModeRow').textContent = omni
      ? '旧版 PID 独立回退，未接入 MINCO'
      : 'MINCO 规划绕行，点云负责安全保护';

    const frontSelect = form.elements.localizationFrontend;
    const zlioOption = frontSelect.querySelector('option[value="zlio"]');
    const plioOption = frontSelect.querySelector('option[value="point_lio"]');
    if (zlioOption) zlioOption.disabled = backend === 'small_gicp';
    if (plioOption) plioOption.disabled = backend === 'zloc_backend';
    if (backend === 'small_gicp' && frontSelect.value === 'zlio') frontSelect.value = 'point_lio';
    if (backend === 'zloc_backend' && frontSelect.value === 'point_lio') frontSelect.value = 'zlio';
    $('navLaunchFields').hidden = !nav;
    $('mappingLaunchFields').hidden = nav;
    $('mappingNameRow').hidden = sim;
    // 保存 PCD 对仿真和实车都可用。录包与底盘串口仍只属于实车入口。
    $('mappingRealChecks').hidden = false;
    $('mappingRecordRow').hidden = sim;
    $('mappingChassisRow').hidden = sim;
    $('navChassisRow').hidden = sim || !nav;
    $('mappingSimHint').hidden = !mappingSim;
    $('gazeboGuiRow').hidden = !sim;
    form.elements.gazeboGui.disabled = !sim;
    $('joyRow').hidden = sim;
    $('behaviorRow').hidden = !nav;
    $('frontendRow').hidden = !lio;
    $('backendRow').hidden = !lio;
    $('backendSwitchRow').hidden = !lio;
    $('priorPcdRow').hidden = !(nav && backend === 'small_gicp');
    const zlocPrior = nav && backend === 'zloc_backend' && ['prior', 'prior_loop'].includes(optimization);
    const canDisturb = sim && zlocPrior;
    $('disturbanceHint').textContent = dongshao && pairedArena
      ? '定位可信后预热 8 秒，偏移 0.42–0.64 m 和 ±3–6°。实时页可手动触发。'
      : '定位可信后预热 8 秒，偏移 0.42–0.64 m 和 ±3–6°。此场景未默认启用自动恢复，可能持续冻结。';
    $('disturbanceRow').hidden = !canDisturb;
    form.elements.disturbOnStart.disabled = !canDisturb;
    if (!canDisturb) form.elements.disturbOnStart.checked = false;
    $('zlocPriorMapRow').hidden = !zlocPrior;
    if ($('pcdDefaultHint')) $('pcdDefaultHint').hidden = !(nav && (backend === 'small_gicp' || zlocPrior));
    $('backendOptimizationRow').hidden = !(nav && backend === 'zloc_backend');
    const syncPcdDefaults = () => {
      const o = launchApi.options;
      if (!o) return;
      const currentMap = val('map');
      const key = [currentMap, currentMode, val('robotModel')].join('/');
      const mapChanged = launchPcdMapKey !== key;
      launchPcdMapKey = key;
      const pcdSelect = form.elements.priorPcd;
      if (pcdSelect && (mapChanged || !pcdSelect.value))
        pcdSelect.value = (o.pcd_defaults || {})[currentMap] || '';
      const zlocSelect = form.elements.zlocPriorMap;
      if (zlocSelect && (mapChanged || !zlocSelect.value)) {
        const dongPrior = `maps/pcd/map_bundles/${currentMap}_dongshao`;
        zlocSelect.value = sim && dongshao && hasObstacleMap && o.zloc_maps?.includes(dongPrior)
          ? dongPrior : (o.zloc_defaults || {})[currentMap] || '';
      }
    };
    syncPcdDefaults();
    const priorHint = $('pcdDefaultHint');
    if (priorHint && zlocPrior) {
      const prior = form.elements.zlocPriorMap?.value || '';
      const sourceMap = launchApi.options?.zloc_sources?.[prior] || '';
      if (sourceMap && sourceMap !== val('map')) {
        priorHint.hidden = false;
        priorHint.textContent = `⚠ 当前二维地图“${val('map')}”与先验包对应的地图“${sourceMap}”不一致；请改选同名地图和先验包，否则会出现地图、TF、点云错位。`;
        priorHint.classList.add('warning');
      } else {
        priorHint.textContent = '当前地图有默认 PCD/先验地图包时会自动选中；没有默认时请手动选择。';
        priorHint.classList.remove('warning');
      }
    }
    const behavior = form.elements.behavior;
    const behaviorTree = form.elements.behaviorTree;
    const trees = launchApi.options?.behavior_trees;
    const avoidance = behaviorTree.querySelector('option[value="test_rmul_avoidance"]');
    if (avoidance) {
      avoidance.disabled = !(sim && dongshao && pairedArena);
      avoidance.hidden = avoidance.disabled;
      if (avoidance.selected && avoidance.disabled) behaviorTree.value = '';
    }
    if (Array.isArray(trees) && trees.length) {
      const currentMap = val('map');
      const mapChanged = launchBehaviorMapKey !== currentMap;
      launchBehaviorMapKey = currentMap;
      if (mapChanged && trees.includes(currentMap)) behaviorTree.value = currentMap;
      else if (!trees.includes(behaviorTree.value))
        behaviorTree.value = trees.includes('test_chassis_spin') ? 'test_chassis_spin' : trees[0];
      behavior.disabled = false;
      $('behaviorRow').title = '';
    } else {
      behavior.disabled = true;
      behavior.checked = false;
      $('behaviorRow').title = '没有找到可用的决策行为树';
    }
    const ul = nav && behavior.checked && behaviorTree.value === 'rmul_2027';
    $('ulRouteRow').hidden = !ul;
    $('ulFixtureRow').hidden = !ul || !sim;
    $('behaviorTreeRow').hidden = !(nav && behavior.checked && Array.isArray(trees) && trees.length);
    behaviorTree.disabled = !nav || !behavior.checked || !Array.isArray(trees) || !trees.length;
  };
  const render = () => {
    updateVisibility();
    const v = values();
    const selectedMappingFrontend = form.elements.mappingFrontend?.value || 'point_lio';
    const frontend = selectedMappingFrontend === 'zlio' ? 'ZLIO' : 'Point-LIO';
    const mappingSummary = v.task === 'mapping' && v.mode === 'sim'
      ? `仿真建图前端：${frontend}\n` : '';
    $('launchPreview').textContent = '本机控制服务：POST /api/launch/start\n' + mappingSummary + JSON.stringify(v, null, 2);
  };
  form.oninput = render;
  form.onchange = render;
  $('launchStop').onclick = async () => {
    const button = $('launchStop');
    if (button.disabled) return;
    button.disabled = true;
    setLaunchManual('正在停止并清理进程…');
    try {
      const j = await apiJson('/api/launch/stop', { method: 'POST' });
      renderLaunchStatus(j, true);
      setLaunchManual('已停止（已按当前模式执行零速/清理）。');
    } catch (e) {
      setLaunchManual('停止失败：' + e.message);
    } finally {
      button.disabled = false;
    }
  };
  $('launchValidate').onclick = async () => {
    if (!form.elements.obstacleSeed.reportValidity()) return;
    setLaunchManual('正在校验…');
    try {
      const j = await apiJson('/api/launch/validate', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(values()),
      });
      setLaunchManual('校验通过：' + j.command);
    } catch (e) {
      setLaunchManual('校验失败：' + e.message);
    }
  };
  form.onsubmit = async (e) => {
    e.preventDefault();
    const v = values();
    if (v.mode === 'real' && !confirm(`即将启动实车链路。底盘串口将${v.start_chassis ? '启动' : '保持关闭'}，请确认急停可用。继续吗？`)) return;
    const submit = form.querySelector('button[type="submit"]');
    if (submit.disabled) return;
    submit.disabled = true;
    setLaunchManual('正在启动，请稍候…');
    try {
      const j = await apiJson('/api/launch/start', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(v),
      });
      renderLaunchStatus(j, true);
      setLaunchManual(`已启动：${launchShortState(j)}${j.pid ? ' · PID ' + j.pid : ''}`);
      form.elements.disturbOnStart.checked = false;
      $('launchConfig').close();
      if (view !== 'live') switchView('live');
      terminalApi.logs = [];
      terminalApi.userSelected = false;
      terminalApi.selected = '';
      terminalApi.offset = 0;
      terminalApi.text = '';
      terminalApi.rendered = '';
      terminalApi.lastListAt = 0;
      terminalApi.generation++;
      renderTerminalText();
      pollTerminal(true);
      if (page === 'desk') $('terminal').scrollIntoView({ block: 'nearest', behavior: 'smooth' });
    } catch (err) {
      setLaunchManual('启动失败：' + err.message);
    } finally {
      submit.disabled = false;
    }
  };
  launchRender = render;
  render();
}

$('startBackend').onclick = async () => {
  const j = await refreshLaunchStatus();
  if (!launchApi.connected)
    alert('启动后端需要在工作区执行：\n\n./nav_debug/start_nav_debug.sh\n\n然后用 http://127.0.0.1:8765/ 打开调试台。');
  else
    alert(
      `本机启动后端已连接\n地址：${location.origin}\n当前状态：${launchShortState(j)}${j?.pid ? ' · PID ' + j.pid : ''}${j?.command ? '\n命令：' + j.command : ''}`,
    );
};

$('launchOptions').onclick = () => {
  delete $('launchStatus').dataset.manual;
  refreshLaunchStatus();
  loadLaunchOptions();
  launchRender();
  $('launchConfig').showModal();
};

function priorSummary(saved) {
  if (!saved.bundle) return '';
  return `已生成先验包（${saved.keyframes} 帧）：${saved.bundle}/map.pcd\n导航时选择 ZLIO → Z-Localization backend → 先验约束，使用整个先验包。`;
}

const priorForm = $('priorForm');
function updatePriorForm() {
  const name = $('priorName').value.trim();
  const path = `maps/pcd/map_bundles/${name}`;
  const exists = launchApi.options?.zloc_maps?.includes(path);
  $('priorPoseRow').hidden = $('priorModel').value !== 'dongshao';
  $('priorPath').textContent = exists ? '同名先验包已存在，请更换输出名。' : name ? `${path}/map.pcd` : '';
  $('priorSubmit').disabled = !name || exists || !$('priorSource').value;
}
function selectPriorSource() {
  const name = $('priorSource').value;
  const source = launchApi.options.point_lio_sources[name];
  $('priorName').value = name;
  $('priorMode').value = source?.mode || '';
  $('priorModel').value = source?.robot_model || 'legacy';
  $('priorPose').value = source?.dongshao_mode || 'normal';
  for (const id of ['priorMode', 'priorModel', 'priorPose']) $(id).disabled = !!source?.mode;
  updatePriorForm();
}
$('priorOptions').onclick = async () => {
  $('priorDialog').showModal();
  if ($('priorFields').disabled) return;
  const result = $('priorResult');
  $('priorFields').disabled = true;
  result.textContent = '正在查找原始点云和地图…';
  const ok = await loadLaunchOptions();
  $('priorFields').disabled = false;
  const options = launchApi.options;
  if (!ok || !options?.point_lio_sources) {
    $('priorSubmit').disabled = true;
    result.textContent = '未连接到支持先验转换的调试服务，请重启调试服务后重试。';
    return;
  }
  const names = Object.keys(options.point_lio_sources);
  const preferred = $('exportName').value.trim() || $('launchMap').value;
  fillSelect($('priorSource'), ['', ...names], { '': '请选择已保存的地图' });
  $('priorSource').value = names.includes(preferred) ? preferred : names.length === 1 ? names[0] : '';
  fillSelect($('priorModel'), options.robot_models, launchOptionLabels, 'legacy');
  selectPriorSource();
  result.textContent = names.length ? '' : '没有可转换的地图。请用 Point-LIO 建图，并以同一个名字保存二维地图和 PCD。';
};
$('priorSource').onchange = selectPriorSource;
priorForm.oninput = () => {
  $('priorResult').textContent = '';
  updatePriorForm();
};
priorForm.onsubmit = async (e) => {
  e.preventDefault();
  const result = $('priorResult');
  const request = {
    name: $('priorSource').value, output: $('priorName').value.trim(), mode: $('priorMode').value,
    robot_model: $('priorModel').value, dongshao_mode: $('priorModel').value === 'dongshao' ? $('priorPose').value : 'normal',
  };
  $('priorFields').disabled = true;
  result.textContent = '正在对齐栅格、校平地面并生成先验包…';
  try {
    const saved = await apiJson('/api/mapping/prior', {
      method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(request),
    });
    result.textContent = priorSummary(saved);
    await loadLaunchOptions();
    $('priorPath').textContent = '';
    $('priorSubmit').disabled = true;
  } catch (err) {
    result.textContent = `转换失败：${err.message}`;
  } finally {
    $('priorFields').disabled = false;
  }
};

// 仿真建图可在线存栅格，完整 PCD 需等待 LIO 正常退出。
const mapDialog = $('saveMappingDialog');
const mapForm = $('saveMappingForm');
function updateMapExport() {
  const name = $('exportName').value.trim() || '地图名';
  const available = launchApi.status?.mapping_cloud;
  $('exportCloud').disabled = !available;
  if (!available) $('exportCloud').checked = false;
  const grid = $('exportGrid').checked, cloud = $('exportCloud').checked;
  const mappingFrontend = launchApi.status?.config?.mapping_frontend || 'point_lio';
  const supportedFrontend = mappingFrontend === 'point_lio' || mappingFrontend === 'zlio';
  $('exportPriorRow').hidden = !supportedFrontend;
  $('exportPrior').disabled = !supportedFrontend || !grid || !cloud;
  if ($('exportPrior').disabled) $('exportPrior').checked = false;
  const finishing = cloud && launchApi.status?.state === 'running';
  $('exportPaths').textContent = [
    grid && `maps/${name}/${name}.yaml  +  ${name}.pgm`,
    cloud && `maps/pcd/${name}.pcd`,
    $('exportPrior').checked && `maps/pcd/map_bundles/${name}/map.pcd`,
  ].filter(Boolean).join('\n');
  $('exportHint').textContent = finishing
    ? '完整 PCD 在退出时写入。确认后将停车并结束当前建图。'
    : launchApi.status?.state === 'running' ? '只保存当前栅格快照，不中断建图。' : '导出最近一次建图的结果。';
  $('exportSubmit').textContent = finishing ? '保存并结束建图' : '保存';
  $('exportSubmit').disabled = !grid && !cloud;
}
$('saveMapping').onclick = () => {
  const session = launchApi.status?.mapping_session;
  if (!session) return;
  if (mapForm.dataset.session !== session) mapForm.reset();
  mapForm.dataset.session = session;
  $('exportResult').textContent = '';
  updateMapExport();
  mapDialog.showModal();
  $('exportName').focus();
};
mapForm.oninput = () => {
  $('exportResult').textContent = '';
  updateMapExport();
};
mapForm.onsubmit = async (e) => {
  e.preventDefault();
  const result = $('exportResult');
  const request = {
    name: $('exportName').value.trim(), session: mapForm.dataset.session,
    map: $('exportGrid').checked, pcd: $('exportCloud').checked, prior: $('exportPrior').checked,
  };
  if (!request.name) { result.textContent = '请填写地图名。'; return; }
  $('saveMapping').disabled = true;
  $('exportFields').disabled = true;
  result.textContent = request.prior ? '正在保存地图和点云，随后将对齐、校平并生成先验包…'
    : request.pcd ? '正在保存，请等待点云写入完成…' : '正在保存地图…';
  try {
    const saved = await apiJson('/api/mapping/save', {
      method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(request),
    });
    result.textContent = [saved.files.length && `已保存：\n${saved.files.join('\n')}`, priorSummary(saved), saved.warning].filter(Boolean).join('\n');
    if (saved.files.length) {
      if (request.map && request.pcd && saved.files.length === 2) $('exportGrid').checked = false;
      await loadLaunchOptions();
    }
  } catch (err) {
    result.textContent = `保存失败：${err.message}`;
  } finally {
    await refreshLaunchStatus();
    $('saveMapping').disabled = false;
    $('exportFields').disabled = false;
    updateMapExport();
  }
};

$('cleanupStack').onclick = async () => {
  const button = $('cleanupStack');
  if (button.disabled) return;
  button.disabled = true;
  button.textContent = '清理中…';
  try {
    const j = await apiJson('/api/launch/cleanup', { method: 'POST' });
    renderLaunchStatus(j, true);
    button.textContent = '检查数据中…';
    const continuing = await continuingStackSignals();
    if (continuing === null) {
      button.textContent = '未能核验';
      alert('清理命令已执行，暂时无法核验实时数据。请查看启动器日志。');
    } else if (continuing.length) {
      button.textContent = '仍有数据';
      alert('本机清理命令已执行，但仍收到新帧（' + continuing.join('、') +
        '）。请检查本机残留进程和同一 ROS_DOMAIN_ID 下的其他设备。清理栈只能停止本机进程。');
    } else {
      button.textContent = '已执行清理';
    }
    pollTerminal(true);
  } catch (e) {
    button.textContent = '清理失败';
    alert('清理失败：' + e.message);
  } finally {
    button.disabled = false;
    setTimeout(() => (button.textContent = '清理栈'), 1500);
  }
};

const waypointApi = { options: null, status: null, timer: null, busy: false };

// 录制只读 RViz 事件和实时位姿。草稿留在本标签页，保存不会下发任务。
const teach = { points: [], active: false, busy: false, epoch: 0, source: null, cursor: 0 };
function renderTeach(message) {
  const count = teach.points.length, map = $('teachMap').value;
  const file = waypointApi.options?.maps?.[map];
  $('teachPath').textContent = file ? `保存到 missions/${file}（遇重名自动编号）` : '请选择所属地图';
  $('teachMap').disabled = teach.busy || teach.active || !!count;
  $('teachToggle').disabled = teach.busy || !file || waypointIsRunning(waypointApi.status);
  $('teachToggle').textContent = teach.active ? '停止录制' : count ? '继续录制' : '开始录制';
  $('teachUndo').disabled = $('teachClear').disabled = teach.busy || !count;
  $('teachPose').disabled = teach.busy || !teach.active;
  $('teachSave').disabled = teach.busy || teach.active || !file || !count;
  const list = $('teachList');
  if (list.dataset.count !== String(count)) {
    list.dataset.count = count;
    list.textContent = [`${count} 个路径点　 x (m)　 y (m)　 yaw (rad)`,
      ...teach.points.map((p, i) => `#${i + 1}　 ${p.map(v => fmt(v, 3)).join('　 ')}`)].join('\n');
    list.scrollTop = list.scrollHeight;
  }
  if (message != null) $('teachInfo').textContent = message;
}
function stopTeach() {
  teach.epoch++;
  teach.active = false;
  clearInterval(teach.timer);
  renderTeach('录制已停止，未保存的点仅保留在当前页面。');
}
function showWaypointPane(kind) {
  if (kind !== 'teach' && (teach.active || teach.busy)) stopTeach();
  $('teachPane').hidden = kind !== 'teach';
  $('runPane').hidden = kind !== 'run';
  $('managePane').hidden = kind !== 'manage';
  $('teachTab').classList.toggle('on', kind === 'teach');
  $('runTab').classList.toggle('on', kind === 'run');
  $('manageTab').classList.toggle('on', kind === 'manage');
  if (kind === 'manage') renderMissionManager();
  else renderTeach();
}
function teachTab(record) {
  showWaypointPane(record ? 'teach' : 'run');
}
async function readTeach(action) {
  if (teach.busy) {
    if (teach.active && action !== 'poll') teach.queued = action;
    return;
  }
  const epoch = teach.epoch;
  teach.busy = true;
  if (action !== 'poll') renderTeach('正在读取实时采集器…');
  try {
    const result = await apiJson('/api/waypoints/capture?action=' + action);
    if (epoch !== teach.epoch) return;
    if (action === 'start') {
      teach.source = result.source;
      teach.cursor = result.picks.at(-1)?.[0] || 0;
      teach.active = true;
      teach.timer = setInterval(() => readTeach('poll'), 500);
      renderTeach('录制中 · 等待 RViz 点选或记录当前位姿');
      return;
    }
    if (result.source !== teach.source || result.picks[0]?.[0] > teach.cursor + 1) {
      stopTeach();
      return renderTeach('采集器重启或点选记录不连续，已暂停。请核对已录制的点。');
    }
    let message;
    for (const [seq, frame, x, y, yaw] of result.picks) {
      if (seq <= teach.cursor) continue;
      teach.cursor = seq;
      if (frame !== 'map') message = `跳过 ${frame || '未知'} 坐标系的点，请将 RViz Fixed Frame 设为 map。`;
      else {
        teach.points.push([x, y, yaw ?? teach.points.at(-1)?.[2] ?? 0]);
        message = '录制中 · 已添加 RViz 路径点';
      }
    }
    if (action === 'pose') {
      if (result.pose) {
        teach.points.push(result.pose);
        message = '录制中 · 已添加车体位姿';
      } else message = '没有可用的实时 map 位姿，请检查里程计、TF 和定位状态。';
    }
    if (action === 'stop') stopTeach();
    else if (message) renderTeach(message);
  } catch (err) {
    if (epoch !== teach.epoch) return;
    stopTeach();
    renderTeach(err.message);
  } finally {
    teach.busy = false;
    renderTeach();
    const queued = teach.queued;
    teach.queued = null;
    if (queued && teach.active) readTeach(queued);
  }
}
$('teachTab').onclick = () => teachTab(true);
$('runTab').onclick = () => teachTab(false);
$('manageTab').onclick = () => showWaypointPane('manage');
$('teachMap').onchange = () => renderTeach('');
$('teachClose').onclick = () => $('waypointDialog').close();
$('teachToggle').onclick = () => readTeach(teach.active ? 'stop' : 'start');
$('teachPose').onclick = () => readTeach('pose');
$('teachUndo').onclick = () => { teach.points.pop(); renderTeach('已撤销最后一个点'); };
$('teachClear').onclick = () => {
  if (confirm('清空当前未保存的路径点？')) { teach.points = []; renderTeach('已清空'); }
};
$('teachSave').onclick = async () => {
  if (teach.active || teach.busy || !teach.points.length) return;
  teach.busy = true;
  renderTeach('正在保存…');
  try {
    const result = await apiJson('/api/waypoints/save', {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ map: $('teachMap').value, points: teach.points }),
    });
    teach.points = [];
    renderTeach(`已保存 ${result.count} 个点到 missions/${result.file}，可切换到「跑路径点」。`);
    const options = await apiJson('/api/waypoints/options');
    waypointApi.options = options;
    fillWaypointSelect({ ...options, default: result.file });
  } catch (err) {
    renderTeach((teach.points.length ? '保存失败：' : $('teachInfo').textContent + '列表刷新失败：') + err.message);
  } finally {
    teach.busy = false;
    renderTeach();
  }
};

function waypointIsRunning(j) {
  return !!j && (j.state === 'running' || j.state === 'stopping');
}

function waypointStatusSummary(j) {
  if (!j) return '正在检测航点任务…';
  const file = j.file ? `${j.file} · ${j.pass_through ? '途径点模式' : '逐点模式'}` : '航点任务';
  const state = j.state || 'idle';
  if (state === 'running') return `${file} · 运行中${j.pid ? ' · PID ' + j.pid : ''}`;
  if (state === 'stopping') return `${file} · 正在停止…`;
  if (state === 'completed') return `${file} · 已完成`;
  if (state === 'stopped') return `${file} · 已停止`;
  if (state === 'error') return `${file} · 失败${j.exit_code != null ? '（退出码 ' + j.exit_code + '）' : ''}`;
  return '当前没有航点任务在运行';
}

function applyMissionExecutionDefault() {
  const file = $('waypointFile')?.value;
  const mission = waypointApi.options?.missions?.find((m) => m.file === file);
  const mode = $('waypointMode');
  if (mode && !waypointIsRunning(waypointApi.status)) {
    mode.value = mission?.default_pass_through !== false ? 'pass_through' : 'sequential';
  }
}

function updateWaypointFileInfo() {
  const select = $('waypointFile');
  const info = $('waypointFileInfo');
  if (!select || !info) return;
  const mission = waypointApi.options?.missions?.find((m) => m.file === select.value);
  if (!waypointApi.options?.missions?.length) {
    info.textContent = '未找到 missions/*.yaml 路径点文件';
  } else if (!mission) {
    info.textContent = '请选择与当前地图匹配的路径点文件';
  } else {
    info.textContent = `${mission.count} 个路径点 · frame_id: ${mission.frame_id}`;
  }
  updateWaypointButtons();
}

function updateWaypointButtons() {
  const start = $('waypointStart'),
    stop = $('waypointStop'),
    file = $('waypointFile'),
    mode = $('waypointMode');
  if (!start || !stop) return;
  const running = waypointIsRunning(waypointApi.status);
  const hasMissions = !!waypointApi.options?.missions?.length;
  const hasFile = !!file?.value;
  start.disabled = waypointApi.busy || running || !hasMissions || !hasFile;
  stop.disabled = waypointApi.busy || !running;
  if (file) file.disabled = running || !hasMissions;
  if (mode) mode.disabled = running;
}

function applyWaypointStatus(j) {
  waypointApi.status = j || null;
  if (teach.active && waypointIsRunning(j)) stopTeach();
  if (!$('teachPane').hidden && !teach.busy) renderTeach();
  const status = $('waypointStatus'),
    state = $('waypointState');
  if (status) {
    status.textContent = [waypointStatusSummary(j), j?.error || ''].filter(Boolean).join('\n');
  }
  if (state) {
    const labels = {
      idle: '空闲',
      running: '运行中',
      stopping: '停止中',
      completed: '已完成',
      stopped: '已停止',
      error: '失败',
    };
    state.textContent = waypointApi.options?.missions?.length
      ? `航点任务：${labels[j?.state] || j?.state || '空闲'}`
      : '未找到路径点文件';
  }
  if (waypointIsRunning(j) && j.file) {
    const select = $('waypointFile');
    if (select && [...select.options].some((o) => o.value === j.file)) {
      select.value = j.file;
      updateWaypointFileInfo();
    }
  }
  updateWaypointButtons();
}

function fillWaypointSelect(options) {
  const select = $('waypointFile');
  if (!select) return;
  const missions = options?.missions || [];
  if (!missions.length) {
    select.innerHTML = '<option value="">未找到 missions/*.yaml</option>';
    select.disabled = true;
    updateWaypointFileInfo();
    updateWaypointButtons();
    return;
  }
  const labels = Object.fromEntries(
    missions.map((m) => [m.file, `${m.file} · ${m.count} 个路径点`]),
  );
  fillSelect(
    select,
    ['', ...missions.map((m) => m.file)],
    { '': '（请选择路径点文件）', ...labels },
  );
  select.value = options.default || '';
  applyMissionExecutionDefault();
  updateWaypointFileInfo();
  updateWaypointButtons();
}

function renderMissionManager(message) {
  const list = $('missionManageList');
  if (!list) return;
  list.replaceChildren();
  const missions = waypointApi.options?.missions || [];
  if (!missions.length) {
    list.textContent = '当前没有已保存的路径点文件。';
  } else {
    const running = waypointApi.status?.file;
    for (const mission of missions) {
      const row = document.createElement('div');
      row.className = 'missionManageRow';
      const label = document.createElement('span');
      label.textContent = `${mission.file} · ${mission.count} 个路径点 · ${mission.frame_id}`;
      const remove = document.createElement('button');
      remove.type = 'button';
      remove.className = 'outline danger';
      remove.textContent = running === mission.file ? '任务使用中' : '删除';
      remove.disabled = waypointApi.busy || running === mission.file;
      remove.onclick = () => deleteMission(mission.file);
      row.append(label, remove);
      list.append(row);
    }
  }
  $('missionManageInfo').textContent = message ||
    (missions.length ? '删除后无法恢复，请确认文件已不再使用。' : '');
}

async function deleteMission(file) {
  if (waypointApi.busy || !file || !confirm(`确认删除路径点文件 ${file}？`)) return;
  waypointApi.busy = true;
  renderMissionManager('正在删除…');
  try {
    await apiJson('/api/waypoints/delete', {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ file }),
    });
    const options = await apiJson('/api/waypoints/options');
    waypointApi.options = options;
    fillWaypointSelect(options);
    renderMissionManager(`已删除 ${file}`);
    updateWaypointFileInfo();
  } catch (err) {
    renderMissionManager('删除失败：' + err.message);
  } finally {
    waypointApi.busy = false;
    renderMissionManager($('missionManageInfo').textContent);
    updateWaypointButtons();
  }
}

async function refreshWaypointStatus() {
  try {
    const j = await apiJson('/api/waypoints/status');
    applyWaypointStatus(j);
    return j;
  } catch (e) {
    const status = $('waypointStatus');
    if (status) status.textContent = '无法读取航点任务：' + e.message;
    return null;
  }
}

async function openWaypointDialog() {
  const dialog = $('waypointDialog');
  if (!dialog) return;
  $('waypointStatus').textContent = '正在读取 missions 与任务状态…';
  $('waypointState').textContent = '正在连接…';
  $('waypointStart').disabled = true;
  $('waypointStop').disabled = true;
  if (!dialog.open) dialog.showModal();
  try {
    const [options, status] = await Promise.all([
      apiJson('/api/waypoints/options'),
      apiJson('/api/waypoints/status'),
    ]);
    waypointApi.options = options;
    fillWaypointSelect(options);
    const map = $('teachMap');
    fillSelect(map, ['', ...Object.keys(options.maps || {})], { '': '请选择地图' });
    if (!teach.points.length) map.value = options.map || '';
    applyWaypointStatus(status);
    renderTeach();
  } catch (e) {
    waypointApi.options = null;
    waypointApi.status = null;
    $('waypointStatus').textContent = '无法读取航点任务：' + e.message;
    $('waypointState').textContent = '未连接本机服务';
    renderTeach('未连接本机服务，无法录制路径点。');
  }
  clearInterval(waypointApi.timer);
  if (!dialog.open) return;
  waypointApi.timer = setInterval(() => {
    if (!document.hidden) refreshWaypointStatus();
  }, 1000);
}

$('waypointOptions').onclick = openWaypointDialog;
$('waypointFile').onchange = () => {
  applyMissionExecutionDefault();
  updateWaypointFileInfo();
};
$('waypointCancel').onclick = () => $('waypointDialog').close();
$('waypointDialog').addEventListener('close', () => {
  if (teach.active || teach.busy) stopTeach();
  clearInterval(waypointApi.timer);
  waypointApi.timer = null;
});
$('waypointForm').onsubmit = async (e) => {
  e.preventDefault();
  if (waypointApi.busy || !$('teachPane').hidden || $('waypointStart').disabled) return;
  const file = $('waypointFile').value;
  if (!file) {
    $('waypointStatus').textContent = '请先选择路径点文件';
    return;
  }
  waypointApi.busy = true;
  updateWaypointButtons();
  $('waypointStatus').textContent = '正在启动航点任务…';
  try {
    const j = await apiJson('/api/waypoints/start', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ file, pass_through: $('waypointMode').value === 'pass_through' }),
    });
    applyWaypointStatus(j);
    pollTerminal(true);
  } catch (err) {
    $('waypointStatus').textContent = '启动失败：' + err.message;
  } finally {
    waypointApi.busy = false;
    updateWaypointButtons();
  }
};
$('waypointStop').onclick = async () => {
  if (waypointApi.busy) return;
  waypointApi.busy = true;
  updateWaypointButtons();
  $('waypointStatus').textContent = '正在停止航点任务…';
  try {
    const j = await apiJson('/api/waypoints/stop', { method: 'POST' });
    applyWaypointStatus(j);
  } catch (err) {
    $('waypointStatus').textContent = '停止失败：' + err.message;
  } finally {
    waypointApi.busy = false;
    updateWaypointButtons();
  }
};

// Terminal log panel. Reads the launcher log and the per-step direct logs through the local service.
const terminalApi = {
  logs: [],
  userSelected: false,
  selected: '',
  offset: 0,
  text: '',
  rendered: '',
  busy: false,
  connected: null,
  lastListAt: 0,
  generation: 0,
};

function prettyLogName(name) {
  return String(name || '')
    .replace(/\.log$/i, '')
    .replace(/_+/g, ' ')
    .trim();
}

function terminalLogLabel(entry) {
  if (entry.group === 'launcher') return entry.name || '启动器';
  return `${entry.group_name || entry.group} · ${prettyLogName(entry.name) || entry.name}`;
}

function setTerminalState(connected) {
  terminalApi.connected = connected;
  const el = $('terminalState');
  if (!el) return;
  el.classList.toggle('online', connected === true);
  el.classList.toggle('offline', connected === false);
  if (connected === false) {
    el.textContent = '未连接启动服务';
    return;
  }
  if (connected === null) {
    el.textContent = '检测中…';
    return;
  }
  const entry = terminalApi.logs.find((l) => l.id === terminalApi.selected);
  el.textContent = entry ? `已连接 · ${entry.size} B` : '已连接 · 暂无日志';
}

function renderTerminalOptions() {
  const select = $('terminalFile');
  if (!select) return;
  const logs = terminalApi.logs;
  if (!logs.length) {
    select.innerHTML = '<option value="">暂无日志</option>';
    select.disabled = true;
    select.dataset.sig = '';
    terminalApi.selected = '';
    terminalApi.text = '';
    terminalApi.rendered = '';
    terminalApi.generation++;
    return;
  }
  select.disabled = false;
  const sig = logs.map((l) => `${l.id}|${l.name}|${l.group_name}`).join('\n');
  if (select.dataset.sig !== sig) {
    select.innerHTML = logs
      .map((l) => `<option value="${esc(l.id)}">${esc(terminalLogLabel(l))}</option>`)
      .join('');
    select.dataset.sig = sig;
  }
  // 建图的 RViz 与 SLAM 共用日志；等待本次启动写入，不能选到上一套导航的 RViz。
  const launch = launchApi.status;
  const slamLog = !terminalApi.userSelected && launch?.config?.mode === 'sim' &&
    launch.config.task === 'mapping' && launch.started_at &&
    logs.find((l) => l.group === 'sim' && l.id.endsWith('-SLAM.log') && l.mtime >= launch.started_at);
  if ((slamLog && slamLog.id !== terminalApi.selected) || !logs.some((l) => l.id === terminalApi.selected)) {
    const preferred = slamLog || logs.find((l) => l.group === 'launcher') || logs[0];
    terminalApi.selected = preferred.id;
    terminalApi.offset = 0;
    terminalApi.text = '';
    terminalApi.rendered = '';
    terminalApi.generation++;
  }
  if (select.value !== terminalApi.selected) select.value = terminalApi.selected;
}

function renderTerminalText() {
  const pre = $('terminalLog');
  if (!pre) return;
  const placeholder =
    terminalApi.connected === false
      ? '未连接本机启动服务：请运行 ./nav_debug/start_nav_debug.sh'
      : terminalApi.selected
        ? '（等待输出…）'
        : '暂无日志';
  const shown = terminalApi.text || placeholder;
  if (terminalApi.rendered !== shown) {
    pre.textContent = shown;
    terminalApi.rendered = shown;
    if ($('terminalFollow').checked) pre.scrollTop = pre.scrollHeight;
  }
}

async function pollTerminal(forceList = false) {
  if (terminalApi.busy) return;
  terminalApi.busy = true;
  try {
    const now = Date.now();
    if (forceList || !terminalApi.logs.length || now - terminalApi.lastListAt > 3000) {
      const list = await apiJson('/api/launch/logs');
      terminalApi.logs = list.logs || [];
      terminalApi.lastListAt = now;
      renderTerminalOptions();
    }
    if (terminalApi.selected) {
      const file = terminalApi.selected;
      const generation = terminalApi.generation;
      const query = new URLSearchParams({
        file,
        offset: String(terminalApi.offset),
      });
      if (terminalApi.offset === 0) query.set('tail', '1');
      const j = await apiJson('/api/launch/log?' + query.toString());
      if (terminalApi.generation !== generation || terminalApi.selected !== file) return;
      if (j.reset) {
        terminalApi.text = '';
        terminalApi.offset = 0;
      }
      if (j.content) {
        terminalApi.text += j.content;
        if (terminalApi.text.length > 300000) terminalApi.text = terminalApi.text.slice(-300000);
      }
      if (Number.isFinite(j.offset)) terminalApi.offset = j.offset;
      const entry = terminalApi.logs.find((l) => l.id === terminalApi.selected);
      if (entry && Number.isFinite(j.size)) entry.size = j.size;
    }
    renderTerminalText();
    setTerminalState(true);
  } catch (e) {
    setTerminalState(false);
    if (!terminalApi.selected) renderTerminalText();
  } finally {
    terminalApi.busy = false;
  }
}

$('terminalFile').onchange = (e) => {
  terminalApi.userSelected = true;
  terminalApi.selected = e.target.value;
  terminalApi.offset = 0;
  terminalApi.text = '';
  terminalApi.rendered = '';
  terminalApi.generation++;
  renderTerminalText();
  pollTerminal(true);
};
$('terminalFollow').onchange = (e) => {
  if (e.target.checked) {
    const pre = $('terminalLog');
    pre.scrollTop = pre.scrollHeight;
  }
};
$('terminalClear').onclick = () => {
  terminalApi.text = '';
  terminalApi.rendered = '';
  renderTerminalText();
};
$('terminalDownload').onclick = () => {
  if (!terminalApi.selected) return;
  location.href = '/api/launch/log?file=' + encodeURIComponent(terminalApi.selected) + '&download=1';
};
$('terminalCopy').onclick = async () => {
  const button = $('terminalCopy');
  const text = terminalApi.text;
  if (!text) return;
  try {
    if (navigator.clipboard?.writeText) await navigator.clipboard.writeText(text);
    else {
      const area = document.createElement('textarea');
      area.value = text;
      document.body.append(area);
      area.select();
      document.execCommand('copy');
      area.remove();
    }
    const previous = button.textContent;
    button.textContent = '已复制';
    setTimeout(() => (button.textContent = previous), 1200);
  } catch (e) {
    button.textContent = '复制失败';
    setTimeout(() => (button.textContent = '复制'), 1200);
  }
};
document.addEventListener('visibilitychange', () => {
  if (!document.hidden) {
    pollTerminal(true);
    refreshRecordStatus();
    if (view === 'live') pollLive();
  }
});

launchConfig();
refreshLaunchStatus();
loadLaunchOptions().then((ok) => {
  if (ok) launchRender();
});
clearInterval(launchApi.poll);
launchApi.poll = setInterval(refreshLaunchStatus, 2000);
pollTerminal(true);
setInterval(() => {
  if (!document.hidden) pollTerminal();
}, 1200);
refreshRecordStatus();
setInterval(() => {
  if (!document.hidden) refreshRecordStatus();
}, 1000);


// Compare receipt times within one collector session. A retained sample alone
// does not indicate that the publisher survived local cleanup.
async function continuingStackSignals() {
  const wait = ms => new Promise(resolve => setTimeout(resolve, ms));
  try {
    await wait(500);
    const before = await apiJson('/api/live');
    await wait(1000);
    const after = await apiJson('/api/live');
    if (before.error || after.error || !after.collector?.running ||
        after.snapshot_age_ms > 1000 || before.session !== after.session ||
        !(after.updated > before.updated)) return null;
    const signals = { lidar: '激光里程计', odom: '里程计', truth: '仿真真值', imu: 'IMU' };
    return Object.entries(signals).filter(([key]) => {
      const stamp = after[key]?.at(-1)?.[0];
      return stamp > (before[key]?.at(-1)?.[0] ?? before.end) && after.end - stamp < 600;
    }).map(([, label]) => label);
  } catch {
    return null;
  }
}
