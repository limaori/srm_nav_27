'use strict';
const kv = (k, v) => `<div class="kv"><span>${esc(k)}</span><b>${esc(v)}</b></div>`;
const note = (s) => `<p class="note">${esc(s)}</p>`;
const stats = (pairs) =>
  `<div class="stats">${pairs.map(([label, value]) => `<div><small>${esc(label)}</small><b>${esc(value)}</b></div>`).join('')}</div>`;
const table = (head, rows) =>
  `<div class="tbl"><table><thead><tr>${head.map((x) => `<th>${esc(x)}</th>`).join('')}</tr></thead><tbody>${rows.map((row) => `<tr>${row.map((s) => `<td>${esc(s)}</td>`).join('')}</tr>`).join('')}</tbody></table></div>`;
const tools = [
  ['定位前端：XYZ / 航向与真值', 'lio', 'plot_lio_gt_yaw', '定位前端'],
  [
    '定位后端：位姿与 TF 修正',
    'correction',
    'plot_backend_correction · backend_contribution_report',
    '定位后端',
  ],
  [
    '定位后端：姿态与坐标链',
    'yaw',
    'diag_map_odom_spin · diag_gimbal_chain · capture_gimbal_spin',
    '定位后端',
  ],
  ['规划前端：全局路径 / 平滑', 'paths', 'capture_nav_paths', '规划前端'],
  ['规划后端：MINCO / ESDF / 验证', 'minco', 'planning/diagnostics · FollowPath/diagnostics', '规划后端'],
  ['控制器：速度链 / MPC', 'speed', 'plot_sim_nav · plot_vxvywz', '控制器'],
  ['地图：轨迹对比', 'overlay', 'plot_bag_trajectory · plot_bags_overview', '地图'],
  ['地图：点云稳定性', 'cloud', 'capture_gimbal_cloud_rotation', '地图'],
  ['地图：代价地图', 'cost', 'diag_costmap', '地图'],
  ['地图：先验区分度', 'sc', 'check_sc_separability', '地图'],
  ['系统性能：CPU / 内存', 'resources', 'system_monitor', '系统性能'],
  ['系统性能：包信息 / 导出', 'data', '回放时间、话题与诊断样本', '系统性能'],
  ['系统性能：CSV 查看', 'csv', 'debug_tools · 离线 CSV', '系统性能'],
  ['系统性能：截图转换', 'xwd', 'xwd2png', '系统性能'],
];
function speedKeys() {
  return Object.keys(signals).filter((k) => d[k]?.length);
}
function series(k, label, fn = (r) => r[1], source = d) {
  const points = (source[k] || []).map((r) => [r[0], fn(r)]).filter((r) => Number.isFinite(r[1]));
  // 静态变换只发布一次，但在整个窗口中都成立；不要给动态 TF 续帧。
  if (points.length && (k === 'fixed' || (k === 'correction' && source.staticTF)))
    points.push([source.end, points.at(-1)[1]]);
  return {
    name: label,
    points,
  };
}
// 每张图单独持有视窗。冻结时保留这一批不可变样本，不依赖采集端的环形缓冲区。
function plot(host, title, lines, duration = d.end, independent = false, unit = 's', fitRange = false) {
  lines = lines.filter((l) => l.points.length);
  let el = host.plotCache?.get(title);
  if (!lines.length && !el?.frozen) return;
  if (!el) {
    const box = document.createElement('div');
    box.className = 'plotBox';
    box.innerHTML = `<div class="flex plotTitle"><b>${esc(title)}</b><div class="keys"></div></div>
      <div class="waveBar">
        <button data-wave="scroll">${d.live && !independent ? '实时滚动' : '滚动'}</button><button data-wave="pause">暂停</button>
        <button data-wave="full">全程</button>
        <button data-wave="x-" title="缩小时间轴">横−</button><button data-wave="x+" title="放大时间轴">横＋</button>
        <button data-wave="y-" title="缩小纵轴">纵−</button><button data-wave="y+" title="放大纵轴">纵＋</button>
        <button data-wave="reset">复位</button><small></small>
      </div><canvas class="plot" title="滚轮横向缩放，Shift + 滚轮纵向缩放；拖动平移"></canvas>`;
    el = box.querySelector('canvas');
    el.plotTitle = title;
    el.wave = { mode: d.live && !independent ? 'scroll' : 'full', span: 10000, y: 1, offset: 0, cursor: 0 };
    if (independent) el.dataset.static = 'true';
    installWaveControls(el);
  }
  if (el.parentNode.parentNode !== host) host.append(el.parentNode);
  host.plotCache?.delete(title);
  el.config = { lines, duration: duration || 1, unit, fitRange };
  drawPlot(el);
  return el;
}
function refreshPlots(host, renderContent) {
  const cache = new Map();
  const reuse = d.live && host.plotSession === d.session;
  if (reuse) {
    for (const el of host.querySelectorAll('.plot')) cache.set(el.plotTitle, el);
  }
  host.plotSession = d.live ? d.session : null;
  host.plotCache = cache;
  // 工作台轮询时不移除 canvas，避免中断拖动或丢失按钮焦点。
  if (!reuse || host === $tools || !cache.size) host.replaceChildren();
  try { renderContent(); } finally {
    for (const el of cache.values()) el.parentNode.remove();
    host.plotCache = null;
  }
}
function installWaveControls(el) {
  const s = el.wave;
  function freeze() {
    if (!el.frozen) el.frozen = { ...el.config, at: el.range.at };
    s.mode = 'pause';
    s.end = el.range.end;
    s.span = el.range.span;
  }
  function zoom(axis, factor, anchor = 0.5) {
    if (axis === 'y') s.y = Math.max(0.05, Math.min(1000, s.y * factor));
    else {
      if (s.mode === 'full') freeze();
      const before = el.range.span;
      s.span = Math.max(10, Math.min(Math.max(el.config.duration, 120000), before / factor));
      if (s.mode === 'pause') s.end += (s.span - before) * (1 - anchor);
    }
    drawPlot(el);
  }
  function playStatic(now) {
    if (!el.isConnected || !el.clientWidth || s.mode !== 'scroll') return;
    s.cursor = Math.min(el.config.duration, s.cursor + now - s.last);
    s.last = now;
    drawPlot(el);
    if (s.cursor >= el.config.duration) { freeze(); drawPlot(el); }
    else s.frame = requestAnimationFrame(playStatic);
  }
  el.parentNode.querySelector('.waveBar').onclick = (event) => {
    const op = event.target.dataset.wave;
    if (!op) return;
    if (op.length === 2) return zoom(op[0], op[1] === '+' ? 1.5 : 1 / 1.5);
    cancelAnimationFrame(s.frame);
    if (op === 'pause') freeze();
    else {
      el.frozen = null;
      if (op === 'reset') Object.assign(s, { y: 1, offset: 0, span: 10000 });
      if (op === 'scroll' && s.mode === 'full') s.span = 10000;
      s.mode = op === 'reset' ? (d.live && !el.dataset.static ? 'scroll' : 'full') : op;
      if (s.mode === 'scroll' && el.dataset.static) {
        if (s.cursor >= el.config.duration) s.cursor = 0;
        s.last = performance.now();
        s.frame = requestAnimationFrame(playStatic);
      } else if (op === 'scroll' && !d.live && !playing) $('play').click();
    }
    drawPlot(el);
  };
  el.onwheel = (e) => {
    e.preventDefault();
    zoom(e.shiftKey ? 'y' : 'x', e.deltaY < 0 ? 1.25 : 0.8, (e.offsetX - 53) / (el.clientWidth - 72));
  };
  let start;
  el.onpointerdown = (e) => {
    if (e.button !== 0) return;
    el.setPointerCapture(e.pointerId);
    start = { x: e.clientX, y: e.clientY, end: el.range.end, offset: s.offset };
  };
  el.onpointermove = (e) => {
    if (!start) return;
    const dx = e.clientX - start.x, dy = e.clientY - start.y;
    if (!start.moved && Math.hypot(dx, dy) < 4) return;
    if (!start.moved) freeze();
    start.moved = true;
    s.end = start.end - dx * s.span / (el.clientWidth - 72);
    s.offset = start.offset + dy / (el.clientHeight - 29) / s.y;
    drawPlot(el);
  };
  el.onpointercancel = () => { start = null; };
  el.onpointerup = (e) => {
    if (start && !start.moved && !d.live && !el.dataset.static) {
      const ms = el.range.end + ((e.offsetX - 53) / (el.clientWidth - 72) - 1) * el.range.span;
      if (el.frozen) el.frozen.at = ms;
      jump(ms);
      el.afterJump?.();
    }
    start = null;
  };
}
function drawPlot(el) {
  const ctx = canvas(el);
  if (!ctx) return;
  const [c, w, h] = ctx, s = el.wave;
  const { lines, duration, unit, fitRange } = el.frozen || el.config;
  const at = el.frozen?.at ?? (el.dataset.static ? s.cursor : t);
  const earliest = d.live && !el.dataset.static ? Math.min(duration - 1, ...lines.map(l => l.points[0][0])) : 0;
  const span = s.mode === 'full' ? Math.max(1, duration - earliest) : s.span;
  const end = s.mode === 'full' ? duration : Math.max(span, Math.min(duration, s.mode === 'pause' ? s.end : at));
  const begin = end - span;
  el.range = { at, end, span };
  const box = el.parentNode;
  if (el.legendLines !== lines) {
    box.querySelector('.keys').innerHTML = lines.map((l, i) => `<span class="key"><i style="height:3px;background:${colors[i % colors.length]}"></i>${esc(l.name)}</span>`).join('');
    el.legendLines = lines;
  }
  if (el.lastMode !== s.mode) {
    box.querySelectorAll('[data-wave]').forEach((b) => b.classList.toggle('on', b.dataset.wave === s.mode));
    el.lastMode = s.mode;
  }
  const label = `${fmt(span / 1000, unit === '行' ? 0 : 2)} ${unit} · 纵 ${fmt(s.y)}×`;
  const info = box.querySelector('.waveBar small');
  if (info.textContent !== label) info.textContent = label;
  let low = fitRange ? Infinity : 0, high = fitRange ? -Infinity : 0;
  const slices = lines.map(({points}) => {
    const first = Math.max(0, lastIndex(points, begin)), last = Math.min(points.length, lastIndex(points, end) + 2);
    for (let i = first; i < last; i++) {
      low = Math.min(low, points[i][1]); high = Math.max(high, points[i][1]);
    }
    return [first, last];
  });
  if (!Number.isFinite(low)) { low = 0; high = 1; }
  const height = (high - low || (fitRange ? 0.001 : 1)) * 1.1;
  const mid = (high + low) / 2 + s.offset * height;
  low = mid - height / (2 * s.y); high = mid + height / (2 * s.y);
  const X = (ms) => 53 + ((w - 72) * (ms - begin)) / span,
    Y = (v) => 8 + ((h - 29) * (high - v)) / (high - low);
  c.font = '11px system-ui';
  c.fillStyle = '#61798e';
  c.textAlign = 'right';
  c.lineWidth = 1;
  const count = h < 110 ? 2 : 4;
  for (let i = 0; i <= count; i++) {
    const v = low + ((high - low) * i) / count, y = Y(v);
    c.beginPath(); c.moveTo(53, y); c.lineTo(w - 19, y);
    c.strokeStyle = '#dae4ec'; c.stroke();
    c.fillText(fmt(v, high - low > 20 ? 0 : high - low < 0.1 ? 4 : high - low < 1 ? 2 : 1), 47, y + 4);
  }
  c.textAlign = 'center';
  const ticks = w < 400 ? 3 : w < 720 ? 5 : 8;
  for (let i = 0; i <= ticks; i++) {
    const ms = begin + span * i / ticks;
    c.fillText(fmt(ms / 1000, unit === '行' ? 0 : span < 100 ? 3 : span < 1000 ? 2 : 1) + unit, X(ms), h - 3);
  }
  c.save(); c.beginPath(); c.rect(50, 4, w - 66, h - 21); c.clip();
  lines.forEach((l, i) => {
    const [first, last] = slices[i];
    c.beginPath();
    let prev = -1;
    c.strokeStyle = colors[i % colors.length];
    c.lineWidth = 1.7;
    const gap = Math.max(400, 3 * (l.points.at(-1)[0] - l.points[0][0]) / Math.max(1, l.points.length - 1));
    for (let j = first; j < last; j++) {
      const [ms, v] = l.points[j];
      if (prev < 0 || ms - prev > gap) c.moveTo(X(ms), Y(v));
      else c.lineTo(X(ms), Y(v));
      prev = ms;
    }
    c.stroke();
    const r = l.points.length === 1 ? l.points[0] : l.points[lastIndex(l.points, at)];
    if (r && (l.points.length === 1 || (at - r[0] < 500 && !el.dataset.static))) {
      c.fillStyle = c.strokeStyle; c.beginPath(); c.arc(X(r[0]), Y(r[1]), 3, 0, Math.PI * 2); c.fill();
    }
  });
  if (!el.dataset.static || s.mode !== 'full') {
    c.strokeStyle = '#1c3a54'; c.lineWidth = 1; c.beginPath(); c.moveTo(X(at), 3); c.lineTo(X(at), h - 19); c.stroke();
  }
  c.restore();
}
function signalName(k, data = d) {
  return k === 'feedback' && data.mode === 'sim' ? '仿真轮速' : signals[k];
}
function fresh(k, limit) {
  const row = sample(k);
  return row && t - row[0] <= limit ? row : null;
}
function liveHealth() {
  const sim = mode === 'sim', launch = d.launch || {};
  const gt = sim && launch.task !== 'mapping' && launch.localization_mode === 'ground_truth';
  const frontKey = gt ? 'odom' : d.lidar ? 'lidar' : 'odom';
  const front = fresh(frontKey, 600), matches = fresh('matches', 700), diag = fresh('bridge', 1200)?.[1];
  const zlio = !gt && (launch.localization_frontend === 'zlio' || !!d.matches);
  let frontState = front ? '位姿有帧' : d[frontKey] ? '位姿超时' : '等待位姿';
  let frontColor = front ? 'info' : 'warn';
  if (front && zlio) {
    if (diag?.level > 0) frontState = diag.label?.split(':').at(-1) || '前端告警';
    else if (!matches) frontState = d.matches ? '匹配超时' : '等待匹配';
    else if (matches[2] === 0 || matches[1] < 30) frontState = '匹配不足';
    else frontState = '正常';
    frontColor = frontState === '正常' ? 'ok' : 'warn';
  }
  const loc = fresh('loc', 1200), correction = sample('correction');
  const tfFresh = correction && (d.staticTF || (d.tfAge != null && d.tfAge < 1200));
  const disabled = gt || launch.backend_enabled === false || launch.localization_backend === 'none' || (d.staticTF && !d.loc);
  let backState = disabled ? '未启用' : d.loc ? '状态超时' : '无健康报告';
  let backColor = disabled ? 'idle' : d.loc ? 'warn' : 'info';
  if (!disabled && !d.loc && launch.localization_backend === 'small_gicp') {
    backState = tfFresh ? 'TF 有帧' : '等待 TF';
    backColor = tfFresh ? 'info' : 'warn';
  }
  if (loc) {
    const trusted = loc[2] === 'true', frozen = loc[5] === 'true';
    backState = `${loc[1]} · ${frozen ? '冻结' : trusted ? '可信' : '不可信'}`;
    backColor = loc[1] === 'NORMAL' && trusted && !frozen ? 'ok' : 'warn';
  }
  if (correction && !tfFresh) { backState += ' · TF 超时'; backColor = 'warn'; }
  if (loc && !correction) { backState += ' · 无 TF'; backColor = 'warn'; }
  const fb = fresh('feedback', 500);
  const serial = sim ? '不适用' : fb ? '收到反馈' : d.feedback ? '反馈超时' : launch.start_chassis === false ? '未启用' : '未收到反馈';
  return { frontKey, front, frontState, frontColor, matches, gt, zlio, loc, correction: tfFresh ? correction : null,
    backState, backColor, serial, serialColor: sim || serial === '未启用' ? 'idle' : fb ? 'ok' : 'warn' };
}
function liveMetrics() {
  const h = liveHealth(), v = fresh(d.measured, 500), host = d.host;
  const card = (title, state, cls, values, foot) => `<article class="panel"><div class="flex"><b>${esc(title)}</b><span class="status ${cls}">${esc(state)}</span></div><div class="metricValues">${values.map(([name, value, unit]) => `<span>${esc(name)} <b>${esc(value)}</b>${esc(unit)}</span>`).join('')}</div><small>${esc(foot)}</small></article>`;
  const pose = (r) => [['X', fmt(r?.[1], 3), ' m'], ['Y', fmt(r?.[2], 3), ' m'], ['Yaw', fmt(deg(r?.[3]), 1), '°']];
  $('liveMetrics').innerHTML = [
    card('速度反馈', v ? signalName(d.measured) : '等待反馈', v ? 'info' : 'warn',
      [['vx', fmt(v?.[1], 3), ' m/s'], ['vy', fmt(v?.[2], 3), ' m/s'], ['wz', fmt(v?.[3], 3), ' rad/s']],
      `${v?.[5] || '源坐标系'} · ${mode === 'sim' ? '真值优先，其次轮速、里程计' : 'chassis_speed · 非指令速度'}`),
    card('定位前端', h.frontState, h.frontColor, pose(h.front),
      [h.gt ? '仿真真值' : h.zlio ? 'ZLIO' : d.launch?.localization_frontend, h.frontKey === 'lidar' ? 'lidar_odometry' : 'odometry', h.front?.[4], h.matches && `匹配 ${h.matches[1]}`].filter(Boolean).join(' · ')),
    card('定位后端修正', h.backState, h.backColor, pose(h.correction),
      `map → odom${d.staticTF ? ' · 静态 TF' : ''}${d.launch?.localization_backend === 'small_gicp' ? ' · small_gicp' : ''}${h.loc?.[4] ? ' · ' + h.loc[4] : ''}`),
    card('整机资源', `串口 · ${h.serial}`, h.serialColor,
      [['CPU', fmt(host?.[0], 1), '%'], ['内存', fmt(host?.[1], 1), '%']],
      `${host ? `${fmt(host[2], 1)} / ${fmt(host[3], 1)} GiB` : '等待系统采样'} · ${mode === 'sim' ? '仿真不使用串口' : '按底盘反馈判断，非端口自检'}`),
  ].join('');
}
function resourcePlots(box) {
  for (const [i, name] of [[1, 'CPU'], [2, '内存']])
    plot(box, `${name} 占用 · %`, [series('resources', '整机', r => r[i])]);
}
function speedChart() {
  const box = $('speedPlot');
  const keys = [d.cmd, d.measured].filter(Boolean);
  refreshPlots(box, () => {
    if (keys.length) plot(box, '平移速度 · m/s', keys.map((k) => series(k, signalName(k), norm)));
    else box.innerHTML = blank(d.live ? '等待实时速度数据' : '本包未记录速度');
  });
  if (!d.live) return;
  liveMetrics();
  const plots = $('livePlots');
  refreshPlots(plots, () => {
    const sources = [d.cmd, ...(mode === 'sim' ? ['truthVel', 'feedback'] : ['feedback']), 'odomVel'].filter(k => d[k]);
    for (const [i, name] of [[1, 'vx · m/s'], [2, 'vy · m/s'], [3, 'wz · rad/s']])
      plot(plots, name, sources.map(k => series(k, signalName(k), r => r[i])));
    resourcePlots(plots);
    const { frontKey } = liveHealth();
    for (const [key, title] of [[frontKey, '前端位姿'], ['correction', '后端修正']]) {
      plot(plots, title + ' · m', [series(key, 'X'), series(key, 'Y', r => r[2])], d.end, false, 's', true);
      plot(plots, title + ' · °', [series(key, 'Yaw', r => deg(r[3]))], d.end, false, 's', true);
    }
    plot(plots, '前端匹配数', [series('matches', '匹配点')]);
  });
}
function moduleRows() {
  const out = [];
  function row(k, title, state, desc, topic, tool, cl = 'ok', limit = 0) {
    const r = sample(k),
      age = r ? t - r[0] : 0;
    const off = !r,
      late = limit && age > limit;
    out.push([
      title,
      off ? (d[k] ? '等待' : d.live ? '未接收' : '未录制') : late ? '陈旧' : state,
      off ? 'idle' : late ? 'warn' : cl,
      off ? (d[k] ? '等待首帧' : d.live ? '当前无此话题' : '包中无此话题') : late ? `${age} ms 前` : desc,
      k,
      topic,
      tool,
    ]);
  }
  const p = sample('track'),
    loc = sample('loc'),
    a = sample('nav'),
    m = sample('mpc')?.[1],
    l = sample('matches'),
    pr = sample('planner')?.[1],
    plan = sample('plan'),
    local = sample('local');
  const state = a ? actions[a[1]] : '',
    why = m?.stop_reason;
  if (d.nav)
    row(
      'nav',
      '任务 / Nav2',
      state || '未知',
      `Action · ${state}`,
      'navigate_to_pose/_action/status',
      'data',
      a?.[1] > 4 ? 'warn' : 'info',
    );
  if (d.imu)
    row('imu', 'IMU', '有帧', `ωz ${fmt(sample('imu')?.[1])} rad/s`, 'livox/imu', 'yaw', 'ok', 180);
  if (!d.live && (d.matches || mode === 'real'))
    row(
      'matches',
      '定位前端 · ZLIO',
      '有帧',
      `匹配 ${l?.[1]} 点${l?.[2] === 0 ? ' · 无更新' : ''}`,
      'zlio/frame · zlio_bridge/matches',
      'lio',
      'ok',
      350,
    );
  if (!d.live && (d.loc || mode === 'real'))
    row(
      'loc',
      '定位后端',
      loc?.[1] || '未知',
      `位姿${loc?.[2] === 'true' ? '可信' : '未确认'} · epoch ${loc?.[3] ?? '—'}`,
      'backend_node/localization_state',
      'correction',
      loc?.[1] === 'NORMAL' && loc[2] === 'true' ? 'ok' : 'warn',
      250,
    );
  if (d.live) {
    const h = liveHealth();
    out.push(['定位前端', h.frontState, h.frontColor, h.matches ? `匹配 ${h.matches[1]} 点` : h.frontKey,
      h.frontKey, h.frontKey === 'lidar' ? 'lidar_odometry' : 'odometry', 'lio']);
    out.push(['定位后端', h.backState, h.backColor, h.loc?.[4] || 'map → odom', d.loc ? 'loc' : 'correction',
      d.loc ? 'backend_node/localization_state' : 'tf / tf_static', 'correction']);
    out.push(['串口', h.serial, h.serialColor, mode === 'sim' ? '仿真不使用串口' : '按底盘回传判断',
      'feedback', 'chassis_speed', 'speed']);
  }
  if (d.backendPose)
    row(
      'backendPose',
      '后端位姿',
      '有帧',
      `Z ${fmt(sample('backendPose')?.[6], 3)} m`,
      'backend_node/localization_pose',
      'correction',
      'ok',
      300,
    );
  if (d.terrain || d.registered) {
    const key = d.terrain ? 'terrain' : 'registered';
    row(
      key,
      key === 'terrain' ? '地形感知' : '配准点云',
      '有帧',
      `${sample(key)?.[1]} 点`,
      key === 'terrain' ? 'terrain_map' : 'registered_scan',
      'cloud',
      'ok',
      400,
    );
  }
  row(
    'track',
    d.trackSource === 'truth' ? '仿真真值' : '定位 / 里程计',
    '有帧',
    `${fmt(p?.[1])}, ${fmt(p?.[2])} m`,
    d.trackSource === 'truth' ? 'chassis_odometry_gt' : 'odometry · tf',
    'lio',
    'ok',
    500,
  );
  if (d.fixed || d.correction || d.tfPose) {
    const k = d.correction ? 'correction' : d.fixed ? 'fixed' : 'tfPose';
    row(
      k,
      'TF 坐标变换',
      d.fixed || d.staticTF ? '静态' : '有帧',
      k === 'tfPose' ? 'odom → gimbal_yaw' : 'map → odom',
      'tf · tf_static',
      k === 'tfPose' ? 'yaw' : 'correction',
      'info',
      d.fixed || d.staticTF ? 0 : d.live ? 1200 : 500,
    );
  }
  if (d.plan || mode === 'sim')
    row(
      'plan',
      '全局规划',
      '已收到',
      `${plan?.[1].length} 点 · 路径 ${lastIndex(d.plan) + 1}`,
      'plan',
      'paths',
      'info',
    );
  if (d.smooth)
    row(
      'smooth',
      '路径平滑',
      '已收到',
      `${sample('smooth')?.[1].length} 个路径点`,
      'plan_smoothed',
      'paths',
      'info',
    );
  if (d.local || d.planner || mode === 'sim') {
    const key = d.planner ? 'planner' : 'local';
    row(
      key,
      '局部规划 · MINCO',
      pr ? (pr.planning_result === 'success' ? '成功' : '检查') : '有轨迹',
      pr
        ? `规划 ${fmt(+pr.planning_time_ms)} ms`
        : `${local?.[1].length} 点 · ${fmt(lengthOf(local?.[1] || []))} m`,
      d.planner
        ? 'planning/diagnostics'
        : d.trajectory && d.trajectory === d.local
          ? 'planning/minco_trajectory'
          : 'FollowPath/minco_trajectory',
      'minco',
      pr && pr.planning_result !== 'success' ? 'warn' : 'ok',
      800,
    );
  }
  if (d.mpc || mode === 'sim')
    row(
      'mpc',
      '跟踪控制 · MPC',
      why === 'terminal_stop' ? '停车' : why && why !== 'none' ? '等待' : +m?.level > 0 ? '检查' : '有诊断',
      why && why !== 'none' ? why : `控制 ${fmt(+m?.total_control_time_ms)} ms`,
      'FollowPath/diagnostics',
      'minco',
      why && why !== 'none' ? 'warn' : 'ok',
      1100,
    );
  if (d.transform)
    row(
      'transform',
      '变换诊断',
      +sample('transform')?.[1].level ? '检查' : '有诊断',
      sample('transform')?.[1].msg || '—',
      'fake_vel_transform/diagnostics',
      'speed',
      'info',
      1200,
    );
  if (d.fake && d.body)
    row(
      'body',
      '速度变换',
      '有输出',
      `${fmt(norm(sample('body')))} m/s`,
      'cmd_vel_nav_fake → cmd_vel_nav_body',
      'speed',
      'info',
      300,
    );
  if (mode === 'real' && d.joint)
    row(
      'joint',
      '关节角',
      '已采集',
      `${fmt(deg(sample('joint')?.[1]), 1)}°`,
      'gimbal_joint_angle',
      'yaw',
      'info',
      400,
    );
  const k = mode === 'real' ? 'feedback' : d.sim ? 'sim' : 'odomVel';
  if (k !== 'odomVel' || !d.truth)
    row(
      k,
      mode === 'real' ? '底盘反馈' : d.sim ? '仿真执行指令' : '里程计速度',
      '已采集',
      `${fmt(norm(sample(k)))} m/s`,
      k === 'feedback' ? 'chassis_speed' : k === 'sim' ? 'cmd_vel_sim' : 'odometry',
      'speed',
      'info',
      400,
    );
  return out;
}
function openDetail(i) {
  if (!rows[i]) return;
  const detail = $('detail');
  const previous = detail.open && detail.dataset.key === rows[i][4] ? $('mini')?.querySelector('canvas') : null;
  const scroll = previous ? detail.scrollTop : 0;
  const expanded = previous && detail.querySelector('details')?.open;
  detail.dataset.key = rows[i][4];
  if (!previous) pause();
  const [title, state, cl, desc, key, topic, target] = rows[i],
    r = sample(key),
    arr = d[key] || [],
    body = $('detailBody');
  $('detailTitle').textContent = title;
  const j = lastIndex(arr);
  let start = j;
  while (start > 0 && arr[start - 1][0] >= t - 2000) start--;
  const span = j >= 0 ? r[0] - arr[start][0] : 0;
  let html =
    `<p class="${cl} dot">${esc(state)}　${esc(desc)}</p><p><code>${esc(topic)}</code></p>` +
    stats([
      ['光标时刻', sec(t) + ' s'],
      ['距上次记录', r ? t - r[0] + ' ms' : '—'],
      ['已收 / 全包', `${j + 1} / ${arr.length}`],
      [
        d.decimated && key === 'local' ? '抽样后频率' : '近 2 s 接收频率',
        span ? fmt(((j - start) * 1000) / span, 1) + ' Hz' : '—',
      ],
    ]);
  let graph = [];
  const details = [];
  if (d.decimated && key === 'local')
    html += note('内置示例仅保留约 1/3 的局部路径帧。要查看原始频率，请导入完整 .db3。');
  if (r) {
    if (['local', 'smooth', 'plan'].includes(key)) {
      const ps = r[1];
      details.push(
        ['坐标系', r[2]],
        ['路径点', ps.length],
        ['折线长度', fmt(lengthOf(ps)) + ' m'],
        ['起点', ps[0]?.map((n) => fmt(n)).join(', ')],
        [
          '终点',
          ps
            .at(-1)
            ?.map((n) => fmt(n))
            .join(', '),
        ],
      );
      graph = [
        series(key, target === 'minco' ? 'MINCO / MPC 轨迹长度 · m' : '全局路径与平滑路径长度 · m', (v) =>
          lengthOf(v[1]),
        ),
      ];
    } else if (key === 'mpc' || key === 'planner') {
      const field = key === 'mpc' ? 'total_control_time_ms' : 'planning_time_ms';
      graph = [series(key, '诊断耗时 · ms', (v) => +v[1][field])];
      for (const k of [
        'stop_reason',
        'planning_result',
        'external_validation_result',
        'trajectory_id',
        'goal_epoch',
        'path_version',
        'map_version',
        'limits_version',
        'trajectory_age',
        'state_age',
        'map_age',
        'command_age',
        'planning_time_ms',
        'total_control_time_ms',
        'mpc_solve_time_pass1_ms',
        'mpc_solve_time_pass2_ms',
        'qp_status',
        'qp_iterations',
        'max_constraint_violation',
        'minimum_clearance',
        'maximum_speed',
        'maximum_acceleration',
        'cross_track_error',
        'along_track_error',
        'validation_time_ms',
        'costmap_snapshot_ms',
        'esdf_build_ms',
        'esdf_reused',
        'frontend_time_ms',
        'pre_time_ms',
        'finely_time_ms',
        'replan_type',
        'switched_trajectory_count',
        'rejected_stale_result_count',
        'missed_deadline_count',
        'rejected_spin_request_count',
        'recovery_active',
        'recovery_trigger',
        'recovery_exit',
        'recovery_failures',
        'recovery_enter_count',
        'recovery_command_count',
      ])
        if (k in r[1]) details.push([k, r[1][k]]);
      const history = (d[key] || []).map((x) => x[1]).filter((v) => v);
      const counts = (field) =>
        Object.entries(
          history.reduce((m, v) => {
            const q = v[field];
            if (q !== undefined && q !== '') m[q] = (m[q] || 0) + 1;
            return m;
          }, {}),
        ).sort((a, b) => b[1] - a[1]);
      const resultCounts = counts('planning_result'),
        stopCounts = counts('stop_reason'),
        validationCounts = counts('external_validation_result');
      if (resultCounts.length || stopCounts.length || validationCounts.length) {
        html += note(
          '结果分布 · planning_result: ' +
            resultCounts
              .slice(0, 5)
              .map((x) => x[0] + ' × ' + x[1])
              .join('，') +
            (stopCounts.length
              ? '；stop_reason: ' +
                stopCounts
                  .slice(0, 5)
                  .map((x) => x[0] + ' × ' + x[1])
                  .join('，')
              : '') +
            (validationCounts.length
              ? '；external_validation_result: ' +
                validationCounts
                  .slice(0, 5)
                  .map((x) => x[0] + ' × ' + x[1])
                  .join('，')
              : ''),
        );
      }
      html += note(
        '诊断发布频率不是算法执行频率，耗时统计仅覆盖本包可见样本。规划后端重点排查版本一致性、结果拒绝/过期、净空和验证前缀；控制器重点排查 stop_reason、command_age、轨迹年龄和恢复计数。',
      );
    } else if (key === 'transform') details.push(...Object.entries(r[1]));
    else if (key === 'loc') {
      const loc = d.loc || [],
        trusted = loc.filter((x) => x[2] === 'true').length;
      const transitions = loc.filter((x, i) => i === 0 || x[1] !== loc[i - 1][1] || x[2] !== loc[i - 1][2]);
      details.push(
        ['状态', r[1]],
        ['pose_trusted', r[2]],
        ['epoch', r[3]],
        ['tf_frozen', r[5]],
        ['原因', r[4]],
        ['状态样本', loc.length],
        ['可信样本', `${trusted} / ${loc.length}`],
        ['可信比例', loc.length ? fmt((trusted * 100) / loc.length, 1) + '%' : '—'],
        ['状态切换次数', Math.max(0, transitions.length - 1)],
      );
      graph = [series('loc', '可信度', (x) => (x[2] === 'true' ? 1 : 0))];
      html += note(
        '定位后端排障顺序：先看状态是否陈旧，再看 pose_trusted / tf_frozen / epoch，最后对照 map→odom 修正和前端帧更新。NORMAL 只代表后端当前状态，不等于消息仍在持续更新。',
      );
    } else if (key === 'nav')
      details.push(['Action 状态码', r[1]], ['目标 XY', sample('goal')?.slice(1).join(', ')]);
    else if (['track', 'correction', 'fixed', 'tfPose', 'backendPose', 'lidar', 'odom'].includes(key)) {
      details.push(
        ['参考系', r[4]],
        ['X (m)', fmt(r[1], 4)],
        ['Y (m)', fmt(r[2], 4)],
        ['Z (m)', fmt(r[6], 4)],
        ['航向角', fmt(deg(r[3])) + '°'],
      );
      graph = axes.map(([name, i]) => series(key, name + ' · m', (v) => v[i]));
    } else if (key in signals) {
      details.push(
        ['vx', fmt(r[1], 3) + ' m/s'],
        ['vy', fmt(r[2], 3) + ' m/s'],
        ['wz', fmt(r[3], 3) + ' rad/s'],
      );
      graph = [series(key, '平移 · m/s', norm)];
    } else {
      details.push(['最新值', r[1]]);
      if (key === 'matches') details.push(['激光更新', r[2]], ['epoch', r[3]]);
      graph = [series(key, topic)];
    }
  } else
    html += note(
      arr.length ? '当前时刻还没有首条消息，可跳到首帧查看。' : '这份记录没有该话题，不代表模块故障。',
    );
  body.innerHTML =
    html +
    details.map((x) => kv(...x)).join('') +
    `<div id="mini"></div>` +
    (r && ['mpc', 'planner'].includes(key)
      ? `<details><summary>完整诊断字段</summary>${Object.entries(r[1])
          .map((p) => kv(...p))
          .join('')}</details>`
      : '') +
    `<button class="outline" id="more">打开${tools.find((a) => a[1] === target)[0]} →</button>` +
    (arr.length ? '<button class="outline" id="first">跳到首帧</button>' : '');
  if (!$('detail').open) $('detail').showModal();
  if (expanded && body.querySelector('details')) body.querySelector('details').open = true;
  if (graph.length) {
    if (previous) $('mini').plotCache = new Map([['全包记录', previous]]);
    plot($('mini'), '全包记录', graph);
    const el = $('mini').querySelector('canvas');
    if (el)
      el.afterJump = () => openDetail(i);
  }
  detail.scrollTop = scroll;
  $('more').onclick = () => {
    $('detail').close();
    tool = target;
    setPage('tools');
  };
  if ($('first'))
    $('first').onclick = () => {
      jump(arr[0][0]);
      openDetail(i);
    };
}
function save(name, text, type = 'text/csv;charset=utf-8') {
  const url = URL.createObjectURL(new Blob([text], { type })),
    a = document.createElement('a');
  a.href = url;
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(url), 2000);
}
function download(host, caption, fn) {
  const b = document.createElement('button');
  b.className = 'outline';
  b.textContent = caption;
  b.onclick = fn;
  host.append(b);
}
function csv(name, head, rows) {
  save(
    name + '.csv',
    [head, ...rows]
      .map((row) =>
        row
          .map((n) =>
            typeof n === 'number'
              ? n
              : '"' +
                String(n ?? '')
                  .replace(/^[=+@-]/, "'$&")
                  .replaceAll('"', '""') +
                '"',
          )
          .join(','),
      )
      .join('\n'),
  );
}
const $tools = $('toolContent');
const add = (html) => $tools.insertAdjacentHTML('beforeend', html);
const toolGroups = [...new Set(tools.map(([, , , group]) => group))];
$('toolNav').innerHTML = toolGroups
  .map((group) => {
    const children = tools.filter((x) => x[3] === group);
    const items = children
      .map(
        ([label, id]) => `<button data-tool="${id}" class="toolItem">${label.split('：').at(-1)}</button>`,
      )
      .join('');
    return `<details class="toolGroup" name="moduleTools"><summary>${group}<small>${children.length}</small></summary><div>${items}</div></details>`;
  })
  .join('');
const axes = [
  ['X', 1],
  ['Y', 2],
  ['Z', 6],
];
const poseLabels = {
  rawPose: '前端原始',
  lidar: '雷达里程计',
  odom: '导航位姿',
  truth: '仿真真值',
  tfPose: '车体 TF',
  backendPose: '后端位姿',
  correction: 'map → odom',
  fixed: '静态 map → odom',
  track: '工作台轨迹',
};
function posePanel(keys) {
  const available = keys.filter((k) => d[k]?.length);
  add('<div id="poseReadout"></div>');
  if (!available.length) return add(blank('本包未录制对应位姿。'));
  add(note('坐标值保留各自的参考系与测量原点。曲线点选可跳转；未录制的轴显示为 —，不补零。'));
  for (const [name, i] of axes) {
    const lines = available.map((k) => series(k, poseLabels[k] + ' · ' + d[k][0][4], (r) => r[i]));
    if (lines.some((l) => l.points.length))
      plot($tools, name + ' 位置 · m', lines, d.end, false, 's', true);
    else add(blank(name + ' 位置未录制'));
  }
  plot(
    $tools,
    '航向 · °',
    available.map((k) => series(k, poseLabels[k], (r) => (Number.isFinite(r[3]) ? deg(r[3]) : NaN))),
  );
  download($tools, '导出 XYZ 与航向 CSV', () =>
    csv(
      'positions',
      ['ms', 'source', 'frame', 'x_m', 'y_m', 'z_m', 'yaw_rad'],
      available
        .flatMap((k) => d[k].map((r) => [r[0], k, r[4], r[1], r[2], r[6], r[3]]))
        .sort((a, b) => a[0] - b[0]),
    ),
  );
  $('poseReadout').keys = available;
}
function positionReadout() {
  const box = $('poseReadout');
  if (!box) return;
  const keys = box.keys || [],
    loc = tool === 'correction' && sample('loc');
  const signature =
    keys.map((k) => sample(k)?.[0]).join(',') + ':' + (loc?.[0] ?? '') + ':' + Math.floor(t / 100);
  if (box.dataset.sig === signature) return;
  box.dataset.sig = signature;
  box.innerHTML =
    (loc
      ? stats([
          ['上次状态', loc[1]],
          ['状态间隔', `${t - loc[0]} ms`],
          ['位姿可信', loc[2]],
          ['TF 冻结', loc[5]],
          ['Epoch', loc[3]],
          ['代次', loc[6]],
          ['位姿修订', loc[7]],
          ['估计失败计数', loc[8]],
        ]) + note((t - loc[0] > (d.live ? 1200 : 250) ? '状态已陈旧。' : '') + (loc[4] || '未记录原因'))
      : '') +
    (keys.length
      ? table(
          ['来源', '参考系', 'X (m)', 'Y (m)', 'Z (m)', '航向 (°)', '距记录 ms'],
          keys.map((k) => {
            const r = sample(k);
            return [
              poseLabels[k],
              r?.[4],
              ...axes.map(([, i]) => fmt(r?.[i], 4)),
              fmt(deg(r?.[3])),
              r ? t - r[0] : null,
            ];
          }),
        )
      : '');
}
$('toolNav').onclick = (e) => {
  if (e.target.dataset.tool) showTool(e.target.dataset.tool);
};
function showTool(id) {
  if (tool !== id) $tools.plotSession = null;
  refreshPlots($tools, () => renderTool(id));
}
function renderTool(id) {
  tool = id;
  all('[data-tool]').forEach((b) => {
    const selected = b.dataset.tool === id;
    b.classList.toggle('on', selected);
    b.setAttribute('aria-current', selected ? 'page' : 'false');
    if (selected) b.closest('details').open = true;
  });
  const [label, , source] = tools.find((x) => x[1] === id);
  $tools.innerHTML = `<div class="flex toolsTitle"><div><h2>${label}</h2><small>${source}</small></div><button class="plain" id="back">返回工作台 →</button></div>`;
  $('back').onclick = () => setPage('desk');
  if (id === 'speed') {
    const keys = speedKeys();
    if (!keys.length) return add(blank('该包没有可用速度话题'));
    add(
      note(
        '各曲线保留源坐标系。平移模长可跨旋转坐标系比较；分量未做坐标变换，不直接相减。指令取 ROS 话题，不是串口报文。',
      ),
    );
    add('<div id="current"></div>');
    for (const [label, fn] of [
      ['平移合速度 · m/s', norm],
      ['Vx · m/s', (r) => r[1]],
      ['Vy · m/s', (r) => r[2]],
      ['ωz · rad/s', (r) => r[3]],
    ])
      plot(
        $tools,
        label,
        keys.map((k) => series(k, signalName(k), fn)),
      );
    plot($tools, '关节角 · °', [series('joint', '关节', (r) => deg(r[1])), series('offset', '偏角')]);
    download($tools, '导出速度 CSV', () =>
      csv(
        'velocity',
        ['ms', 'signal', 'vx', 'vy', 'wz', 'speed'],
        keys
          .flatMap((k) => d[k].map((r) => [r[0], k, ...r.slice(1, 4), norm(r)]))
          .sort((a, b) => a[0] - b[0]),
      ),
    );
  } else if (id === 'paths' || id === 'minco') {
    add(
      note(
        '按光标查看各级路径；保留原始坐标系与版本，地图显示按 TF 对齐。规划前端看 plan / plan_smoothed，规划后端看 MINCO 轨迹、规划诊断和验证结果。缺少对应消息时不会用其他路径替代。',
      ),
    );
    add('<div id="current"></div>');
    const keys = (id === 'minco' ? ['local', 'prediction', 'input'] : ['plan', 'smooth']).filter(
      (k) => d[k],
    );
    plot(
      $tools,
      '路径长度 · m',
      keys.map((k) => series(k, layerDefs.find((x) => x[0] === k)[1], (r) => lengthOf(r[1]))),
    );
    const planner = d.planner ? 'planner' : 'mpc';
    plot($tools, id === 'minco' ? '规划后端分段耗时 · ms' : '规划前端关联耗时 · ms', [
      series(planner, '规划', (r) => +r[1].planning_time_ms),
      series('mpc', '控制', (r) => +r[1].total_control_time_ms),
      series('mpc', 'QP 首轮', (r) => +r[1].mpc_solve_time_pass1_ms),
    ]);
    const timing = [
      [planner, 'planning_time_ms', '规划'],
      ['mpc', 'total_control_time_ms', '控制'],
      ['mpc', 'mpc_solve_time_pass1_ms', 'QP 首轮'],
    ]
      .map(([k, field, title]) => {
        const values = (d[k] || [])
          .map((r) => Number(r[1][field]))
          .filter((v) => Number.isFinite(v) && v > 0)
          .sort((a, b) => a - b);
        if (!values.length) return null;
        const percentile = (p) => {
          const rank = (values.length - 1) * p,
            j = Math.floor(rank);
          return fmt(values[j] + (rank - j) * (values[Math.ceil(rank)] - values[j]), 3);
        };
        return [title, values.length, percentile(0.5), percentile(0.95), percentile(0.99), percentile(1)];
      })
      .filter(Boolean);
    if (timing.length)
      add(
        table(
          [
            id === 'minco' ? 'MINCO / MPC 正耗时样本' : '规划关联正耗时样本',
            '条数',
            'P50 ms',
            'P95 ms',
            'P99 ms',
            '最大 ms',
          ],
          timing,
        ) + note('仅统计当前回放包中大于零的耗时样本，低频诊断不代表逐周期性能。'),
      );
    if (keys.length)
      download($tools, '导出当前路径 CSV', () =>
        csv(
          'paths',
          ['ms', 'layer', 'frame', 'index', 'x', 'y'],
          keys.flatMap((k) => {
            const r = sample(k);
            return r ? r[1].map(([x, y], i) => [r[0], k, r[2], i, x, y]) : [];
          }),
        ),
      );
  } else if (id === 'overlay') {
    add(note('仅叠加同一坐标系的轨迹。不同地图即使都叫 map 也可能不对齐，请选择同一场地的记录。'));
    add(
      '<select id="second" aria-label="叠加记录"><option value="">仅当前包</option></select><canvas id="overlay" class="wide" style="height:360px"></canvas><div id="pathsInfo"></div>',
    );
    for (const [i, e] of library.entries())
      if (e !== active && e.mode === mode) $('second').add(new Option(e.title, i));
    $('second').onchange = drawOverlay;
    drawOverlay();
    download($tools, '导出轨迹 CSV', () =>
      csv(
        'trajectory',
        ['ms', 'frame', 'x', 'y', 'z', 'yaw_rad'],
        d.track.map((r) => [r[0], r[4], r[1], r[2], r[6], r[3]]),
      ),
    );
  } else if (id === 'lio') {
    posePanel(['rawPose', 'lidar', 'odom', 'truth']);
    const errors = [],
      truth = d.truth || [];
    for (const r of d.odom || []) {
      const i = lastIndex(truth, r[0]);
      const p = [truth[i], truth[i + 1]]
        .filter((v) => v && v[4] && v[4] === r[4])
        .sort((a, b) => Math.abs(a[0] - r[0]) - Math.abs(b[0] - r[0]))[0];
      if (!p || Math.abs(p[0] - r[0]) > 50) continue;
      const dx = r[1] - p[1],
        dy = r[2] - p[2],
        dz = Number.isFinite(r[6]) && Number.isFinite(p[6]) ? r[6] - p[6] : null;
      const angle = r[3] - p[3];
      errors.push([
        r[0],
        dx,
        dy,
        dz,
        Math.hypot(dx, dy),
        Number.isFinite(r[3]) && Number.isFinite(p[3])
          ? deg(Math.atan2(Math.sin(angle), Math.cos(angle)))
          : null,
      ]);
    }
    if (errors.length) {
      const rmse = (i) => {
        const a = errors.filter((r) => Number.isFinite(r[i]));
        return a.length ? fmt(Math.sqrt(a.reduce((s, r) => s + r[i] ** 2, 0) / a.length), 4) + ' m' : '—';
      };
      const zCount = errors.filter((r) => Number.isFinite(r[3])).length;
      add(
        '<h3>导航位姿 − 仿真真值</h3>' +
          stats([
            ['配对样本', errors.length],
            ['X RMSE', rmse(1)],
            ['Y RMSE', rmse(2)],
            ['Z RMSE', rmse(3)],
            ['XY RMSE', rmse(4)],
          ]) +
          note(
            `按记录时刻最近邻匹配，同参考系、容差 50 ms。有效 Z 配对 ${zCount} / ${errors.length}。不同测量原点会引入固定偏移。`,
          ),
      );
      plot(
        $tools,
        '分轴位置误差 · m',
        ['ΔX', 'ΔY', 'ΔZ'].map((name, i) => series('errors', name, (r) => r[i + 1], { errors })),
      );
      plot($tools, '航向差 · °', [series('errors', 'ΔYaw', (r) => r[5], { errors })]);
    } else add(note('缺少同参考系真值，不能计算定位误差。仿真「常规往返」可查看 XY 与航向误差。'));
    plot($tools, '前端匹配数', [series('matches', '匹配点')]);
    plot($tools, '点云规模', [
      series('registered', '配准云'),
      series('terrain', '地形云'),
      series('raw', '原始云'),
    ]);
  } else if (id === 'correction') {
    posePanel(['backendPose', 'correction', 'fixed']);
    const a = d.correction || d.fixed || [];
    if (a.length) {
      const delta = a
        .slice(1)
        .map((r, i) => [
          r[0],
          Math.hypot(r[1] - a[i][1], r[2] - a[i][2]),
          deg(Math.atan2(Math.sin(r[3] - a[i][3]), Math.cos(r[3] - a[i][3]))),
          ...axes.map(([, j]) =>
            Number.isFinite(r[j]) && Number.isFinite(a[i][j]) ? r[j] - a[i][j] : null,
          ),
        ]);
      add(
        stats([
          ['变换类型', d.fixed || d.staticTF ? '静态' : '动态'],
          [
            '累计 XY 平移',
            fmt(
              delta.reduce((s, r) => s + r[1], 0),
              3,
            ) + ' m',
          ],
          ['XY 净位移', fmt(lengthOf([a[0], a.at(-1)], 1), 3) + ' m'],
          ['累计绝对转角', fmt(delta.reduce((s, r) => s + Math.abs(r[2]), 0)) + '°'],
        ]),
      );
      if (delta.length) {
        plot(
          $tools,
          '单步平移修正 · mm',
          ['ΔX', 'ΔY', 'ΔZ'].map((label, i) =>
            series('delta', label, (r) => (Number.isFinite(r[i + 3]) ? r[i + 3] * 1000 : null), { delta }),
          ),
        );
        plot($tools, '转角修正 · °', [series('delta', 'ΔYaw', (r) => r[2], { delta })]);
        download($tools, '导出修正量 CSV', () =>
          csv('corrections', ['ms', 'delta_xy_m', 'delta_deg', 'dx_m', 'dy_m', 'dz_m'], delta),
        );
      }
    } else add(blank('当前包未记录 map → odom'));
    add(
      '<h3>修正来源分解 · 独立历史样例</h3>' +
        note(
          '来源：backend_tilt_live_events.csv。按事件关联的 TF 步长求和，不代表当前回放；未记录的来源不补零。',
        ),
    );
    const groups = [...new Set(REF.contrib.map((x) => x[0]))];
    add(
      table(
        ['来源', '次数', '累计 XY (mm)', '累计绝对航向 (°)'],
        groups.map((k) => {
          const rs = REF.contrib.filter((r) => r[0] === k);
          return [
            k,
            rs.length,
            fmt(1000 * rs.reduce((s, r) => s + r[1], 0)),
            fmt(
              rs.reduce((s, r) => s + Math.abs(r[2]), 0),
              3,
            ),
          ];
        }),
      ),
    );
  } else if (id === 'yaw') {
    add(
      note(
        '以源数据展示各段航向与关节角，角度在 ±180° 处可能折返。没有同步参考或足够转动时，不对桥接和坐标关系下结论。',
      ),
    );
    const angles = ['rawPose', 'lidar', 'odom', 'tfPose', 'correction', 'track'].map((k, i) =>
      series(k, ['前端原始', '雷达里程计', '导航里程计', 'odom → 车体', 'map → odom', '地图航向'][i], (r) =>
        deg(r[3]),
      ),
    );
    plot($tools, '航向链 · °', angles);
    plot($tools, '关节与偏角 · °', [series('joint', '关节', (r) => deg(r[1])), series('offset', '偏角')]);
    plot($tools, '角速度 · rad/s', [
      series('imu', 'IMU z'),
      series('feedback', '反馈', (r) => r[3]),
      series('odomVel', '里程计', (r) => r[3]),
    ]);
    const cumulative = (a, col) => {
      let angle = 0;
      for (let i = 1; i < a.length; i++) {
        const dx = a[i][col] - a[i - 1][col];
        angle += Math.atan2(Math.sin(dx), Math.cos(dx));
      }
      return deg(angle);
    };
    const streams = [
      ['rawPose', '前端原始', 3],
      ['lidar', '桥接里程计', 3],
      ['odom', '导航里程计', 3],
      ['correction', '后端修正', 3],
      ['joint', '关节', 1],
    ].filter(([k]) => d[k]?.length);
    add(
      '<h3>累计转角 · 全包</h3>' +
        table(
          ['来源', '帧数', '累计 Yaw (°)', '相邻相对旋转角之和 (°)'],
          streams.map(([k, n, col]) => {
            const a = d[k];
            let sum = 0;
            if (a[0][5])
              for (let i = 1; i < a.length; i++) {
                const q = a[i][5],
                  p = a[i - 1][5];
                const dot = q.reduce((s, v, j) => s + v * p[j], 0);
                const cos = Math.abs(dot) / (Math.hypot(...q) * Math.hypot(...p));
                if (Number.isFinite(cos)) sum += deg(2 * Math.acos(Math.min(1, cos)));
              }
            return [n, a.length, fmt(cumulative(a, col)), a[0][5] ? fmt(sum) : '—'];
          }),
        ),
    );
    add(
      note(
        '累计 Yaw 是有符号投影。相对旋转为相邻四元数的无符号夹角之和；各流样本窗口可能不同，不能把比值直接当作桥接误差。',
      ),
    );
    if (d.bridge)
      add(
        table(
          ['时间 s', '桥接诊断', '消息'],
          d.bridge.map(([ms, v]) => [sec(ms), v.label, v.msg]),
        ),
      );
    if (!d.joint) add(blank('本包缺少关节角。实车内置包提供角度与桥接事件。'));
  } else if (id === 'cloud') {
    plot($tools, '当前包 · 点数', [
      series('registered', '配准点云'),
      series('raw', '原始点云'),
      series('terrain', '地形云'),
    ]);
    add(
      '<h3>点云配准 · 独立历史样例</h3>' +
        note(
          '2026-11-24 00:57:40 · gimbal_cloud 采集报告。用配准对重新计算过原点斜率，不是对当前包重做点云配准。',
        ),
    );
    const groups = [...new Set(REF.cloud.map((r) => r[0]))];
    add(
      table(
        ['话题', '有效配准对', '角度斜率', '平均内点率', '平均平移 mm'],
        groups.map((k) => {
          const a = REF.cloud.filter((r) => r[0] === k && r.slice(1).every(Number.isFinite));
          const sum = (fn) => a.reduce((s, r) => s + fn(r), 0);
          return [
            k,
            a.length,
            fmt(sum((r) => r[1] * r[2]) / sum((r) => r[1] ** 2), 3),
            fmt((sum((r) => r[4]) / a.length) * 100, 1) + '%',
            fmt((sum((r) => r[3]) * 1000) / a.length),
          ];
        }),
      ),
    );
    add(
      '<h3>工具自带示例图 · 非当前包</h3><a href="example_gimbal_cloud_overlay.png" target="_blank"><img class="wide" alt="点云叠加样例" src="example_gimbal_cloud_overlay.png"></a>',
    );
  } else if (id === 'cost') {
    add('<div id="current"></div>');
    add(
      note(
        '栅格按 -1 未知、0 自由、1–64 中间值、65–100 高值统计。静态地图不等于动态代价图。可在工作台图层设置中叠加已录制的代价地图。',
      ),
    );
  } else if (id === 'sc') {
    add(
      note(
        '独立地图样例 · 227to219_1125。复用 check_sc_separability.py 预计算的候选距离。近邻 1–4.5 m，远邻 ≥20 m，每 64 帧取样。滑块仅用于离线统计。',
      ),
    );
    add(
      '<label class="check">距离阈值 <input type="range" min="0" max="1" step="0.01" value="0.8" id="threshold"><output id="value"></output></label><div id="scResult"></div>',
    );
    const calc = () => {
      const a = REF.sc,
        n = +$('threshold').value;
      $('value').textContent = fmt(n);
      $('scResult').innerHTML =
        stats([
          ['查询样本', a.length],
          ['远邻低于阈值', a.filter((r) => r[2] < n).length + ' / ' + a.length],
          ['近邻排序更优', a.filter((r) => r[1] < r[2]).length + ' / ' + a.length],
        ]) +
        table(
          ['关键帧', '近邻距离', '远邻距离', '余量', '远邻帧'],
          [...a]
            .sort((a, b) => a[2] - a[1] - b[2] + b[1])
            .map((r) => [r[0], fmt(r[1], 4), fmt(r[2], 4), fmt(r[2] - r[1], 4), r[3]]),
        );
    };
    $('threshold').oninput = calc;
    calc();
  } else if (id === 'resources' && (d.live || d.resources)) {
    add(note('整机 CPU / 内存来自实时采集主机。CPU 为全部逻辑核平均占用，内存按 MemAvailable 计算。'));
    if (!d.resources?.length) add(blank('等待系统采样…'));
    resourcePlots($tools);
    download($tools, '导出资源 CSV', () => csv('host_usage', ['ms', 'cpu_percent', 'memory_percent', 'used_GiB', 'total_GiB'], d.resources || []));
  } else if (id === 'resources') {
    const a = REF.resources;
    const CPU_CORES = 16,
      MEM_MIB = 15 * 1024;
    const cpu = (n) => (Number(n) / CPU_CORES) * 100,
      mem = (n) => (Number(n) / MEM_MIB) * 100;
    add(
      note(
        '显示整机占用百分比：CPU 基于 16 个逻辑核，内存基于 15 GiB。历史样例来自 2026-12-15 topic 50 Hz 仿真，RSS 相加可能包含共享页；因此它是导航进程组观测值，不等于系统任务管理器单进程内存。',
      ),
    );
    const peak = (i, fn = (x) => x) => Math.max(...a.map((r) => fn(r[i])));
    add(
      stats([
        ['CPU 峰值', fmt(peak(1, cpu), 1) + '%'],
        ['内存峰值', fmt(peak(2, mem), 1) + '%'],
        ['线程峰值', peak(3)],
        ['换算基准', '16 核 / 15 GiB'],
      ]),
    );
    for (const [title, cols] of [
      [
        'CPU 占用 · %',
        [
          [1, '导航进程组', cpu],
          [4, '控制器', cpu],
          [5, '规划器', cpu],
        ],
      ],
      ['内存占用 · %', [[2, 'RSS', mem]]],
      ['线程数', [[3, '线程', (x) => x]]],
    ])
      plot(
        $tools,
        title,
        cols.map(([i, name, fn]) => series('a', name, (r) => fn(r[i]), { a })),
        a.at(-1)[0],
        true,
      );
    download($tools, '导出资源 CSV（百分比）', () =>
      csv(
        'resources_percent',
        ['ms', 'cpu_percent', 'memory_percent', 'threads', 'controller_cpu_percent', 'planner_cpu_percent'],
        a.map((r) => [r[0], cpu(r[1]), mem(r[2]), r[3], cpu(r[4]), cpu(r[5])]),
      ),
    );
  } else if (id === 'data') {
    add(
      stats([
        ['来源', mode === 'sim' ? '仿真' : '实车'],
        ['回放时长', sec(d.end) + ' s'],
        ['事件', d.events.length],
        ['解析跳过', d.skipped || 0],
      ]),
    );
    if (d.firstError) add(note(d.firstError));
    add(
      table(
        ['话题 / 数据流', '类型', '条数'],
        d.topics.length
          ? d.topics
          : Object.entries(d)
              .filter(([k, v]) => Array.isArray(v) && v.length && k !== 'distance')
              .map(([k, v]) => [k, '项目遥测', v.length]),
      ),
    );
    download($tools, '事件 CSV', () =>
      csv(
        'events',
        ['ms', 'title', 'message', 'level'],
        d.events.map((r) => r.slice(0, 4)),
      ),
    );
    download($tools, '诊断 JSON', () =>
      save(
        'diagnostics.json',
        JSON.stringify(
          { controller: d.mpc, planner: d.planner, localization: d.loc, bridge: d.bridge },
          null,
          2,
        ),
        'application/json',
      ),
    );
  } else if (id === 'csv') {
    add(
      note(
        '选择 debug_tools 输出的 CSV 查看曲线和原始表格。可按来源或话题分组，最多同时选 6 列。支持速度、定位、姿态、资源监控、点云配准与其他数值记录。',
      ),
    );
    add('<input type="file" id="csvFile" accept=".csv"><div id="csvPane"></div>');
    $('csvFile').onchange = (e) => inspectCSV(e.target.files[0]);
  } else if (id === 'xwd') {
    add(note('本地转换 XWD 截图，仅支持小端 BGR / BGRX、24 或 32 bpp TrueColor。'));
    add(
      '<input id="xwd" type="file" accept=".xwd"><p id="result"></p><canvas id="preview" class="wide" hidden></canvas>',
    );
    $('xwd').onchange = convertXwd;
  }
  updateTools();
}
function updateTools() {
  positionReadout();
  const el = $('current');
  if (!el) return;
  if (tool === 'speed')
    el.innerHTML = stats(
      speedKeys().map((k) => {
        const r = sample(k);
        return [signalName(k), r && t - r[0] <= 500 ? fmt(norm(r), 3) + ' m/s' : '—'];
      }),
    );
  if (tool === 'paths' || tool === 'minco') {
    const a = layerDefs.filter(([k]) =>
      (tool === 'minco' ? ['local', 'input', 'prediction'] : ['plan', 'smooth']).includes(k),
    );
    el.innerHTML = table(
      ['路径', '源帧', '点数', '长度 m', '距记录 ms'],
      a.map(([k, title]) => {
        const r = sample(k);
        return [title, r?.[2], r?.[1].length, r ? fmt(lengthOf(r[1])) : null, r ? t - r[0] : null];
      }),
    );
    if (tool === 'minco') {
      const m = sample('mpc')?.[1],
        p = sample(d.planner ? 'planner' : 'mpc')?.[1];
      const fields = {
        costmap_snapshot_ms: '地图快照',
        esdf_build_ms: 'ESDF 建场',
        frontend_time_ms: '前端搜索',
        pre_time_ms: '初步优化',
        finely_time_ms: '精细优化',
        validation_time_ms: '验证',
        planning_time_ms: '总规划',
      };
      el.insertAdjacentHTML(
        'beforeend',
        stats([
          ['规划结果', p?.planning_result],
          ['轨迹验证', m?.external_validation_result],
          ['终止原因', p?.terminal_reason],
          ['停车原因', m?.stop_reason],
          ['轨迹编号', m?.trajectory_id],
          ['轨迹年龄 (s)', m?.trajectory_age],
          ['地图版本', m?.map_version],
          ['最小净空 (m)', p?.minimum_clearance],
        ]) +
          table(
            ['诊断来源', '目标 epoch', '路径版本', '距记录 ms'],
            ['planner', 'mpc'].map((k) => {
              const row = sample(k);
              return [k, row?.[1].goal_epoch, row?.[1].path_version, row ? t - row[0] : null];
            }),
          ) +
          table(
            ['阶段', '当前耗时 ms', '字段'],
            Object.entries(fields).map(([k, label]) => [label, fmt(+p?.[k], 3), k]),
          ),
      );
    }
  }
  if (tool === 'cost') {
    const grids = ['costmap', 'globalGrid', 'grid'].filter((k) => sample(k));
    const signature = grids.map((k) => k + ':' + sample(k)[0]).join(',');
    if (el.dataset.loaded === signature) return;
    el.dataset.loaded = signature;
    el.innerHTML =
      grids
        .map((k) => {
          const [ms, g] = sample(k),
            counts = [0, 0, 0, 0];
          for (const v of g.values) counts[v === 255 ? 0 : v === 0 ? 1 : v < 65 ? 2 : 3]++;
          return (
            `<h3>${{ costmap: '局部代价图', globalGrid: '全局代价图', grid: '静态地图' }[k]} · ${esc(g.frame)} · ${sec(ms)} s</h3>` +
            kv('尺寸与分辨率', `${g.w} × ${g.h} · ${fmt(g.res, 3)} m`) +
            kv(
              '原点',
              g.a
                .slice(0, 2)
                .map((n) => fmt(n))
                .join(', '),
            ) +
            stats(['未知', '自由', '中间值', '高值'].map((x, i) => [x, counts[i]])) +
            `<canvas class="wide" id="r_${k}"></canvas>`
          );
        })
        .join('') || blank('当前时刻没有录制的 OccupancyGrid；底图图片不参与代价统计。');
    for (const k of grids) {
      const src = raster(sample(k)[1], k),
        c = $('r_' + k);
      c.width = src.width;
      c.height = src.height;
      c.style.width = 'auto';
      c.style.maxWidth = '100%';
      c.style.margin = 'auto';
      c.getContext('2d').drawImage(src, 0, 0);
    }
  }
}
async function drawOverlay() {
  const node = $('overlay'),
    val = $('second').value,
    pack = d,
    other = val === '' ? null : await dataFor(library[+val]);
  if (!node.isConnected || pack !== d || $('second').value !== val) return;
  if (other && (d.frame !== other.frame || (d.site && other.site && d.site !== other.site))) {
    $('pathsInfo').innerHTML = note('坐标系或已知场地不同，不叠加。');
    canvas(node);
    return;
  }
  const list = other ? [d, other] : [d],
    a = canvas(node);
  if (!a) return;
  const [c, w, h] = a;
  const points = list.map((s) => s.track.map((r) => r.slice(1, 3)));
  const { x, y, s } = fitPoints(points.flat(), w, h, 0.4);
  const X = (v) => w / 2 + (v - x) * s,
    Y = (v) => h / 2 - (v - y) * s;
  c.fillStyle = '#e0ebf1';
  c.fillRect(0, 0, w, h);
  if (d.mapName) {
    const [, px, py, m, n] = REF.maps[d.mapName];
    c.drawImage(images[d.mapName], X(px), Y(py + n), m * s, n * s);
  }
  points.forEach((p, i) => poly(c, p, X, Y, colors[i], i ? 2 : 3, i ? [6, 4] : []));
  $('pathsInfo').innerHTML = list
    .map((s, i) =>
      kv(
        (i ? '绿色虚线 · ' : '蓝色实线 · ') + s.name,
        s.track.length ? `${s.frame} · ${fmt(lengthOf(s.track, 1))} m` : '未录制位姿',
      ),
    )
    .join('');
}
async function convertXwd(e) {
  const file = e.target.files[0];
  if (!file) return;
  const el = $('preview'),
    message = $('result');
  el.hidden = true;
  message.textContent = '';
  try {
    if (file.size > 64000000) throw Error('文件超过 64 MB');
    const raw = new Uint8Array(await file.arrayBuffer()),
      h = new DataView(raw.buffer),
      u = (i) => h.getUint32(i * 4);
    const w = u(4),
      height = u(5),
      stride = u(12),
      bpp = u(11) / 8,
      off = u(0) + 12 * u(19);
    if (
      u(7) !== 0 ||
      u(13) !== 4 ||
      u(14) !== 0xff0000 ||
      u(15) !== 0xff00 ||
      u(16) !== 255 ||
      ![3, 4].includes(bpp) ||
      !w ||
      !height ||
      w * height > 12000000 ||
      stride < w * bpp ||
      off + height * stride > raw.length
    )
      throw Error('不支持此格式或尺寸');
    el.width = w;
    el.height = height;
    const c = el.getContext('2d'),
      img = c.createImageData(w, height);
    for (let i = 0; i < w * height; i++) {
      const p = off + Math.floor(i / w) * stride + (i % w) * bpp;
      img.data.set([raw[p + 2], raw[p + 1], raw[p], 255], i * 4);
    }
    c.putImageData(img, 0, 0);
    el.hidden = false;
    download(message, '下载 PNG', () => el.toBlob((blob) => save('screenshot.png', blob, 'image/png')));
  } catch (err) {
    message.textContent = err.message;
  }
}
function performancePage() {
  const data = REF.perf;
  $('perf').innerHTML =
    '<h1>仿真性能对比</h1><p class="muted">独立验收记录 · 2026-12-15 · rmul_slalom · 每组 5 次往返，不含断流试验和冒烟测试。</p>' +
    stats([
      ['完成往返', '20 / 20'],
      ['到点停稳', '40 / 40'],
      ['场地接触', '0'],
      ['Nav2 恢复', '0'],
    ]) +
    `<section class="panel"><h2>控制器耗时与预算</h2>${table(
      ['配置', '实测 Hz', 'P50 ms', 'P95 ms', 'P99 ms', '最大 ms', '超预算 / 样本数'],
      data.map((r) => [r[0], fmt(r[1]), ...r.slice(2, 6).map((x) => fmt(x, 3)), r[6] + ' / ' + r[7]]),
    )}<p class="muted">按全部控制样本统计插件内耗时，50 / 100 Hz 对应 20 / 10 ms 预算，不是整链路延迟。</p></section>` +
    `<section class="panel"><h2>规划、响应与资源</h2>${table(
      ['配置', '规划 P95 ms', '平滑输出 Hz', '首条运动指令 P95 ms', 'CPU 中位 %', 'RSS 峰值 %'],
      data.map((r) => [
        r[0],
        fmt(r[8], 3),
        fmt(r[9]),
        fmt(r[10], 3),
        fmt((r[11] / 16) * 100, 1),
        fmt((r[12] / (15 * 1024)) * 100, 1),
      ]),
    )}<p class="muted">首条运动指令按发目标到 cmd_vel_sim 平移超过 0.03 m/s 的墙钟间隔统计。CPU / 内存换算为整机百分比（16 逻辑核 / 15 GiB）。topic 与 internal 规划采样位置不同，均取正耗时样本。</p></section>` +
    note('控制频率提高到 100 Hz 后，平滑输出仍约 50 Hz。仅看控制器 P95，不能推断实际响应速度。');
}
// Inspect CSV outputs from the offline debug_tools scripts without assuming a ROS time base.
async function inspectCSV(file) {
  if (!file) return;
  const pane = $('csvPane');
  pane.textContent = '正在读取…';
  try {
    if (file.size > 12 * 1024 * 1024) throw Error('CSV 文件超过 12 MiB，请截取片段。');
    const rows = [];
    let row = [],
      field = '',
      quoted = false;
    const text = (await file.text()).replace(/^\uFEFF/, '') + '\n';
    for (let i = 0; i < text.length; i++) {
      const ch = text[i];
      if (ch === '"') {
        if (quoted && text[i + 1] === '"') {
          field += '"';
          i++;
        } else quoted = !quoted;
      } else if (!quoted && (ch === ',' || ch === '\n')) {
        row.push(field.trim());
        field = '';
        if (ch === '\n') {
          if (row.length > 1) rows.push(row);
          row = [];
        }
      } else field += ch;
      if (rows.length > 100001 || row.length > 256) throw Error('CSV 行数或列数超过导入上限');
    }
    if (quoted || rows.length < 2) throw Error('CSV 需要表头和至少一条完整记录');
    const head = rows.shift(),
      indices = head
        .map((_, i) => i)
        .filter((i) => rows.slice(0, 100).some((r) => r[i] && Number.isFinite(+r[i])));
    if (!indices.length) throw Error('未找到数字列');
    const time = ['t_elapsed', 't', 't_stamp', 'stamp', 'ms', 't_wall']
      .map((k) => head.indexOf(k))
      .find((i) => indices.includes(i));
    const grouping = ['topic', 'source', 'group', 'kind', 'signal']
      .map((k) => head.indexOf(k))
      .find((i) => i >= 0);
    const groups = grouping === undefined ? [] : [...new Set(rows.map((r) => r[grouping]))].slice(0, 100);
    pane.innerHTML =
      note(`${file.name} · ${rows.length} 行 / ${head.length} 列 · 独立 CSV，不跟随回放时钟。`) +
      (groups.length
        ? '<label>分组 <select id="csvGroup"><option value="">全部</option>' +
          groups.map((s, i) => `<option value="${i}">${esc(s)}</option>`).join('') +
          '</select></label>'
        : '') +
      '<div class="csvFields"></div><div class="csvPlots"></div>' +
      table(head, rows.slice(0, 30));
    const fields = pane.querySelector('.csvFields'),
      plots = pane.querySelector('.csvPlots');
    const numeric = indices.filter((i) => i !== time && head[i] !== 't_wall' && head[i] !== 'stamp_ns');
    fields.innerHTML = numeric
      .map(
        (i, j) =>
          `<label class="check"><input type="checkbox" value="${i}" ${j < 3 ? 'checked' : ''}>${esc(head[i])}</label>`,
      )
      .join('');
    function paint() {
      const group = $('csvGroup')?.value;
      const filtered = group ? rows.filter((r) => r[grouping] === groups[+group]) : rows;
      const start = time === undefined ? 0 : +filtered[0][time];
      const lines = Array.from(fields.querySelectorAll('input:checked'))
        .slice(0, 6)
        .map((el) => {
          const i = +el.value;
          return {
            name: head[i],
            points: filtered
              .map((r, j) => [
                time === undefined ? j * 1000 : (+r[time] - start) * (head[time] === 'ms' ? 1 : 1000),
                r[i] ? +r[i] : NaN,
              ])
              .filter((r) => r.every(Number.isFinite))
              .sort((a, b) => a[0] - b[0]),
          };
        });
      plots.replaceChildren();
      for (const l of lines)
        plot(plots, l.name, [l], l.points.at(-1)?.[0], true, time === undefined ? '行' : 's');
      if (!plots.children.length) plots.innerHTML = blank('请选择有数值的字段');
    }
    fields.onchange = (e) => {
      if (fields.querySelectorAll('input:checked').length > 6) e.target.checked = false;
      paint();
    };
    if ($('csvGroup')) $('csvGroup').onchange = paint;
    paint();
  } catch (e) {
    pane.textContent = e.message;
  }
}

performancePage();
load(library[0]).catch((e) => {
  $('title').textContent = '回放读取失败：' + e.message;
});
