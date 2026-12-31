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
  ['地图：洞位标注', 'passage', '在地图上标注洞中心和通道方向，生成 passage_profile.yaml', '地图'],
  ['地图：语义区标注', 'semantic', '标注补给区、中央控制区和其他语义区域', '地图'],
  ['地图：先验区分度', 'sc', 'check_sc_separability', '地图'],
  ['系统性能：CPU / 温度 / 内存 / 进程', 'resources', 'system_monitor', '系统性能'],
  ['系统性能：包信息 / 导出', 'data', '回放时间、话题与诊断样本', '系统性能'],
  ['系统性能：CSV 查看', 'csv', 'debug_tools · 离线 CSV', '系统性能'],
  ['系统性能：截图转换', 'xwd', 'xwd2png', '系统性能'],
];
function speedKeys() {
  return Object.keys(signals).filter((k) => d[k]?.length);
}
function seriesRows(key, source) {
  return typeof key === 'function' ? key() : source[key] || [];
}
function series(k, label, fn = (r) => r[1], source = d) {
  const points = [];
  for (const row of seriesRows(k, source)) {
    const value = fn(row);
    if (Number.isFinite(value)) points.push([row[0], value]);
  }
  // 静态变换只发布一次，但在整个窗口中都成立；不要给动态 TF 续帧。
  if (points.length && (k === 'fixed' || (k === 'correction' && source.staticTF)))
    points.push([source.end, points.at(-1)[1]]);
  return {
    name: label,
    velocity: Object.hasOwn(signals, k),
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
  el.onWaveCursor?.();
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
  const memory = host ? `${fmt(host[2], 1)} / ${fmt(host[3], 1)} GiB` : '等待系统采样';
  const rate = Number.isFinite(host?.[5]) ? fmt(host[5], 2) + '×' : '—';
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
      [['CPU', fmt(host?.[0], 1), '%'], ['CPU 温度', fmt(host?.[4], 1), Number.isFinite(host?.[4]) ? ' °C' : ''],
        ['内存', fmt(host?.[1], 1), '%']],
      `${memory} · ${mode === 'sim' ? '仿真倍速 ' + rate : '按底盘反馈判断，非端口自检'}`),
  ].join('');
}
// 工作台和调试工具共用曲线定义。菜单只检查首个有效样本，选中后才生成整包曲线。
function wave(name, unit, traces, fitRange = false) {
  return { name, unit, traces, fitRange, title: unit ? `${name} · ${unit}` : name };
}
function hasWaveData(spec) {
  return spec.traces.some(([key, , read = (r) => r[1]]) => {
    for (const row of seriesRows(key, d)) if (Number.isFinite(read(row))) return true;
    return false;
  });
}
function plotWave(host, spec, title = spec.title) {
  const lines = spec.traces.map((trace) => series(...trace));
  return plot(host, title, lines, d.end, false, 's', spec.fitRange);
}
function speedWaves() {
  const keys = speedKeys();
  return [
    ...[
      ['平移合速度', 'm/s', norm],
      ['Vx', 'm/s', (r) => r[1]],
      ['Vy', 'm/s', (r) => r[2]],
      ['ωz', 'rad/s', (r) => r[3]],
    ].map(([name, unit, read]) => wave(name, unit, keys.map((k) => [k, signalName(k), read]))),
    jointWave('关节角'),
  ];
}
function jointWave(name) {
  return wave(name, '°', [['joint', '关节', (r) => deg(r[1])], ['offset', '偏角']]);
}
function resourceWaves() {
  return [
    wave('CPU 占用', '%', [['resources', '整机', r => r[1]]]),
    wave('内存占用', '%', [['resources', '整机', r => r[2]]]),
    wave('CPU 温度', '°C', [['resources', '处理器', r => r[5]]], true),
    wave('仿真倍速', '×', [['resources', '底盘真值估算', r => r[6]]], true),
  ];
}
function exportResources(rows) {
  csv('host_usage', ['ms', 'cpu_percent', 'memory_percent', 'used_GiB', 'total_GiB', 'cpu_temperature_C', 'sim_time_factor'],
    rows.map(r => [r[0], r[1], r[2], r[3], r[4], r[5] ?? null, r[6] ?? null]));
}
function processRows(frame) {
  if (!Array.isArray(frame?.[1])) return [];
  return frame[1].filter(p => Array.isArray(p) && p.length >= 8)
    .sort((a, b) => (b[3] ?? -1) - (a[3] ?? -1) || b[4] - a[4]);
}
function exportProcesses(frames) {
  csv('process_usage', ['ms', 'interval_ms', 'sample_cost_ms', 'pid', 'start_ticks', 'name',
      'cpu_percent_one_core', 'rss_MiB', 'threads', 'main_voluntary_switches', 'main_involuntary_switches'],
    frames.flatMap(frame => processRows(frame).map(p => [frame[0], frame[2], frame[3], ...p.slice(0, 8)])));
}
function processTable(frame, at) {
  if (!frame || at - frame[0] > 3000) return note('当前时刻没有近期进程采样。');
  const rows = processRows(frame);
  if (!rows.length) return note('当前时刻没有可用进程。');
  return note('第 ' + fmt(frame[0] / 1000, 1) + ' 秒 · 采样耗时 ' + fmt(frame[3], 2) +
    ' ms · 间隔 ' + fmt(frame[2], 0) + ' ms') +
    table(['进程', 'PID', 'CPU %', 'RSS MiB', '线程', '主动切换', '被动切换'],
      rows.map(([pid, , name, cpu, rss, threads, voluntary, forced]) =>
        [name, pid, fmt(cpu, 1), fmt(rss, 1), threads, voluntary ?? '—', forced ?? '—']));
}
const planningStages = {
  costmap_snapshot_ms: '地图快照',
  esdf_build_ms: 'ESDF 建场',
  frontend_time_ms: '前端搜索',
  pre_time_ms: '初步优化',
  finely_time_ms: '精细优化',
  validation_time_ms: '验证',
  planning_time_ms: '总规划',
};
function numericField(v) {
  if (v == null || (typeof v === 'string' && !v.trim())) return NaN;
  if (v === 'true' || v === 'false') return Number(v === 'true');
  return Number(v);
}
function diagnostic(key, field, label) {
  return [key, label, (r) => numericField(r[1]?.[field])];
}
function avoidanceWaves() {
  const trace = (field, label) => diagnostic('avoidance', field, label);
  return [
    wave('避障速度', 'm/s', [trace('input', '上游'), trace('output', '实际输出'),
      trace('proposed', '预测候选'), trace('measured', '里程计')]),
    wave('沿指令方向速度', 'm/s', [trace('forward', '实际输出'), trace('proposed_forward', '预测候选')]),
    wave('安全余量', 'm', [trace('gap', '原指令'), trace('brake_gap', '制动'), trace('parking_gap', '停车位置'), trace('selected_gap', '候选近程')]),
    wave('首次预测冲突', 's', [trace('ttc', '原指令 TTC')]),
    wave('避障计算耗时', 'ms', [trace('elapsed_ms', '控制回调')]),
  ];
}
function planningReadouts() {
  const planner = d.planner ? 'planner' : 'mpc';
  return [
    wave('规划阶段耗时', 'ms', Object.entries(planningStages).map(([field, label]) => diagnostic(planner, field, label))),
    wave('最小净空', 'm', [diagnostic(planner, 'minimum_clearance', '规划')]),
    wave('轨迹年龄', 's', [diagnostic('mpc', 'trajectory_age', 'MPC')]),
    wave('轨迹编号', '', [diagnostic('mpc', 'trajectory_id', 'MPC')]),
    wave('地图版本', '', [diagnostic('mpc', 'map_version', 'MPC')]),
    wave('目标 epoch', '', ['planner', 'mpc'].map((k) => diagnostic(k, 'goal_epoch', k))),
    wave('路径版本', '', ['planner', 'mpc'].map((k) => diagnostic(k, 'path_version', k))),
  ];
}
function localizationReadouts() {
  return [
    wave('定位状态', '', [['位姿可信', 2], ['TF 冻结', 5]].map(([label, i]) => ['loc', label, (r) => numericField(r[i])])),
    ...[['Epoch', 3], ['代次', 6], ['位姿修订', 7], ['估计失败计数', 8]].map(([name, i]) =>
      wave(name, '', [['loc', '定位后端', (r) => numericField(r[i])]])),
  ];
}
function pathKeys(id) {
  return (id === 'minco' ? ['local', 'prediction', 'input'] : ['plan', 'smooth']).filter((k) => d[k]?.length);
}
function pathTraces(id, read) {
  return pathKeys(id).map((k) => [k, layerDefs.find((x) => x[0] === k)[1], read]);
}
function pathWaves(id) {
  return [
    wave('路径长度', 'm', pathTraces(id, (r) => lengthOf(r[1]))),
    wave(id === 'minco' ? '规划后端分段耗时' : '规划前端关联耗时', 'ms', [
      diagnostic(d.planner ? 'planner' : 'mpc', 'planning_time_ms', '规划'),
      diagnostic('mpc', 'total_control_time_ms', '控制'),
      diagnostic('mpc', 'mpc_solve_time_pass1_ms', 'QP 首轮'),
    ]),
  ];
}
const frontPoses = ['rawPose', 'lidar', 'odom', 'truth'];
const backPoses = ['backendPose', 'correction', 'fixed'];
function poseWaves(keys) {
  const available = keys.filter((k) => d[k]?.length);
  return [
    ...axes.map(([name, i]) => wave(`${name} 位置`, 'm',
      available.map((k) => [k, `${poseLabels[k]} · ${d[k][0][4]}`, (r) => r[i]]), true)),
    wave('航向', '°', available.map((k) => [k, poseLabels[k], (r) => Number.isFinite(r[3]) ? deg(r[3]) : NaN])),
  ];
}
function errorWaves(rows = poseErrors) {
  return [
    wave('分轴位置误差', 'm', ['ΔX', 'ΔY', 'ΔZ'].map((label, i) => [rows, label, (r) => r[i + 1]])),
    wave('航向差', '°', [[rows, 'ΔYaw', (r) => r[5]]]),
  ];
}
function correctionWaves(rows = correctionSteps) {
  return [
    wave('单步平移修正', 'mm', ['ΔX', 'ΔY', 'ΔZ'].map((label, i) =>
      [rows, label, (r) => Number.isFinite(r[i + 3]) ? r[i + 3] * 1000 : null])),
    wave('转角修正', '°', [[rows, 'ΔYaw', (r) => r[2]]]),
  ];
}
function yawWaves() {
  const names = ['前端原始', '雷达里程计', '导航里程计', 'odom → 车体', 'map → odom', '地图航向'];
  return [
    wave('航向链', '°', ['rawPose', 'lidar', 'odom', 'tfPose', 'correction', 'track'].map((k, i) =>
      [k, names[i], (r) => Number.isFinite(r[3]) ? deg(r[3]) : NaN])),
    jointWave('关节与偏角'),
    wave('角速度', 'rad/s', [['imu', 'IMU z'], ['feedback', '反馈', (r) => r[3]], ['odomVel', '里程计', (r) => r[3]]]),
  ];
}
function matchWave() {
  return wave('前端匹配数', '', [['matches', '匹配点']]);
}
function cloudWave() {
  return wave('点云规模', '', [['registered', '配准云'], ['terrain', '地形云'], ['raw', '原始云']]);
}
function* poseErrors() {
  if (!d.truth?.length) return;
  const truth = d.truth;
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
    yield [
      r[0],
      dx,
      dy,
      dz,
      Math.hypot(dx, dy),
      Number.isFinite(r[3]) && Number.isFinite(p[3])
        ? deg(Math.atan2(Math.sin(angle), Math.cos(angle)))
        : null,
    ];
  }
}
function* correctionSteps() {
  const rows = d.correction || d.fixed || [];
  for (let i = 1; i < rows.length; i++) {
    const r = rows[i], prev = rows[i - 1];
    const angle = r[3] - prev[3];
    yield [
      r[0],
      Math.hypot(r[1] - prev[1], r[2] - prev[2]),
      deg(Math.atan2(Math.sin(angle), Math.cos(angle))),
      ...axes.map(([, j]) => Number.isFinite(r[j]) && Number.isFinite(prev[j]) ? r[j] - prev[j] : null),
    ];
  }
}
function replayMenu() {
  const select = $('replayWave');
  // 从工具页返回同一回放时保留读数来源、暂停位置和缩放比例。
  if (select.replayData === d) return;
  const previous = select.value;
  select.replaceChildren();
  const groups = [
    ['默认', [wave('平移速度', 'm/s', [d.cmd, d.measured].filter(Boolean).map((k) => [k, signalName(k), norm]))]],
    ['控制器', speedWaves()],
    ['动态避障', avoidanceWaves()],
    ['定位前端', [...poseWaves(frontPoses), ...errorWaves(), matchWave()]],
    ['定位后端', [...poseWaves(backPoses), ...correctionWaves(), ...yawWaves(), ...localizationReadouts()]],
    ['规划前端', [...pathWaves('paths'), wave('路径点数', '', pathTraces('paths', (r) => r[1].length))]],
    ['规划后端', [...pathWaves('minco'), wave('路径点数', '', pathTraces('minco', (r) => r[1].length)), ...planningReadouts()]],
    ['地图', [cloudWave()]],
    ['系统性能', resourceWaves()],
  ];
  for (const [group, specs] of groups) {
    const section = document.createElement('optgroup');
    section.label = group;
    for (const spec of specs) {
      if (!hasWaveData(spec)) continue;
      const id = `${group} · ${spec.name}`;
      const option = new Option(spec.name, id, false, id === previous);
      option.spec = spec;
      section.append(option);
    }
    if (section.children.length) select.append(section);
  }
  select.hidden = !select.options.length;
  if (select.selectedIndex < 0 && select.options.length) select.selectedIndex = 0;
  showReplayWave();
  select.replayData = d;
}
function showReplayWave() {
  const box = $('speedPlot'), source = $('replaySource');
  const option = $('replayWave').selectedOptions[0];
  const previous = source.value;
  source.onchange = null;
  source.replaceChildren();
  source.hidden = $('speedName').hidden = true;
  $('speed').textContent = '—';
  $('speed').title = '';
  $('scopeUnit').textContent = '';
  box.replaceChildren();
  box.plotSession = null;
  if (!option) {
    box.innerHTML = blank('本包没有可用波形');
    return;
  }
  const { spec } = option;
  const group = option.parentNode.label;
  const title = group === '默认' || spec.name.startsWith(group) ? spec.title : `${group} · ${spec.title}`;
  const el = plotWave(box, spec, title);
  const lines = el.config.lines;
  const preferred = group === '默认' || !lines.some((line) => line.name === previous)
    ? signalName(d.measured || d.cmd) : previous;
  for (const line of lines) source.add(new Option(line.name, line.name, false, line.name === preferred));
  source.hidden = lines.length === 1;
  $('speedName').hidden = !source.hidden;
  $('speedName').textContent = lines[0].name;
  $('scopeUnit').textContent = spec.unit;
  el.onWaveCursor = source.onchange = () => updateReplayValue(el);
  updateReplayValue(el);
}
function updateReplayValue(el) {
  const line = el.config.lines[$('replaySource').selectedIndex];
  const at = el.frozen?.at ?? t;
  const row = line.points[lastIndex(line.points, at)];
  const speed = $('speed');
  const stale = line.velocity && row && at - row[0] >= 500;
  const value = fmt(stale ? NaN : row?.[1], $('scopeUnit').textContent ? 3 : 0);
  speed.textContent = value;
  speed.classList.toggle('longValue', value.length > 8);
  speed.title = row ? `${line.name} · ${sec(row[0])} s` : '光标前暂无样本';
}
$('replayWave').onchange = showReplayWave;
function deskCharts() {
  if (!d.live) return replayMenu();
  $('replayWave').replayData = null;
  $('replayWave').hidden = $('replaySource').hidden = true;
  $('replaySource').onchange = null;
  $('speedName').hidden = false;
  $('speedName').textContent = (signalName(d.measured) || signalName(d.cmd) || '平移') + '速度';
  $('scopeUnit').textContent = 'm/s';
  const speed = sample(d.measured || d.cmd);
  $('speed').classList.remove('longValue');
  $('speed').textContent = fmt(speed && t - speed[0] < 500 ? norm(speed) : NaN);
  $('speed').title = '';
  const box = $('speedPlot');
  const keys = [d.cmd, d.measured].filter(Boolean);
  refreshPlots(box, () => {
    if (keys.length) plot(box, '平移速度 · m/s', keys.map((k) => series(k, signalName(k), norm)));
    else box.innerHTML = blank('等待实时速度数据');
  });
  liveMetrics();
  const plots = $('livePlots');
  refreshPlots(plots, () => {
    const sources = [d.cmd, ...(mode === 'sim' ? ['truthVel', 'feedback'] : ['feedback']), 'odomVel'].filter(k => d[k]);
    for (const [i, name] of [[1, 'vx · m/s'], [2, 'vy · m/s'], [3, 'wz · rad/s']]) {
      const keys = i === 3 && d.rotation ? ['rotation', ...sources] : sources;
      plot(plots, name, keys.map(k => series(k, signalName(k), r => r[i])));
    }
    plot(plots, '大 yaw 角速度 · °/s', [
      series('gimbalCommand', '扫头指令', r => deg(r[1])),
      series('truthVel', '对地实测', r => r[5]?.endsWith('gimbal_yaw') ? deg(r[3]) : NaN),
      series('gimbalRate', '相对底盘', r => deg(r[1])),
    ]);
    plot(plots, '云台相对底盘角度 · °', [series('joint', '大 yaw', r => deg(r[1]))]);
    for (const spec of resourceWaves()) plotWave(plots, spec);
    const { frontKey } = liveHealth();
    for (const [key, title] of [[frontKey, '前端位姿'], ['correction', '后端修正']]) {
      plot(plots, title + ' · m', [series(key, 'X'), series(key, 'Y', r => r[2])], d.end, false, 's', true);
      plot(plots, title + ' · °', [series(key, 'Yaw', r => deg(r[3]))], d.end, false, 's', true);
    }
    plotWave(plots, matchWave());
  });
}
function gapClearanceRow() {
  const gap = d.gapClearance;
  const stale = gap?.status === 'stale' || gap?.age_ms > 10000;
  const ready = gap?.status === 'ok' && !stale && Number.isFinite(gap.width_m);
  return ['最窄缝宽', ready ? `${fmt(gap.width_m, 3)} m` : stale ? '已过期' : '待确认',
    ready ? 'info' : 'warn', ready ? `配置估算 · ${gap.bottleneck}` :
      stale ? '等待重新读取运行参数' : gap?.reason || '等待当前栈运行参数',
    'gapClearance', '运行参数 · 只读采集', 'minco'];
}
function passageLane(index) {
  return Number.isInteger(index) && index >= 0 ? '通道 ' + (index + 1) : '';
}
function passageDirection(direction) {
  return direction === 1 ? '正向' : direction === -1 ? '反向' : '';
}
function moduleRows() {
  const out = [];
  if (d.live) out.push(gapClearanceRow());
  function row(k, title, state, desc, topic, tool, cl = 'ok', limit = 0) {
    const r = sample(k),
      age = r ? t - r[0] : 0;
    const off = !r,
      late = limit && age > limit;
    out.push([
      title,
      off ? (d[k]?.length ? '等待' : d.live ? '未接收' : '未录制') : late ? '陈旧' : state,
      off ? 'idle' : late ? 'warn' : cl,
      off ? (d[k]?.length ? '等待首帧' : d.live ? '当前无此话题' : '包中无此话题') : late ? `${age} ms 前` : desc,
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
      a?.[2] ? a[2] + '/_action/status' : 'navigate_through_poses / navigate_to_pose · _action/status',
      'data',
      a?.[1] > 4 ? 'warn' : 'info',
    );
  const passageSample = sample('passage'), passage = passageSample?.[1];
  const phase = passage?.phase;
  const guard = phase === 0 && passage?.under_beam;
  // FollowPath 结束后执行器不再定期发布。仅最后一帧明确释放且任务已结束时保留空闲。
  const lastIdle = phase === 0 && !guard && !passage.committed && !passage.lower_gimbal_requested &&
    [4, 5, 6].includes(a?.[1]) && t - passageSample[0] > 600;
  const summary = [
    lastIdle && '任务结束 · 末帧',
    d.passageFromDecision && '决策转述',
    passageLane(passage?.lane_index), passageDirection(passage?.direction),
    passage?.under_beam ? '梁下' : passage?.committed ? '已锁定' : '',
  ].filter(Boolean).join(' · ');
  const decision = sample('decision'), strategy = decision?.[1];
  if (!passage && strategy?.tree === 'rmul_2027' && strategy.route === 'bypass' && t - decision[0] <= 1500) {
    out.push(['过洞行为', '全程绕行', 'idle', '当前路线封洞', 'passage', 'decision/status · 路线配置', 'data']);
  } else {
    row('passage', '过洞行为', guard ? '梁下保护' : passagePhaseName(phase),
      summary || (phase === 0 ? '未接管' : 'passage/state'),
      d.passageFromDecision ? 'decision/status · 旧录制转述' : 'passage/state', 'data',
      guard ? 'warn' : ['idle', 'info', 'info', 'ok', 'warn', 'err'][phase] || 'warn', lastIdle ? 0 : 600);
  }
  if (d.avoidance?.length) {
    const s = sample('avoidance')?.[1];
    const reason = {clear: '原速', brake: '制动', parking: '驻车让行', yield: '错峰', follow: '跟车', sidestep: '侧移',
      legacy: '原版', upstream: '上游低速', passage: '过洞接管', scan: '点云超时', pose: '位姿超时',
      localization: '定位失信', invalid: '输入异常', deadline: '计算超时', error: '计算异常',
      overload: '目标过多', map: '地图越界', horizon: '制动超界', emergency: '紧急避险'}[s?.reason];
    const shadow = s?.mode === 'shadow';
    const output = Number.isFinite(s?.output) ? fmt(s.output) + ' m/s' : '—';
    const label = shadow && Number.isFinite(s?.proposed) ? '影子 · ' : '';
    row('avoidance', s?.minco_avoidance ? 'MINCO 避障保护' : '动态避障', label + (reason || '未知'),
      '输出 ' + output + (label ? ' · 候选 ' + fmt(s.proposed) : ''), 'avoidance/status', 'speed',
      ['legacy', 'clear', 'upstream', 'passage'].includes(s?.reason) ? 'info' : 'warn', 600);
  }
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
  if (key === 'gapClearance') {
    const gap = d.gapClearance || {};
    body.innerHTML = `<p class="${cl} dot">${esc(state)}　${esc(desc)}</p>` + stats([
      ['数据来源', '当前栈运行参数'],
      ['命名空间', gap.namespace || '/'],
      ['参数采样距今', Number.isFinite(gap.age_ms) ? fmt(gap.age_ms / 1000, 1) + ' s' : '—'],
      ['计算方式', '各分项宽度取最大值'],
    ]) + (gap.components || []).map(c =>
      kv(c.label, fmt(c.width_m, 4) + ' m') + `<p><code>${esc(c.source)}</code> ${esc(c.formula)}</p>`
    ).join('') + (gap.errors || []).map(error => note(error)).join('') +
      note(gap.scope || '等待读取参数。当前值仅为配置估算，实际通过性需验证。');
    if (!detail.open) detail.showModal();
    return;
  }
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
    } else if (key === 'avoidance') {
      const s = r[1];
      const value = (k, unit = '') => Number.isFinite(s[k]) ? fmt(s[k], 3) + unit : '—';
      if (t - r[0] > 600) html += note('以下是断流前的末帧。');
      if (s.mode === 'shadow') html += note('影子模式由原版控制，干预原因和安全余量来自预测候选。');
      html += note('安全余量含车体和不确定度，负值代表侵入预测安全区。沿指令方向速度为投影值。');
      details.push(['模式', s.minco_avoidance ? 'MINCO 绕行 + 点云保护' : s.mode], ['原因', s.reason], ['使用 MPC', s.mpc == null ? '—' : s.mpc ? '是' : '否'],
        ['目标 ID', s.target ?? '—'], ['目标速度', value('target_speed', ' m/s')],
        ['置信度', value('confidence')], ['观测年龄', value('age', ' s')],
        ['原指令 TTC', value('ttc', ' s')], ['原指令最小余量', value('gap', ' m')],
        ['停车位置余量', value('parking_gap', ' m')],
        ['近期轨迹覆盖到达圈', s.goal_blocked == null ? '—' : s.goal_blocked ? '是' : '否'],
        ['制动余量', value('brake_gap', ' m')], ['候选近程余量', value('selected_gap', ' m')],
        ['上游速度', value('input', ' m/s')], ['实际输出', value('output', ' m/s')],
        ['预测候选', value('proposed', ' m/s')], ['里程计速度', value('measured', ' m/s')],
        ['输出前向投影', value('forward', ' m/s')], ['候选前向投影', value('proposed_forward', ' m/s')],
        ['计算耗时', value('elapsed_ms', ' ms')]);
      graph = avoidanceWaves()[0].traces.map(trace => series(...trace));
    } else if (key === 'passage') {
      const s = r[1];
      const flag = value => value == null ? '—' : value ? '是' : '否';
      if (t - r[0] > 600) html += note('以下为最后收到的过洞数据，当前没有新帧。');
      details.push(
        ['阶段', passagePhaseName(s.phase) + ' (' + s.phase + ')'],
        ['通道', passageLane(s.lane_index) || '—'],
        ['通行方向', passageDirection(s.direction) || '—'],
        ['距入口', s.phase !== 0 && Number.isFinite(s.distance_to_entry) ? fmt(s.distance_to_entry) + ' m' : '—'],
        ['目标航向', Number.isFinite(s.target_yaw) ? fmt(deg(s.target_yaw), 1) + '°' : '—'],
        ['过洞锁定', flag(s.committed)], ['梁下保护', flag(s.under_beam)],
        ['云台压低请求', flag(s.lower_gimbal_requested)], ['底盘就绪', flag(s.chassis_ready)],
      );
      if (s.phase === 5) details.push(['受阻通道', passageLane(s.blocked_lane) || '—']);
      graph = [series(key, '过洞阶段 · 0 空闲 / 1 预瞄 / 2 对齐 / 3 穿越 / 4 退回 / 5 受阻', v => v[1].phase)];
    } else if (key === 'mpc' || key === 'planner') {
      const field = key === 'mpc' ? 'total_control_time_ms' : 'planning_time_ms';
      graph = [series(key, '诊断耗时 · ms', (v) => +v[1][field])];
      for (const k of [
        'stop_reason',
        'planning_result',
        'external_validation_result',
        'reference_conflict',
        'passing_seed',
        'min_reference_weight',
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
      key === 'passage' && state === '全程绕行' ? '本局选择全程绕行，未收到过洞执行器状态。' :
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
const passageAnnotator = {
  maps: [],
  map: null,
  geometry: null,
  raster: null,
  holes: [],
  zones: [],
  current: [],
  lastClick: null,
  view: null,
  drag: null,
  moved: false,
};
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
  for (const spec of poseWaves(available)) {
    if (!plotWave($tools, spec)) add(blank(spec.name + '未录制'));
  }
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

function passageRadians(degrees) {
  return degrees * Math.PI / 180;
}

function passageAngle(a, b) {
  let degrees = Math.atan2(b[1] - a[1], b[0] - a[0]) * 180 / Math.PI;
  return (degrees + 180) % 360 - 180;
}

function passageWorldToMapLocal(x, y) {
  const m = passageAnnotator.map;
  const [ox, oy, yaw] = m.origin;
  const c = Math.cos(yaw), s = Math.sin(yaw);
  const dx = x - ox, dy = y - oy;
  return [(c * dx + s * dy) / m.resolution, (-s * dx + c * dy) / m.resolution];
}

// Convert raster cell coordinates (u, v) to map metres. The resolution is
// applied here exactly once. Keeping the unit in the function name avoids
// mixing cell coordinates with metre offsets in the canvas code.
function passageMapCellToWorld(u, v) {
  const m = passageAnnotator.map;
  const [ox, oy, yaw] = m.origin;
  const c = Math.cos(yaw), s = Math.sin(yaw);
  return [ox + m.resolution * (c * u - s * v), oy + m.resolution * (s * u + c * v)];
}

function passageMapCorners() {
  const m = passageAnnotator.map;
  return [[0, 0], [m.width, 0], [m.width, m.height], [0, m.height]]
    .map(([u, v]) => passageMapCellToWorld(u, v));
}

function passageResetView() {
  const canvasEl = $('passageCanvas');
  if (!canvasEl || !passageAnnotator.map) return;
  const corners = passageMapCorners();
  const minX = Math.min(...corners.map((p) => p[0])), maxX = Math.max(...corners.map((p) => p[0]));
  const minY = Math.min(...corners.map((p) => p[1])), maxY = Math.max(...corners.map((p) => p[1]));
  passageAnnotator.view = {
    cx: (minX + maxX) / 2,
    cy: (minY + maxY) / 2,
    scale: Math.max(0.2, Math.min(
      900,
      (Math.max(1, canvasEl.clientWidth - 36)) / Math.max(0.1, maxX - minX),
      (Math.max(1, canvasEl.clientHeight - 36)) / Math.max(0.1, maxY - minY),
    )),
  };
  passageDraw();
}

function passageCanvasWorld(px, py) {
  const canvasEl = $('passageCanvas');
  const view = passageAnnotator.view;
  return [view.cx + (px - canvasEl.clientWidth / 2) / view.scale,
    view.cy - (py - canvasEl.clientHeight / 2) / view.scale];
}

function passageCanvasMapLocal(px, py) {
  const m = passageAnnotator.map;
  const view = passageAnnotator.view;
  const topLeft = passageMapCellToWorld(0, m.height);
  const [tx, ty] = passageWorldCanvas(topLeft);
  const dx = (px - tx) / view.scale;
  const dy = (py - ty) / view.scale;
  const [, , yaw] = m.origin;
  const c = Math.cos(yaw), s = Math.sin(yaw);
  const imageX = c * dx - s * dy;
  const imageY = s * dx + c * dy;
  return [imageX / m.resolution, m.height - imageY / m.resolution];
}

function passageCanvasMapWorld(px, py) {
  const [u, v] = passageCanvasMapLocal(px, py);
  return passageMapCellToWorld(u, v);
}

function passageCanvasPoint(event) {
  const canvasEl = $('passageCanvas');
  const rect = canvasEl.getBoundingClientRect();
  return [event.clientX - rect.left - canvasEl.clientLeft,
    event.clientY - rect.top - canvasEl.clientTop];
}

function passageWorldCanvas(world) {
  const canvasEl = $('passageCanvas'), view = passageAnnotator.view;
  return [canvasEl.clientWidth / 2 + (world[0] - view.cx) * view.scale,
    canvasEl.clientHeight / 2 - (world[1] - view.cy) * view.scale];
}

function passageGeometry() {
  return passageAnnotator.geometry || {
    length: 2.5,
    half_width: 0.385,
    model_half_width: 0.35,
    static_half_width: 0.385,
    wall_begin: 0.38856,
    wall_end: 2.11144,
    portal_begin: 1.075,
    portal_end: 1.425,
    portal_center: 1.25,
  };
}

function passageLocalPoint(hole, along, lateral = 0) {
  const geometry = passageGeometry();
  const theta = passageRadians(hole.angle);
  const dx = Math.cos(theta), dy = Math.sin(theta);
  const nx = -dy, ny = dx;
  const offset = along - geometry.portal_center;
  return [hole.x + offset * dx + lateral * nx, hole.y + offset * dy + lateral * ny];
}

function passageRectangle(hole, begin, end, halfWidth) {
  return [
    passageLocalPoint(hole, begin, -halfWidth),
    passageLocalPoint(hole, end, -halfWidth),
    passageLocalPoint(hole, end, halfWidth),
    passageLocalPoint(hole, begin, halfWidth),
  ];
}

function passagePolygon(context, points, fill, stroke, width = 2, dash = []) {
  const pixels = points.map((point) => passageWorldCanvas(point));
  context.beginPath();
  context.moveTo(pixels[0][0], pixels[0][1]);
  for (let i = 1; i < pixels.length; i++) context.lineTo(pixels[i][0], pixels[i][1]);
  context.closePath();
  context.setLineDash(dash);
  context.fillStyle = fill;
  context.fill();
  context.strokeStyle = stroke;
  context.lineWidth = width;
  context.stroke();
  context.setLineDash([]);
}

function passageMakeRaster(map) {
  const canvasEl = document.createElement('canvas');
  canvasEl.width = map.width;
  canvasEl.height = map.height;
  const context = canvasEl.getContext('2d');
  const pixels = context.createImageData(map.width, map.height);
  const bytes = Uint8Array.from(atob(map.values_b64), (char) => char.charCodeAt(0));
  for (let i = 0; i < bytes.length; i++) {
    const value = map.negate ? 255 - bytes[i] : bytes[i];
    const index = i * 4;
    pixels.data[index] = value;
    pixels.data[index + 1] = value;
    pixels.data[index + 2] = value;
    pixels.data[index + 3] = 255;
  }
  context.putImageData(pixels, 0, 0);
  return canvasEl;
}

function passageLine(context, a, b, color, width = 2, dash = []) {
  const [ax, ay] = passageWorldCanvas(a), [bx, by] = passageWorldCanvas(b);
  context.beginPath();
  context.setLineDash(dash);
  context.moveTo(ax, ay);
  context.lineTo(bx, by);
  context.strokeStyle = color;
  context.lineWidth = width;
  context.stroke();
  context.setLineDash([]);
}

function passageDot(context, point, color, radius = 5) {
  const [x, y] = passageWorldCanvas(point);
  context.beginPath();
  context.arc(x, y, radius, 0, Math.PI * 2);
  context.fillStyle = color;
  context.fill();
  context.strokeStyle = '#fff';
  context.lineWidth = 2;
  context.stroke();
}

function passageDraw() {
  const canvasEl = $('passageCanvas'), map = passageAnnotator.map, view = passageAnnotator.view;
  if (!canvasEl || !map || !view || !canvasEl.clientWidth || !canvasEl.clientHeight) return;
  const ratio = Math.min(devicePixelRatio, 2);
  if (canvasEl.width !== Math.round(canvasEl.clientWidth * ratio) ||
      canvasEl.height !== Math.round(canvasEl.clientHeight * ratio)) {
    canvasEl.width = Math.round(canvasEl.clientWidth * ratio);
    canvasEl.height = Math.round(canvasEl.clientHeight * ratio);
  }
  const context = canvasEl.getContext('2d');
  context.setTransform(ratio, 0, 0, ratio, 0, 0);
  context.clearRect(0, 0, canvasEl.clientWidth, canvasEl.clientHeight);
  context.fillStyle = '#dbe5eb';
  context.fillRect(0, 0, canvasEl.clientWidth, canvasEl.clientHeight);
  const [, , yaw] = map.origin;
  const topLeft = passageMapCellToWorld(0, map.height);
  const [tx, ty] = passageWorldCanvas(topLeft);
  context.save();
  context.translate(tx, ty);
  context.rotate(-yaw);
  context.scale(view.scale * map.resolution, view.scale * map.resolution);
  context.imageSmoothingEnabled = false;
  context.drawImage(passageAnnotator.raster, 0, 0);
  context.restore();

  if (tool === 'semantic') {
    const zoneColor = (zone) => zone.type === 'forbidden' || zone.code.includes('enemy')
      ? ['#cf304a', 'rgba(207, 48, 74, 0.22)']
      : zone.code.includes('central') ? ['#8154c8', 'rgba(129, 84, 200, 0.20)']
        : ['#16966b', 'rgba(22, 150, 107, 0.18)'];
    const drawZone = (zone, index, pending = false) => {
      const [stroke, fill] = zoneColor(zone);
      passagePolygon(context, zone.polygon, fill, stroke, 2.5, pending ? [7, 5] : []);
      const centroid = zone.polygon.reduce((sum, point) => [sum[0] + point[0], sum[1] + point[1]], [0, 0])
        .map((value) => value / zone.polygon.length);
      const [labelX, labelY] = passageWorldCanvas(centroid);
      context.font = 'bold 13px system-ui';
      context.fillStyle = stroke;
      context.fillText(`${zone.code} · ${zone.max_spin} rad/s`, labelX + 4, labelY - 4);
      zone.polygon.forEach((point) => passageDot(context, point, stroke, 4));
      if (pending) passageLine(context, zone.polygon.at(-1), zone.polygon[0], stroke, 1.5, [5, 4]);
      return index;
    };
    passageAnnotator.zones.forEach((zone, index) => drawZone(zone, index));
    if (passageAnnotator.current.length) {
      const [stroke] = zoneColor({code: $('semanticCode')?.value || '', type: $('semanticType')?.value || ''});
      passageAnnotator.current.forEach((point) => passageDot(context, point, stroke, 5));
      for (let i = 1; i < passageAnnotator.current.length; i++)
        passageLine(context, passageAnnotator.current[i - 1], passageAnnotator.current[i], stroke, 2, [5, 4]);
      if (passageAnnotator.current.length >= 2)
        passageLine(context, passageAnnotator.current.at(-1), passageAnnotator.current[0], stroke, 1.5, [5, 4]);
    }
  }

  const drawPassage = (hole, index, color = '#0a9960') => {
    const geometry = passageGeometry();
    const theta = passageRadians(hole.angle), dx = Math.cos(theta), dy = Math.sin(theta);
    const center = [hole.x, hole.y];
    const postureBox = passageRectangle(hole, geometry.wall_begin, geometry.wall_end, geometry.half_width);
    const portalBox = passageRectangle(hole, geometry.portal_begin, geometry.portal_end, geometry.half_width);
    passagePolygon(context, postureBox, 'rgba(18, 139, 210, 0.14)', '#128bd2', 2, [8, 5]);
    passagePolygon(context, portalBox, 'rgba(255, 101, 29, 0.28)', '#ff651d', 2.5);
    passageLine(context, passageLocalPoint(hole, 0), passageLocalPoint(hole, geometry.length),
      color, 2.5, [8, 5]);
    passageLine(context, passageLocalPoint(hole, geometry.portal_center - 0.08),
      passageLocalPoint(hole, geometry.portal_center + 0.08), '#ff651d', 4);
    passageDot(context, center, '#ff651d', 6);
    const [labelX, labelY] = passageWorldCanvas(passageLocalPoint(hole, geometry.wall_begin, geometry.half_width + 0.06));
    context.font = 'bold 13px system-ui';
    context.fillStyle = '#173d52';
    context.fillText(`洞 ${index + 1} · 过洞姿态区`, labelX, labelY);
    const [portalLabelX, portalLabelY] = passageWorldCanvas(
      passageLocalPoint(hole, geometry.portal_begin, -geometry.half_width - 0.08));
    context.fillStyle = '#a6400d';
    context.fillText('洞口', portalLabelX, portalLabelY);
    const [angleLabelX, angleLabelY] = passageWorldCanvas(
      passageLocalPoint(hole, geometry.length, 0.04));
    context.fillStyle = '#08704a';
    context.fillText(`${hole.angle.toFixed(1)}° 中线`, angleLabelX, angleLabelY);
    if (hole.a) passageDot(context, hole.a, '#8b4cc5', 4);
    if (hole.b) passageDot(context, hole.b, '#8b4cc5', 4);
  };
  if (tool !== 'semantic') {
    passageAnnotator.holes.forEach(drawPassage);
    const current = passageAnnotator.current;
    current.forEach((point, index) => passageDot(context, point, ['#ff651d', '#8b4cc5', '#8b4cc5'][index], 6));
    for (let i = 1; i < current.length; i++) passageLine(context, current[i - 1], current[i], '#8b4cc5', 2, [5, 4]);
    if (current.length === 3) {
      const [x, y] = current[0], angle = passageAngle(current[1], current[2]);
      drawPassage({x, y, angle, a: current[1], b: current[2]}, passageAnnotator.holes.length, '#0a9960');
    }
  }
  const click = passageAnnotator.lastClick;
  if (click) {
    const [clickX, clickY] = passageWorldCanvas([click.x, click.y]);
    const size = 11;
    context.beginPath();
    context.moveTo(clickX - size, clickY);
    context.lineTo(clickX + size, clickY);
    context.moveTo(clickX, clickY - size);
    context.lineTo(clickX, clickY + size);
    context.strokeStyle = click.inside ? '#e83e8c' : '#e03131';
    context.lineWidth = 2.5;
    context.setLineDash([]);
    context.stroke();
    const label = `map ${click.x.toFixed(2)}, ${click.y.toFixed(2)} · 栅格 ${click.u.toFixed(1)},${click.v.toFixed(1)}`;
    const labelX = Math.max(8, Math.min(Math.max(8, canvasEl.clientWidth - 260), clickX + 14));
    const labelY = Math.min(canvasEl.clientHeight - 8, Math.max(20, clickY - 12));
    context.font = 'bold 12px system-ui';
    context.fillStyle = click.inside ? '#9c2360' : '#a61e1e';
    context.fillText(label, labelX, labelY);
  }
  context.fillStyle = '#173d52';
  context.font = '12px system-ui';
  context.fillText(`${map.name} · ${map.resolution.toFixed(3)} m/格 · 滚轮缩放，拖动平移`, 12, 20);
}

function passageStatus() {
  const status = $('passageStatus');
  if (!status) return;
  let message;
  if (tool === 'semantic') {
    if (!passageAnnotator.map) message = '请选择地图';
    else if (passageAnnotator.current.length < 3) message = `点击多边形顶点（当前 ${passageAnnotator.current.length} 点，至少需要 3 点）`;
    else message = '区域轮廓已达到可保存条件，可继续加点或完成区域';
    status.textContent = message;
    return;
  }
  if (!passageAnnotator.map) message = '请选择地图';
  else if (passageAnnotator.current.length === 0) message = '请点击洞中心（橙色 C 点）';
  else if (passageAnnotator.current.length === 1) message = '请沿通道中心线点击方向点 A';
  else if (passageAnnotator.current.length === 2) message = '请沿通道中心线点击方向点 B';
  else message = '洞位已计算，继续点击可标注下一个洞';
  const click = passageAnnotator.lastClick;
  status.textContent = click?.inside
    ? `${message} · 最近点击 map X ${click.x.toFixed(3)} · Y ${click.y.toFixed(3)} · 栅格 ${click.u.toFixed(2)}, ${click.v.toFixed(2)}`
    : message;
}

function passageRenderRows() {
  const host = $('passageHoles');
  if (!host) return;
  host.innerHTML = passageAnnotator.holes.length
    ? passageAnnotator.holes.map((hole, index) =>
      `<div class="passageHoleRow"><b>洞 ${index + 1}</b><span>X ${hole.x.toFixed(3)} · Y ${hole.y.toFixed(3)} · 方向 ${hole.angle.toFixed(2)}°</span><button class="plain" data-passage-remove="${index}">删除</button></div>`).join('')
    : '<div class="empty">还没有完成的洞位</div>';
}

function passageCapture(px, py) {
  if (!passageAnnotator.map) return;
  const [u, v] = passageCanvasMapLocal(px, py);
  const world = passageMapCellToWorld(u, v);
  // passageCanvasMapLocal returns pixel/cell coordinates. Compare them
  // against the raster dimensions directly, without applying resolution a
  // second time.
  const epsilon = 1e-6;
  const inside = u >= -epsilon && v >= -epsilon &&
    u <= passageAnnotator.map.width + epsilon &&
    v <= passageAnnotator.map.height + epsilon;
  // Store the click in map coordinates. The feedback cross is redrawn from
  // these coordinates after every zoom or pan, so it stays on the map layer.
  passageAnnotator.lastClick = {u, v, inside, x: world[0], y: world[1]};
  if (u < -epsilon || v < -epsilon ||
      u > passageAnnotator.map.width + epsilon ||
      v > passageAnnotator.map.height + epsilon) {
    $('passageStatus').textContent = `点击点在地图范围外（map X ${world[0].toFixed(3)} · Y ${world[1].toFixed(3)} · 栅格 ${u.toFixed(2)}, ${v.toFixed(2)}），请重新点击`;
    passageDraw();
    return;
  }
  // A click exactly on the outer border can round to width/height.  Keep it
  // inside the last cell so the generated profile uses the same floor-based
  // raster check as calibrate_rmul_passages.py.
  const cu = Math.min(passageAnnotator.map.width - epsilon, Math.max(0, u));
  const cv = Math.min(passageAnnotator.map.height - epsilon, Math.max(0, v));
  passageAnnotator.current.push(passageMapCellToWorld(cu, cv));
  if (passageAnnotator.current.length === 3) {
    const [center, a, b] = passageAnnotator.current;
    passageAnnotator.holes.push({x: center[0], y: center[1], angle: passageAngle(a, b), a, b});
    passageAnnotator.current = [];
    passageRenderRows();
  }
  passageStatus();
  passageDraw();
}

async function passageLoadMap(name) {
  if (!name) return;
  try {
    const map = await apiJson('/api/passage/map?name=' + encodeURIComponent(name));
    if (!$('passageCanvas')) return;
    passageAnnotator.map = map;
    passageAnnotator.geometry = map.geometry || null;
    passageAnnotator.raster = passageMakeRaster(map);
    passageAnnotator.current = [];
    passageAnnotator.holes = [];
    passageAnnotator.zones = Array.isArray(map.semantic?.zones) ? map.semantic.zones : [];
    passageAnnotator.lastClick = null;
    passageResetView();
    passageRenderRows();
    passageStatus();
    const existing = $('passageExisting');
    if (existing) existing.textContent = tool === 'semantic'
      ? (passageAnnotator.zones.length ? `已加载 ${passageAnnotator.zones.length} 个语义区，保存时需勾选覆盖。` : '')
      : (map.profile ? '该地图已有 passage_profile.yaml，保存时需勾选覆盖。' : '');
  } catch (error) {
    passageAnnotator.map = null;
    passageAnnotator.raster = null;
    $('passageStatus').textContent = error.message;
  }
}

async function passageLoadMaps(select) {
  try {
    const result = await apiJson('/api/passage/maps');
    if (!select.isConnected) return;
    passageAnnotator.maps = result.maps || [];
    select.replaceChildren(...passageAnnotator.maps.map((entry) =>
      new Option(entry.name + (tool === 'semantic' && entry.semantic ? ' · 已有语义区' :
        tool !== 'semantic' && entry.profile ? ' · 已有洞位' : ''), entry.name)));
    if (!passageAnnotator.maps.length) {
      select.add(new Option('没有可用的本地地图', ''));
      $('passageStatus').textContent = '请先在调试台保存一张二维地图';
      return;
    }
    await passageLoadMap(select.value);
  } catch (error) {
    if (!$('passageStatus')) return;
    select.replaceChildren(new Option('读取地图失败', ''));
    $('passageStatus').textContent = error.message;
  }
}

function passagePage() {
  add(`<div class="passageTool">
    <p class="note">按顺序点击每个洞的三个点。第 1 点是洞中心 C，第 2、3 点是通道中心线上的 A、B。工具自动计算地图坐标和从地图 +X 逆时针的方向角，保存时只新增或更新 passage_profile.yaml，不修改原始 PGM。</p>
    <div class="passageControls flex">
      <label>地图 <select id="passageMapSelect"></select></label>
      <button class="outline" id="passageReload">刷新地图</button>
      <button class="outline" id="passageFit">全图</button>
      <button class="outline" id="passageUndo">撤销当前点</button>
      <button class="outline" id="passageReset">清空标注</button>
    </div>
    <div id="passageExisting" class="fieldHint"></div>
    <div class="passageLegend" aria-label="洞位标注图例">
      <span><i class="passageLegendBox passageLegendPosture"></i>过洞姿态区域（侧壁范围）</span>
      <span><i class="passageLegendBox passageLegendPortal"></i>洞口区域（门洞截面）</span>
      <span><i class="passageLegendLine"></i>通道中线</span>
    </div>
    <canvas id="passageCanvas" class="passageCanvas" aria-label="洞位标注地图"></canvas>
    <div id="passageStatus" class="passageStatus" role="status">正在读取地图…</div>
    <div id="passageHoles" class="passageHoles"></div>
    <div class="passageActions flex">
      <label class="passageOverwrite"><input type="checkbox" id="passageOverwrite"> 允许覆盖已有 passage_profile.yaml</label>
      <button class="outline" id="passagePreview">下载当前预览图</button>
      <button class="primary" id="passageSave">写入 passage_profile.yaml</button>
    </div>
  </div>`);
  const canvasEl = $('passageCanvas'), select = $('passageMapSelect');
  passageRenderRows();
  passageStatus();
  $('passageReload').onclick = () => passageLoadMaps(select);
  select.onchange = () => passageLoadMap(select.value);
  $('passageFit').onclick = passageResetView;
  $('passageReset').onclick = () => {
    passageAnnotator.current = [];
    passageAnnotator.holes = [];
    passageAnnotator.lastClick = null;
    passageRenderRows();
    passageStatus();
    passageDraw();
  };
  $('passageUndo').onclick = () => {
    if (passageAnnotator.current.length) passageAnnotator.current.pop();
    else passageAnnotator.holes.pop();
    passageRenderRows();
    passageStatus();
    passageDraw();
  };
  $('passageHoles').onclick = (event) => {
    const button = event.target.closest('[data-passage-remove]');
    if (!button) return;
    passageAnnotator.holes.splice(+button.dataset.passageRemove, 1);
    passageRenderRows();
    passageDraw();
  };
  installPassageCanvasInteractions(canvasEl, passageCapture);
  $('passagePreview').onclick = () => {
    const link = document.createElement('a');
    link.download = `${passageAnnotator.map?.name || 'map'}_passage_preview.png`;
    link.href = canvasEl.toDataURL('image/png');
    link.click();
  };
  $('passageSave').onclick = async () => {
    if (!passageAnnotator.map || !passageAnnotator.holes.length) {
      $('passageStatus').textContent = '请先完成至少一个洞的三点标注';
      return;
    }
    const button = $('passageSave');
    button.disabled = true;
    try {
      const result = await apiJson('/api/passage/profile', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({
          map: passageAnnotator.map.name,
          overwrite: $('passageOverwrite').checked,
          holes: passageAnnotator.holes.map(({x, y, angle}) => ({x, y, angle})),
        }),
      });
      $('passageStatus').textContent = `已写入 ${result.file}。启动实车导航时会自动发现这份配置。`;
      $('passageExisting').textContent = '该地图已有 passage_profile.yaml。再次保存需要勾选覆盖。';
    } catch (error) {
      $('passageStatus').textContent = error.message;
    } finally {
      button.disabled = false;
    }
  };
  passageLoadMaps(select);
}

function installPassageCanvasInteractions(canvasEl, capture) {
  canvasEl.onwheel = (event) => {
    if (!passageAnnotator.view) return;
    event.preventDefault();
    const [px, py] = passageCanvasPoint(event);
    const before = passageCanvasMapWorld(px, py);
    passageAnnotator.view.scale = Math.max(0.2, Math.min(900, passageAnnotator.view.scale * (event.deltaY < 0 ? 1.18 : 1 / 1.18)));
    const after = passageCanvasMapWorld(px, py);
    passageAnnotator.view.cx += before[0] - after[0];
    passageAnnotator.view.cy += before[1] - after[1];
    passageDraw();
  };
  canvasEl.onpointerdown = (event) => {
    if (!passageAnnotator.view) return;
    passageAnnotator.drag = [event.clientX, event.clientY, passageAnnotator.view.cx, passageAnnotator.view.cy];
    passageAnnotator.moved = false;
    canvasEl.setPointerCapture(event.pointerId);
  };
  canvasEl.onpointermove = (event) => {
    if (!passageAnnotator.drag) return;
    const dx = event.clientX - passageAnnotator.drag[0], dy = event.clientY - passageAnnotator.drag[1];
    if (Math.hypot(dx, dy) > 3) passageAnnotator.moved = true;
    if (!passageAnnotator.moved) return;
    passageAnnotator.view.cx = passageAnnotator.drag[2] - dx / passageAnnotator.view.scale;
    passageAnnotator.view.cy = passageAnnotator.drag[3] + dy / passageAnnotator.view.scale;
    passageDraw();
  };
  canvasEl.onpointerup = (event) => {
    if (passageAnnotator.drag && !passageAnnotator.moved) {
      const [px, py] = passageCanvasPoint(event);
      capture(px, py);
    }
    passageAnnotator.drag = null;
  };
  canvasEl.onpointercancel = () => { passageAnnotator.drag = null; };
}

function semanticRenderRows() {
  const host = $('semanticZones');
  if (!host) return;
  host.innerHTML = passageAnnotator.zones.length
    ? passageAnnotator.zones.map((zone, index) =>
      `<div class="passageHoleRow"><b>${esc(zone.code)}</b><span>${esc(zone.type)} · ${zone.polygon.length} 点 · ${zone.max_spin} rad/s</span><button class="plain" data-semantic-remove="${index}">删除</button></div>`).join('')
    : '<div class="empty">还没有已完成的语义区</div>';
}

function semanticCapture(px, py) {
  if (!passageAnnotator.map) return;
  const [u, v] = passageCanvasMapLocal(px, py);
  if (u < 0 || v < 0 || u > passageAnnotator.map.width || v > passageAnnotator.map.height) {
    $('passageStatus').textContent = '点击点在地图范围外，请重新点击';
    return;
  }
  const epsilon = 1e-6;
  const cu = Math.min(passageAnnotator.map.width - epsilon, Math.max(0, u));
  const cv = Math.min(passageAnnotator.map.height - epsilon, Math.max(0, v));
  passageAnnotator.current.push(passageMapCellToWorld(cu, cv));
  passageStatus();
  passageDraw();
}

function semanticPage() {
  add(`<div class="passageTool">
    <p class="note">在地图上逐点圈出语义区，保存到地图目录的 semantic_map.yaml。敌方补给区使用“敌方补给区（禁行）”，启动时会从导航用地图副本中栅格化禁行区，原始地图保持不变。此工具不代填未实测的 UL 区域坐标。</p>
    <div class="passageControls flex">
      <label>地图 <select id="passageMapSelect"></select></label>
      <button class="outline" id="passageReload">刷新地图</button>
      <button class="outline" id="passageFit">全图</button>
      <button class="outline" id="passageUndo">撤销顶点</button>
      <button class="outline" id="semanticFinish">完成当前区域</button>
      <button class="outline" id="passageReset">清空未完成区域</button>
      <button class="outline" id="semanticClearZones">清空所有区域</button>
    </div>
    <div class="passageControls flex semanticFields">
      <label>区域类型 <select id="semanticPreset">
        <option value="friendly_supply_zone">我方补给区</option>
        <option value="enemy_supply_zone">敌方补给区（禁行）</option>
        <option value="central_control_zone">中央控制区</option>
        <option value="custom">自定义语义区</option>
      </select></label>
      <label>code <input id="semanticCode" value="friendly_supply_zone" maxlength="64"></label>
      <label>type <input id="semanticType" value="supply" maxlength="64"></label>
      <label>最大自转 rad/s <input id="semanticSpin" type="number" min="0" max="20" step="0.1" value="5"></label>
    </div>
    <div id="passageExisting" class="fieldHint"></div>
    <div class="passageLegend" aria-label="语义区图例">
      <span><i class="semanticLegendBox friendly"></i>我方补给区</span>
      <span><i class="semanticLegendBox enemy"></i>禁行区</span>
      <span><i class="semanticLegendBox central"></i>中央控制区</span>
    </div>
    <canvas id="passageCanvas" class="passageCanvas" aria-label="语义区标注地图"></canvas>
    <div id="passageStatus" class="passageStatus" role="status">正在读取地图…</div>
    <div id="semanticZones" class="passageHoles"></div>
    <div class="passageActions flex">
      <label class="passageOverwrite"><input type="checkbox" id="passageOverwrite"> 允许覆盖已有 semantic_map.yaml</label>
      <button class="primary" id="semanticSave">写入 semantic_map.yaml</button>
    </div>
  </div>`);
  const canvasEl = $('passageCanvas'), select = $('passageMapSelect');
  const preset = $('semanticPreset'), code = $('semanticCode'), type = $('semanticType'), spin = $('semanticSpin');
  const presets = {
    friendly_supply_zone: ['friendly_supply_zone', 'supply', '5'],
    enemy_supply_zone: ['enemy_supply_zone', 'forbidden', '0'],
    central_control_zone: ['central_control_zone', 'central_control', '8'],
    custom: ['custom_zone', 'custom', '5'],
  };
  const updatePreset = () => {
    const [c, t, s] = presets[preset.value];
    code.value = c; type.value = t; spin.value = s;
    passageDraw();
  };
  preset.onchange = updatePreset;
  semanticRenderRows();
  passageStatus();
  $('passageReload').onclick = () => passageLoadMaps(select);
  select.onchange = () => passageLoadMap(select.value);
  $('passageFit').onclick = passageResetView;
  $('passageReset').onclick = () => {
    passageAnnotator.current = [];
    passageStatus();
    passageDraw();
  };
  $('semanticClearZones').onclick = () => {
    passageAnnotator.zones = [];
    semanticRenderRows();
    passageStatus();
    passageDraw();
  };
  $('passageUndo').onclick = () => {
    passageAnnotator.current.pop();
    passageStatus();
    passageDraw();
  };
  $('semanticFinish').onclick = () => {
    if (passageAnnotator.current.length < 3) {
      $('passageStatus').textContent = '一个语义区至少需要 3 个顶点';
      return;
    }
    passageAnnotator.zones.push({
      code: code.value.trim(), type: type.value.trim(), max_spin: Number(spin.value),
      polygon: passageAnnotator.current.slice(),
    });
    passageAnnotator.current = [];
    semanticRenderRows();
    passageStatus();
    passageDraw();
  };
  $('semanticZones').onclick = (event) => {
    const button = event.target.closest('[data-semantic-remove]');
    if (!button) return;
    passageAnnotator.zones.splice(Number(button.dataset.semanticRemove), 1);
    semanticRenderRows();
    passageDraw();
  };
  [code, type, spin].forEach((input) => input.addEventListener('input', passageDraw));
  installPassageCanvasInteractions(canvasEl, semanticCapture);
  $('semanticSave').onclick = async () => {
    if (!passageAnnotator.map || passageAnnotator.current.length) {
      $('passageStatus').textContent = passageAnnotator.current.length
        ? '请先完成或清除尚未闭合的区域' : '请先选择一张地图';
      return;
    }
    const button = $('semanticSave');
    button.disabled = true;
    try {
      const result = await apiJson('/api/semantic/map', {
        method: 'POST', headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({map: passageAnnotator.map.name, overwrite: $('passageOverwrite').checked,
          semantic: {frame_id: 'map', zones: passageAnnotator.zones}}),
      });
      passageAnnotator.zones = result.semantic.zones;
      $('passageStatus').textContent = `已写入 ${result.file}，敌方补给区禁行设置将在下次启动导航时生效。`;
      $('passageExisting').textContent = '该地图已有 semantic_map.yaml。再次保存需要勾选覆盖。';
      semanticRenderRows();
      passageDraw();
    } catch (error) {
      $('passageStatus').textContent = error.message;
    } finally {
      button.disabled = false;
    }
  };
  passageLoadMaps(select);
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
  if (id === 'passage') {
    passagePage();
  } else if (id === 'semantic') {
    semanticPage();
  } else if (id === 'speed') {
    const keys = speedKeys();
    if (!keys.length && !d.avoidance?.length) return add(blank('该包没有可用速度话题'));
    add(
      note(
        '各曲线保留源坐标系。平移模长可跨旋转坐标系比较；分量未做坐标变换，不直接相减。指令取 ROS 话题，不是串口报文。',
      ),
    );
    add('<div id="current"></div>');
    for (const spec of speedWaves()) plotWave($tools, spec);
    if (d.avoidance?.length) {
      for (const spec of avoidanceWaves()) if (hasWaveData(spec)) plotWave($tools, spec);
    }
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
    const keys = pathKeys(id);
    for (const spec of pathWaves(id)) plotWave($tools, spec);
    const planner = d.planner ? 'planner' : 'mpc';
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
    posePanel(frontPoses);
    const errors = [...poseErrors()];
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
      for (const spec of errorWaves(() => errors)) plotWave($tools, spec);
    } else add(note('缺少同参考系真值，不能计算定位误差。仿真「常规往返」可查看 XY 与航向误差。'));
    plotWave($tools, matchWave());
    plotWave($tools, cloudWave());
  } else if (id === 'correction') {
    posePanel(backPoses);
    const a = d.correction || d.fixed || [];
    if (a.length) {
      const delta = [...correctionSteps()];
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
        for (const spec of correctionWaves(() => delta)) plotWave($tools, spec);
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
    for (const spec of yawWaves()) plotWave($tools, spec);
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
    plotWave($tools, cloudWave(), '当前包 · 点数');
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
    add(note('数据来自采集主机。CPU 占用为全部逻辑核平均值，内存按 MemAvailable 计算。温度优先取最高 CPU 封装温度。'));
    if (d.live || d.resources?.length) {
      const temps = (d.resources || []).map(r => r[5]).filter(Number.isFinite);
      const current = d.live ? d.host?.[4] : temps.length ? temps.reduce((a, b) => a + b, 0) / temps.length : null;
      const reading = n => Number.isFinite(n) ? fmt(n, 1) + ' °C' : '—';
      add(stats([[d.live ? 'CPU 温度' : 'CPU 平均温度', reading(current)],
        [d.live ? '近期峰值' : '录制峰值', reading(temps.length ? temps.reduce((a, b) => Math.max(a, b)) : null)]]));
      if (!temps.length && !Number.isFinite(current))
        add(note(d.live ? '等待可用的 CPU 温度传感器读数。' : '该录制没有 CPU 温度数据。'));
    }
    if (mode === 'sim') add(note('仿真倍速按最近约 3 秒的底盘真值时间与现实时间之比估算。1.00× 表示同步，缺少连续真值时留空。'));
    if (!d.resources?.length) add(blank(d.live ? '收到 ROS 数据后开始记录资源曲线。' : '该录制没有整机资源样本。'));
    if (d.processes?.length) {
      add('<h3>进程开销</h3>' + note('当前启动组和调试台，按 CPU 排序。100% 表示占满一个逻辑核。RSS 含共享页，切换次数只统计主线程。首次采样和断流时差值留空。') +
        '<div id="processTable"></div>');
      download($tools, '导出进程 CSV', () => exportProcesses(d.processes));
    }
    for (const spec of resourceWaves()) plotWave($tools, spec);
    download($tools, '导出资源 CSV', () => exportResources(d.resources || []));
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
  if (tool === 'resources' && $('processTable')) {
    const frame = sample('processes'), host = $('processTable');
    const stamp = frame && t - frame[0] <= 3000 ? String(frame[0]) : 'missing';
    if (host.dataset.stamp !== stamp) {
      host.dataset.stamp = stamp;
      host.innerHTML = processTable(frame, t);
    }
  }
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
            Object.entries(planningStages).map(([k, label]) => [label, fmt(+p?.[k], 3), k]),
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
// 评测只读取已结束的包。每包生成一次，切换卡片或拖动时间轴不重复算整包。
const evaluations = new WeakMap();
function reportFor(data) {
  if (!evaluations.has(data)) evaluations.set(data, evaluateReplay(data));
  return evaluations.get(data);
}
const review = { module: 0, metric: 0, baseline: null, request: 0 };
function scoreClass(score) {
  return score == null ? 'unknown' : score >= 90 ? 'good' : score >= 80 ? 'fair' : score >= 60 ? 'watch' : 'poor';
}
function comparableMetric(a, b) {
  return b && a.name === b.name && a.source === b.source && a.score != null && b.score != null;
}
function scoreDelta(card, base) {
  if (!base || card.score == null || base.score == null) return '';
  if (!card.metrics.every((m, i) => comparableMetric(m, base.metrics[i]) || (m.score == null && base.metrics[i].score == null))) return '';
  const diff = card.score - base.score;
  return `<small class="${diff > 0 ? 'ok' : diff < 0 ? 'bad' : ''}">${diff > 0 ? '↑' : diff < 0 ? '↓' : '持平'}${diff ? Math.abs(diff) + ' 分' : ''}</small>`;
}
function displayCards(host, base) {
  const compact = host.id === 'scoreStrip';
  const grades = { unknown: '数据不足', good: '优秀', fair: '良好', watch: '待优化', poor: '较差' };
  host.innerHTML = reportFor(d).map((card, i) => {
    const grade = scoreClass(card.score);
    const scope = card.scope.includes('稳定性') ? '稳定性' : `${card.count}/3 项`;
    const badge = card.score == null ? `${card.count}/3 项` : `${scope} · ${grades[grade]}`;
    const issues = card.metrics.reduce((n, m) => n + m.issues.length, 0);
    return `<button type="button" data-module="${i}" class="scoreCard ${grade}" aria-pressed="${!compact && i === review.module}"
        title="${esc(card.scope)} · ${card.count}/3 项参与评分，点击查看详情">
        <span>${card.name}</span><strong>${card.score ?? '—'}</strong><small>${badge}</small>
        ${compact ? '' : `<div class="flex"><small>${issues ? `${issues} 段异常` : card.score == null ? '数据不足' : '未见越界'}</small>${scoreDelta(card, base?.[i])}</div>`}
      </button>`;
  }).join('');
}
function displayScoreStrip() {
  const host = $('scoreStrip');
  host.hidden = !!d.live;
  if (!host.hidden) displayCards(host);
}
function selectModule(event) {
  const button = event.target.closest('[data-module]');
  if (!button) return;
  review.module = +button.dataset.module;
  const metrics = reportFor(d)[review.module].metrics;
  const problem = metrics.findIndex((m) => m.issues.length);
  review.metric = problem < 0 ? Math.max(0, metrics.findIndex((m) => m.points.length)) : problem;
  if (page !== 'perf') setPage('perf');
  else renderReview();
}
$('scoreStrip').onclick = $('evalCards').onclick = selectModule;
$('evalBack').onclick = () => setPage('desk');
$('evalOpen').onclick = () => $('openBag').click();
$('evalCurrent').onchange = async () => {
  const entry = library[+$('evalCurrent').value];
  try { await load(entry); } catch (e) {
    $('evalCurrent').value = String(library.indexOf(active));
    $('evalStatus').textContent = '回放包加载失败：' + e.message;
  }
};
function sameScenario(other) {
  if (!other || other.mode !== d.mode) return false;
  return ['site', 'mapName', 'robot_model', 'dongshao_mode', 'world'].every((key) => {
    const a = d[key] || d.launch?.[key], b = other[key] || other.launch?.[key];
    return !a || !b || a === b;
  });
}
$('evalBase').onchange = async () => {
  const serial = ++review.request;
  const entry = library[$('evalBase').value];
  review.baseline = null;
  renderReview();
  if (!entry) return;
  $('evalStatus').textContent = '正在读取基准包…';
  try {
    const other = await dataFor(entry);
    if (serial !== review.request || page !== 'perf' || !library.includes(entry)) return;
    if (!sameScenario(other))
      throw Error('场地、车型或运行模式不同，请选择相同条件的回放包');
    review.baseline = entry;
    renderReview();
  } catch (e) {
    if (serial !== review.request) return;
    $('evalBase').value = '';
    $('evalStatus').textContent = '无法对比：' + e.message;
  }
};
function performancePage() {
  ++review.request;
  const current = $('evalCurrent'), base = $('evalBase');
  current.parentNode.hidden = base.parentNode.hidden = $('evalOpen').hidden = !!d.live;
  $('evalCards').hidden = $('evalDetail').hidden = !!d.live;
  if (d.live) {
    $('evalStatus').textContent = '评测需要完整回放包。停止录制后打开评测，或切换到「回放」查看已有记录。';
    return;
  }
  current.replaceChildren();
  base.replaceChildren(new Option('不对比', ''));
  if (review.baseline === active || !sameScenario(review.baseline?.data) || !library.includes(review.baseline)) review.baseline = null;
  library.forEach((entry, i) => {
    current.add(new Option(`${entry.mode === 'sim' ? '仿真' : '实车'} · ${entry.title}`, i, false, entry === active));
    if (entry !== active && entry.mode === mode) base.add(new Option(entry.title, i, false, entry === review.baseline));
  });
  const metrics = reportFor(d)[review.module].metrics;
  if (!metrics[review.metric].points.length) review.metric = Math.max(0, metrics.findIndex((m) => m.points.length));
  renderReview();
}
function metricValue(m) {
  return m.value == null ? '—' : `${fmt(m.value, m.unit === '次' ? 0 : 2)} ${m.unit}`;
}
function renderReview() {
  const baseline = review.baseline?.data;
  const other = baseline && reportFor(baseline);
  const card = reportFor(d)[review.module];
  const compare = other?.[review.module];
  const status = [`${mode === 'sim' ? '仿真' : '实车'} · ${sec(d.end)} s`, '按记录时间评估，延迟和采样会影响结果'];
  if (d.truncated || active?.truncated) status.push('录制已截断');
  if (baseline) status.push('按包起点叠图，请确认车型和路线一致');
  if (baseline?.truncated) status.push('基准包已截断');
  $('evalStatus').textContent = status.join('　/　');
  displayCards($('evalCards'), other);
  const metric = card.metrics[review.metric];
  const issues = card.metrics.flatMap((m, i) => m.issues.map(([ms, value, reason]) => ({ ms, value, reason, m, i }))).sort((a, b) => a.ms - b.ms);
  const detail = $('evalDetail');
  detail.innerHTML = `<div class="flex evalHeader"><h2>${card.name} <small>${esc(card.scope)}</small></h2>
      <small>${card.count}/3 项参与评分 · 点击指标切换波形</small></div>
    <div class="evalMetrics">${card.metrics.map((m, i) => {
      const b = compare?.metrics[i];
      const same = comparableMetric(m, b);
      const change = same ? (m.value - b.value) * Math.sign(m.good - m.bad) : 0;
      const comparison = same ? `基准 ${metricValue(b)} · ${Math.abs(change) < 0.005 ? '持平' : (change > 0 ? '改善 ' : '下降 ') + fmt(Math.abs(change)) + (m.unit === '%' ? ' 个百分点' : ' ' + m.unit)}` : '基准无可比数据';
      const reason = !m.points.length ? '未记录或无法配对' : m.score == null ? '样本不足' : `${m.score} 分`;
      return `<button class="evalMetric ${scoreClass(m.score)}" data-metric="${i}" aria-pressed="${i === review.metric}">
        <span>${m.name}</span><b>${metricValue(m)}</b><small>${reason} · ${m.points.length} 样本</small>
        ${other ? `<small>${comparison}</small>` : ''}</button>`;
    }).join('')}</div>
    <div class="evalBody"><div><div id="evalPlot"></div><p class="muted">${esc(metric.note)}</p></div>
    <aside><h3>异常定位 <small>${issues.length} 段</small></h3><div class="evalIssues">${issues.slice(0, 100).map(({ m, ms, value, reason, i }) =>
      `<button data-jump="${ms}" data-index="${i}" title="跳转到回放并查看波形"><time>${sec(ms)} s</time><span>${m.name} · ${fmt(value)} ${m.unit}${reason ? `<br><small>${esc(reason)}</small>` : ''}</span> →</button>`).join('') ||
      `<p class="muted">${card.count ? '已评指标未发现越界样本' : '没有可判定的样本'}</p>`}</div>
      <small>连续越界只列峰值${issues.length > 100 ? '，显示前 100 段' : ''}。点击跳转回放。</small></aside></div>
    <details><summary>评分依据与数据限制</summary><p>各项在满分和零分阈值之间线性计分，至少两项有效才取等权平均。90 / 80 / 60 分依次为优秀、良好、待优化的下限。分数仅供调参参考，不代表整机验收通过。</p>
      ${card.metrics.map((m) => `<p><b>${m.name}</b>　满分 ${m.good} ${m.unit} · 零分 ${m.bad} ${m.unit} · 至少 ${m.required} 个样本。${esc(m.note)}</p>`).join('')}
    </details>`;
  const host = $('evalPlot');
  if (metric.points.length) {
    const lines = [{ name: '当前包', points: metric.points }];
    const ref = compare?.metrics[review.metric];
    if (comparableMetric(metric, ref)) {
      const points = ref.points.filter(([ms]) => ms <= d.end);
      if (points.length) lines.push({ name: '基准包 · 同时间窗', points });
    }
    plot(host, `${metric.name} · ${metric.unit}`, lines);
  } else host.innerHTML = blank('该指标缺少可用数据');
}
$('evalDetail').onclick = (e) => {
  const select = e.target.closest('[data-metric]');
  if (select) {
    review.metric = +select.dataset.metric;
    renderReview();
    return;
  }
  const target = e.target.closest('[data-jump]');
  if (!target) return;
  review.metric = +target.dataset.index;
  const card = reportFor(d)[review.module], metric = card.metrics[review.metric];
  setPage('desk');
  const menu = $('replayWave');
  menu.querySelector('[data-review]')?.remove();
  const group = document.createElement('optgroup');
  group.label = card.name + '评测';
  group.dataset.review = 'true';
  const option = new Option(metric.name, 'review');
  option.spec = wave(metric.name, metric.unit, [[() => metric.points, '当前包']]);
  group.append(option);
  menu.append(group);
  menu.hidden = false;
  menu.value = 'review';
  showReplayWave();
  jump(+target.dataset.jump);
  $('speedPlot').scrollIntoView({ block: 'nearest' });
};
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

async function openInitialRecording() {
  const query = new URLSearchParams(location.search);
  if (!query.has('decision')) return load(library[0]);
  const id = query.get('decision');
  setPage('decision');
  if (!id) return load(library[0]);
  if (!await refreshServerRecordings()) throw Error('请通过本机调试台打开录制');
  const rec = serverRecordings.find(item => item.id === id);
  if (!rec) throw Error('本机没有这条决策录制');
  const entry = ensureServerEntry(rec);
  const ms = Number(query.get('ms'));
  if (Number.isFinite(ms)) entry.cursor = Math.max(0, ms);
  await load(entry);
}

openInitialRecording().catch((e) => {
  $('title').textContent = '回放读取失败：' + e.message;
  $('title').title = $('title').textContent;
});
