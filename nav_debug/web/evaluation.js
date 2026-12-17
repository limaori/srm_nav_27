'use strict';
// 回放包内的观测值，不依赖当前工作台光标、REF 历史样例或实时状态。
function evaluateReplay(data) {
  const finite = Number.isFinite;
  const number = (v) => (typeof v === 'string' && v.trim() ? Number(v) : finite(v) ? v : NaN);
  const sim = data.mode === 'sim';
  const truth = sim ? data.truth || [] : [];
  const odom = data.odom || [];
  const xy = (r) => r && finite(r[1]) && finite(r[2]);
  const distance = (a, b) => Math.hypot(a[1] - b[1], a[2] - b[2]);
  function latest(rows, ms) {
    let lo = 0, hi = rows?.length || 0;
    while (lo < hi) {
      const mid = (lo + hi) >>> 1;
      if (rows[mid][0] <= ms) lo = mid + 1;
      else hi = mid;
    }
    return rows?.[lo - 1];
  }
  // 插值只在相邻样本之间进行，断流时不补帧。不同地图坐标系不做绝对误差比较。
  function poseAt(rows, ms, frame) {
    let lo = 0, hi = rows.length;
    while (lo < hi) {
      const mid = (lo + hi) >>> 1;
      if (rows[mid][0] < ms) lo = mid + 1;
      else hi = mid;
    }
    const b = rows[lo], a = rows[lo - 1];
    if (!xy(b) || !frame || b[4] !== frame) return;
    if (b[0] === ms) return b;
    if (!xy(a) || a[4] !== frame || b[0] - a[0] > 150) return;
    const u = (ms - a[0]) / (b[0] - a[0]);
    return [ms, a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2])];
  }
  const mean = (v) => v.reduce((sum, x) => sum + x, 0) / v.length;
  const rms = (v) => Math.sqrt(mean(v.map((x) => x * x)));
  const p95 = (v) => v.sort((a, b) => a - b)[Math.ceil(v.length * 0.95) - 1];
  const max = (v) => v.reduce((a, b) => Math.max(a, b));
  const min = (v) => v.reduce((a, b) => Math.min(a, b));
  // good / bad 是工程参考分界，不是验收标准；缺测和样本过少的项不参与平均。
  function metric(name, unit, rows, aggregate, good, bad, note, required = 1, source = '') {
    const points = rows.filter(([ms, v]) => finite(ms) && finite(v));
    const value = points.length ? aggregate(points.map((r) => r[1])) : null;
    const score = value == null || points.length < required || !finite(good) ? null :
      Math.round(100 * Math.max(0, Math.min(1, (bad - value) / (bad - good))));
    const issues = [];
    let peak;
    for (const row of points) {
      const failed = bad > good ? row[1] >= bad : row[1] <= bad;
      if (!failed) peak = null;
      else if (!peak) { peak = row; issues.push(row); }
      else if (bad > good ? row[1] > peak[1] : row[1] < peak[1]) {
        peak = row;
        issues[issues.length - 1] = row;
      }
    }
    return { name, unit, points, value, score, good, bad, note, required, issues, source };
  }
  function card(name, metrics, scope) {
    const scored = metrics.filter((m) => m.score != null);
    const score = scored.length >= 2 ? Math.round(mean(scored.map((m) => m.score))) : null;
    return { name, metrics, scope, score, count: scored.length };
  }
  function transform(r, tr) {
    const c = Math.cos(tr[3]), s = Math.sin(tr[3]);
    return [r[0], tr[1] + c * r[1] - s * r[2], tr[2] + s * r[1] + c * r[2]];
  }
  function front() {
    const poses = odom.length ? odom : data.lidar || [];
    const label = odom.length ? '导航里程计' : '雷达里程计';
    const gaps = [], errors = [], relative = [];
    const gtMode = data.launch?.localization_mode === 'ground_truth';
    for (let i = 0; i < poses.length; i++) {
      const r = poses[i], ms = r[0];
      if (i && ms > poses[i - 1][0]) gaps.push([ms, ms - poses[i - 1][0]]);
      if (!truth.length || !odom.length || gtMode || !xy(r)) continue;
      const gt = poseAt(truth, ms, r[4]);
      if (!gt) continue;
      const dx = r[1] - gt[1], dy = r[2] - gt[2];
      const prev = latest(errors, ms - 1000);
      if (prev && prev[3] === r[4] && ms - prev[0] <= 1100)
        relative.push([ms, 100 * Math.hypot(dx - prev[1], dy - prev[2])]);
      errors.push([ms, dx, dy, r[4]]);
    }
    const hz = gaps.map(([ms, dt]) => [ms, 1000 / dt]);
    const frequency = metric('记录频率', 'Hz', hz, (v) => v.length / v.reduce((s, f) => s + 1 / f, 0),
      15, 5, `${label}的有效记录频率，含采集降采样；曲线为相邻帧瞬时频率。`, 5, label);
    if (errors.length) {
      const initial = errors[0];
      const drift = errors.filter((r) => r[3] === initial[3]).map((r) => [r[0], distance(initial, r) * 100]);
      return card('定位前端', [
        metric('1 s 位移误差 P95', 'cm', relative, p95, 2, 10, '同系导航位姿与真值的位移差，间隔 1.0–1.1 s；不是完整 SE(3) RPE。', 5),
        metric('累计漂移峰值', 'cm', drift, max, 5, 30, '扣除首对样本的 XY 偏移，取相对初始偏移的最大变化。', 5),
        frequency,
      ], '仿真 · 按记录时间比较导航位姿，含延迟及可能的后端修正');
    }
    return card('定位前端', [
      metric('最大记录间隔', 'ms', gaps, max, 100, 500, '相邻位姿记录间隔；空档也可能来自录制端。', 5, label),
      metric('匹配点非零占比', '%', (data.matches || []).map(([ms, n]) => [ms, finite(n) ? (n > 0 ? 100 : 0) : NaN]),
        mean, 99, 90, '按已记录匹配帧统计，不是定位精度。', 5),
      frequency,
    ], gtMode ? '真值直通 · 仅看记录稳定性' : `${label} · 无可配对真值，仅看稳定性`);
  }
  function back() {
    const loc = data.loc || [], lost = [], losses = [], global = [], gain = [];
    let wasLost = false, count = 0, initial;
    for (const [ms, status] of loc) {
      if (!status || status === 'UNKNOWN') continue;
      if (status === 'LOST' && !wasLost) losses.push([ms, ++count]);
      wasLost = status === 'LOST';
      lost.push([ms, count]);
    }
    const loss = metric('进入 LOST 次数', '次', lost, max, 0, 2, '连续 LOST 只计一次。曲线显示累计次数。', 5);
    loss.issues = losses;
    // 两条分支只改变 map→odom；不拿同一份修正后位姿给自己做真值。
    if (truth.length && data.correction?.length && !data.staticTF) for (const r of odom) {
      if (r[4] !== 'odom' || !xy(r)) continue;
      const tr = latest(data.correction, r[0]), gt = poseAt(truth, r[0], 'map');
      if (!gt || !xy(tr) || tr[4] !== 'map' || !finite(tr[3]) || r[0] - tr[0] > 500) continue;
      initial ??= tr;
      const after = distance(transform(r, tr), gt), before = distance(transform(r, initial), gt);
      global.push([r[0], 100 * after]);
      if (before >= 0.01) gain.push([r[0], 100 * (1 - after / before)]);
    }
    if (global.length) return card('定位后端', [
      metric('全局 XY RMSE', 'cm', global, rms, 5, 20, '用当时有效的 map → odom 变换里程计，与 map 系真值比较。', 5),
      metric('修正改善率均值', '%', gain, mean, 50, 0, '对照固定首个变换的误差，逐帧计算改善率；基准误差小于 1 cm 不计。', 5),
      loss,
    ], '仿真 · 动态 TF 修正效果');
    const normal = loc.filter((r) => r[1] && r[1] !== 'UNKNOWN').map(([ms, status]) => [ms, status === 'NORMAL' ? 100 : 0, status]);
    const frozen = loc.filter((r) => ['true', 'false'].includes(String(r[5]))).map((r) => [r[0], String(r[5]) === 'true' ? 100 : 0]);
    return card('定位后端', [
      metric('NORMAL 帧占比', '%', normal, mean, 99, 90, '按已知状态帧数统计，健康不等于全局准确。', 5),
      metric('TF 冻结帧占比', '%', frozen, mean, 0, 10, '按记录的 tf_frozen 标志统计。', 5), loss,
    ], '缺少同系真值或动态修正 · 仅看状态稳定性');
  }
  function geometry(pts) {
    let length = 0, turn = 0, prev;
    for (let i = 1; i < pts.length; i++) {
      const dx = pts[i][0] - pts[i - 1][0], dy = pts[i][1] - pts[i - 1][1];
      const ds = Math.hypot(dx, dy);
      if (ds < 1e-6) continue;
      length += ds;
      const a = Math.atan2(dy, dx);
      if (prev != null) turn = Math.max(turn, Math.abs(Math.atan2(Math.sin(a - prev), Math.cos(a - prev))));
      prev = a;
    }
    return { length, turn: turn * 180 / Math.PI };
  }
  function paths() {
    const lengths = [], ratios = [], delays = [], clearance = [];
    let goal;
    for (const [ms, pts, frame] of data.plan || []) {
      if (pts.length < 2) continue;
      const { length } = geometry(pts);
      const direct = Math.hypot(pts.at(-1)[0] - pts[0][0], pts.at(-1)[1] - pts[0][1]);
      lengths.push([ms, length]);
      if (direct > 0.1) ratios.push([ms, length / direct]);
      const g = latest(data.goal, ms);
      if (g && g !== goal && (g[3] || 'map') === frame && Math.hypot(g[1] - pts.at(-1)[0], g[2] - pts.at(-1)[1]) <= 0.5) {
        delays.push([ms, ms - g[0]]);
        goal = g;
      }
      const grid = latest(data.grid, ms)?.[1];
      if (grid && frame && frame === grid.frame) clearance.push([ms, pathClearance(pts, grid)]);
    }
    if (gridBudget < 0) clearance.length = 0;
    const avg = lengths.length ? `平均 ${mean(lengths.map((r) => r[1])).toFixed(2)} m` : '缺少全局路径';
    return card('规划前端', [
      metric('路径绕行系数', '倍', ratios, mean, 1.1, 2, `${avg}；路径长度 ÷ 直线距离，起终点不足 10 cm 不计。仅同场景比较。`),
      metric('中心线最小净空', 'm', clearance, min, 0.5, 0.15, gridBudget < 0 ? '超出地图采样预算，未评净空。' : '同系静态地图按栅格采样，至占用格中心，1 m 封顶；非车体轮廓碰撞检查。'),
      metric('首条路径延迟 P95', 'ms', delays, p95, 100, 500, '从记录目标到首条终点匹配的全局路径，非搜索器内部耗时。'),
    ], `全局 plan · ${avg}`);
  }
  // 只查询 1 m 内的占用格；未知或越界的路径不评净空。限制单包采样工作量。
  let gridBudget = 8000000;
  function pathClearance(pts, grid) {
    const { w, h, res, a, values } = grid;
    if (gridBudget < 0 || !(res > 0) || !a || values?.length !== w * h) return NaN;
    const c = Math.cos(a[2]), s = Math.sin(a[2]);
    let best = 1;
    for (let i = 1; i < pts.length; i++) {
      const [x, y] = pts[i - 1], dx = pts[i][0] - x, dy = pts[i][1] - y;
      const n = Math.max(1, Math.ceil(Math.hypot(dx, dy) / res));
      for (let j = i === 1 ? 0 : 1; j <= n; j++) {
        const u = x + dx * j / n - a[0], v = y + dy * j / n - a[1];
        const gx = (u * c + v * s) / res, gy = (v * c - u * s) / res;
        if (!(gx >= 0 && gx < w && gy >= 0 && gy < h)) return NaN;
        const center = values[Math.floor(gy) * w + Math.floor(gx)];
        if (center === 255 || center < 0) return NaN;
        if (center >= 65) return 0;
        const radius = best / res;
        const left = Math.max(0, Math.floor(gx - radius)), right = Math.min(w - 1, Math.floor(gx + radius));
        for (let iy = Math.max(0, Math.floor(gy - radius)); iy <= Math.min(h - 1, gy + radius); iy++) {
          gridBudget -= right - left + 1;
          if (gridBudget < 0) return NaN;
          for (let ix = left; ix <= right; ix++) {
            const cell = values[iy * w + ix];
            if (cell >= 65 && cell !== 255) best = Math.min(best, res * Math.hypot(ix + 0.5 - gx, iy + 0.5 - gy));
          }
        }
      }
    }
    return best;
  }
  function planning() {
    const turns = [], accepted = [], times = [];
    for (const [ms, pts] of data.local || []) if (pts.length >= 3) turns.push([ms, geometry(pts).turn]);
    const diag = data.planner?.length ? data.planner : data.mpc || [];
    for (const [ms, v] of diag) {
      const duration = number(v.planning_time_ms);
      if (duration > 0) times.push([ms, duration]);
    }
    for (const [ms, v] of data.mpc || []) {
      const result = v.external_validation_result;
      if (result && result !== 'none') accepted.push([ms, result === 'accepted' ? 100 : 0, result]);
    }
    const external = !!accepted.length;
    if (!external) for (const [ms, v] of diag) {
      if (v.planning_result === 'success') accepted.push([ms, 100]);
      else if (/fail|reject|expired/i.test(v.planning_result)) accepted.push([ms, 0, v.planning_result]);
    }
    return card('规划后端', [
      metric('最大折角 P95', '°', turns, p95, 10, 60, '每条局部轨迹的最大几何折角，受采样间距影响，不代表时间平滑度或 Jerk。', 3),
      metric(external ? '轨迹接受帧占比' : '规划成功帧占比', '%', accepted, mean, 99, 90,
        external ? '只统计有外部验证结果的控制诊断帧，并非独立轨迹数。' : '仅统计明确成功、失败、过期或拒绝的规划诊断帧。', 3),
      metric('规划耗时 P95', 'ms', times, p95, 50, 100, 'planning_time_ms 正值样本，按 100 ms 参考周期。', 3, diag === data.planner ? 'planner' : 'mpc'),
    ], '局部轨迹 · 规划与验证诊断');
  }
  function control() {
    const cross = [], speeds = [], goals = [];
    const output = sim ? data.sim : data.chassis;
    const command = output?.length ? output : data.body;
    const measured = sim && data.truthVel?.length ? data.truthVel : data.feedback?.length ? data.feedback : data.odomVel;
    const chain = `${!command ? '缺指令' : command === data.body ? '车体系指令' : '末级指令'} → ${!measured ? '缺反馈' : measured === data.truthVel ? '真值速度' : measured === data.feedback ? '底盘反馈' : '里程计速度'}`;
    const speed = (r) => finite(r[4]) ? r[4] : xy(r) ? Math.hypot(r[1], r[2]) : NaN;
    for (const r of measured || []) {
      const cmd = latest(command, r[0]);
      if (cmd && r[0] - cmd[0] <= 100 && Math.max(speed(r), speed(cmd)) > 0.03)
        speeds.push([r[0], Math.abs(speed(r) - speed(cmd))]);
    }
    for (const [ms, v] of data.mpc || []) {
      const error = number(v.cross_track_error);
      if (finite(error) && (!v.stop_reason || v.stop_reason === 'none')) cross.push([ms, Math.abs(error) * 100]);
    }
    // 旧诊断始终填 0，不能据此判定完美跟踪。
    const diagnostic = cross.some((r) => r[1] > 0);
    if (!diagnostic) {
      cross.length = 0;
      // 每条局部轨迹只投影一次，避免按位姿帧反复扫描整条轨迹。
      for (const [ms, pts, frame] of data.local || []) {
        const r = poseAt(odom, ms, frame);
        if (!r || pts.length < 2) continue;
        let nearest = Infinity;
        for (let i = 1; i < pts.length; i++) {
          const [x, y] = pts[i - 1], dx = pts[i][0] - x, dy = pts[i][1] - y;
          const length2 = dx * dx + dy * dy;
          if (!length2) continue;
          const u = Math.max(0, Math.min(1, ((r[1] - x) * dx + (r[2] - y) * dy) / length2));
          nearest = Math.min(nearest, Math.hypot(r[1] - x - u * dx, r[2] - y - u * dy));
        }
        if (finite(nearest)) cross.push([ms, nearest * 100]);
      }
    }
    let lastGoal;
    for (const [ms, status] of data.nav || []) {
      if (status !== 4) continue;
      const g = latest(data.goal, ms);
      if (!xy(g) || g === lastGoal) continue;
      const actual = poseAt(truth, ms, g[3] || 'map');
      if (actual) goals.push([ms, distance(g, actual) * 100]);
      lastGoal = g;
    }
    return card('控制器', [
      metric(diagnostic ? '横向跟踪 RMSE' : '局部轨迹偏差 RMSE', 'cm', cross, rms, 3, 10,
        diagnostic ? '运动控制诊断 cross_track_error。' : '横向诊断缺失或全零，改用发布时同系里程计到局部轨迹的最近距离，仅为几何偏差。', 5),
      metric('速度响应 RMSE', 'm/s', speeds, rms, 0.1, 0.5,
        `${chain}，取反馈前 100 ms 内最近指令，排除双侧静止。只比较平移速率，不含方向误差。`, 5, chain),
      metric('到点误差均值', 'cm', goals, mean, 5, 30, '需对应目标、成功状态及同系独立真值，统计成功时刻而非停稳后。'),
    ], '跟踪与响应 · 包含执行链路影响');
  }
  return [front(), back(), paths(), planning(), control()];
}
