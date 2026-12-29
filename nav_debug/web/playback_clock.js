'use strict';

// 将录制主机时间映射到单调递增的 Gazebo 仿真时间。
// 作为独立模块供浏览器工作台与 Node 回归测试共用。
function createSimulationClock(data) {
  if (!data || data.live || data.mode !== 'sim' || !Array.isArray(data.truth)) return null;
  const rows = data.truth
    .filter((row) => Array.isArray(row) && Number.isFinite(row[0]) && Number.isFinite(row[7]))
    .map((row, order) => ({ record: row[0], raw: row[7] * 1000, order }))
    .sort((a, b) => a.record - b.record || a.order - b.order);
  if (rows.length < 2) return null;

  const unique = [];
  for (const row of rows) {
    if (unique.length && unique[unique.length - 1].record === row.record) unique[unique.length - 1] = row;
    else unique.push(row);
  }
  if (unique.length < 2) return null;

  const points = [{ record: unique[0].record, sim: 0 }];
  let raw = unique[0].raw;
  let sim = 0;
  for (let i = 1; i < unique.length; i++) {
    // Gazebo pauses create flat intervals. Clock resets keep the replay clock
    // monotonic, then count time from the reset value onward.
    sim += Math.max(0, unique[i].raw - raw);
    raw = unique[i].raw;
    points.push({ record: unique[i].record, sim });
  }

  const first = points[0];
  const last = points[points.length - 1];
  const recordSpan = last.record - first.record;
  const simSpan = last.sim;
  if (recordSpan < 1000 || simSpan < 1000) return null;

  const toSimulation = (value) => {
    if (value <= first.record) return 0;
    if (value >= last.record) return simSpan;
    let lo = 1;
    let hi = points.length;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (points[mid].record < value) lo = mid + 1;
      else hi = mid;
    }
    const a = points[lo - 1];
    const b = points[lo];
    const part = (value - a.record) / (b.record - a.record);
    return a.sim + (b.sim - a.sim) * part;
  };

  const toRecording = (value) => {
    if (value <= 0) return first.record;
    if (value >= simSpan) return last.record;
    // Lower-bound search makes a paused interval resolve to its first instant.
    let lo = 1;
    let hi = points.length;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (points[mid].sim < value) lo = mid + 1;
      else hi = mid;
    }
    const a = points[lo - 1];
    const b = points[lo];
    if (b.sim <= a.sim) return b.record;
    return a.record + ((value - a.sim) / (b.sim - a.sim)) * (b.record - a.record);
  };

  const replay = { ...data };
  for (const [key, value] of Object.entries(data)) {
    if (!Array.isArray(value) || !Array.isArray(value[0]) || !Number.isFinite(value[0][0])) continue;
    // The mapping is monotonic, so already ordered recordings remain ordered.
    // Preserve input order for samples that collapse onto a paused-clock instant.
    replay[key] = value.map((row) => [Math.round(toSimulation(row[0])), ...row.slice(1)]);
  }
  replay.start = 0;
  replay.end = Math.max(1, Math.round(toSimulation(Number(data.end) || last.record)));
  replay.simClock = {
    recordSpeed: simSpan / recordSpan,
    firstRecordMs: first.record,
    lastRecordMs: last.record,
  };
  return { data: replay, toSimulation, toRecording, recordSpeed: simSpan / recordSpan };
}

if (typeof module !== 'undefined' && module.exports) module.exports = { createSimulationClock };
