'use strict';
// node --test nav_debug/test_playback_clock.js
const assert = require('node:assert/strict');
const test = require('node:test');
const { createSimulationClock } = require('./web/playback_clock.js');

function fixture() {
  return {
    mode: 'sim',
    end: 4000,
    truth: [
      [0, 0, 0, 0, 'map', null, 0, 10],
      [1000, 1, 0, 0, 'map', null, 0, 10.5],
      [2000, 2, 0, 0, 'map', null, 0, 11.5],
      [3000, 3, 0, 0, 'map', null, 0, 11.5],
      [4000, 4, 0, 0, 'map', null, 0, 12.5],
    ],
    odom: [[500, 1, 0], [2500, 2, 0]],
    events: [[1500, '中间事件', '', 'info']],
  };
}

test('仿真时钟 1× 同步变速录制的所有时间轴并保留源数据', () => {
  const source = fixture();
  const clock = createSimulationClock(source);
  assert.ok(clock);
  assert.equal(clock.recordSpeed, 0.625);
  assert.equal(clock.data.end, 2500);
  assert.deepEqual(clock.data.odom, [[250, 1, 0], [1500, 2, 0]]);
  assert.deepEqual(clock.data.events, [[1000, '中间事件', '', 'info']]);
  assert.equal(source.odom[0][0], 500);
  assert.equal(source.events[0][0], 1500);
});

test('进度换算可往返，仿真暂停区间使用单调时间', () => {
  const clock = createSimulationClock(fixture());
  assert.equal(clock.toSimulation(1500), 1000);
  assert.equal(clock.toSimulation(2500), 1500);
  assert.equal(clock.toRecording(1250), 1750);
  assert.equal(clock.toSimulation(clock.toRecording(2000)), 2000);
  // 仿真时间在 1.5 s 暂停一秒，映射后记录仍为稳定排序的平坦段。
  assert.deepEqual(clock.data.truth.slice(2, 4).map((row) => row[0]), [1500, 1500]);
});

test('仿真时钟回退后重建单调回放时间', () => {
  const data = {
    mode: 'sim', end: 4000,
    truth: [
      [0, 0, 0, 0, 'map', null, 0, 5],
      [1000, 0, 0, 0, 'map', null, 0, 5.5],
      [2000, 0, 0, 0, 'map', null, 0, 6],
      [3000, 0, 0, 0, 'map', null, 0, 1],
      [4000, 0, 0, 0, 'map', null, 0, 1.5],
    ],
    events: [[2500, '重置后', '', 'info']],
  };
  const clock = createSimulationClock(data);
  assert.ok(clock);
  assert.deepEqual(clock.data.truth.map((row) => row[0]), [0, 500, 1000, 1000, 1500]);
  assert.deepEqual(clock.data.events, [[1000, '重置后', '', 'info']]);
});

test('实车、实时数据或缺少有效真值时间戳时不提供仿真时钟', () => {
  const source = fixture();
  assert.equal(createSimulationClock({ ...source, mode: 'real' }), null);
  assert.equal(createSimulationClock({ ...source, live: true }), null);
  assert.equal(createSimulationClock({ ...source, truth: [[0, 0, 0, 0, 'map', null, 0, 1]] }), null);
  assert.equal(createSimulationClock({ ...source, truth: [[0, 0, 0, 0], [1000, 0, 0, 0]] }), null);
  assert.equal(createSimulationClock({ ...source, truth: [[0, 0, 0, 0, 'map', null, 0, 1], [1500, 0, 0, 0, 'map', null, 0, 1.5]] }), null);
});

test('切换回录制时间可恢复当前游标，边界和同毫秒样本稳定', () => {
  const clock = createSimulationClock(fixture());
  const currentRecordingMs = 3500;
  const currentSimulationMs = clock.toSimulation(currentRecordingMs);
  assert.equal(Math.round(clock.toRecording(currentSimulationMs)), currentRecordingMs);
  assert.equal(clock.toSimulation(-100), 0);
  assert.equal(clock.toSimulation(9000), 2500);

  const duplicate = createSimulationClock({
    mode: 'sim', end: 3000,
    truth: [[0, 0, 0, 0, 'map', null, 0, 1], [1000, 0, 0, 0, 'map', null, 0, 2],
      [1000, 0, 0, 0, 'map', null, 0, 2.1], [3000, 0, 0, 0, 'map', null, 0, 4]],
    events: [[1000, 'a'], [1000, 'b']],
  });
  assert.deepEqual(duplicate.data.events, [[1100, 'a'], [1100, 'b']]);
});
