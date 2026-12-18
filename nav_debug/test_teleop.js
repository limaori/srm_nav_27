'use strict';
// node --test nav_debug/test_teleop.js；模拟浏览器事件，不连接 ROS 或调试台。
const assert = require('node:assert/strict');
const test = require('node:test');
const fs = require('node:fs');
const vm = require('node:vm');
const tick = () => new Promise((resolve) => setImmediate(resolve));

function setup(started = Promise.resolve(), popup = false) {
  const elements = new Map();
  function element(id) {
    if (!elements.has(id)) elements.set(id, Object.assign(new EventTarget(), {
      hidden: true, style: {}, classList: { toggle() {} }, focus() {},
      querySelector: (s) => element(s.slice(1)), querySelectorAll: () => [],
    }));
    return elements.get(id);
  }
  const makeWindow = () => Object.assign(new EventTarget(), {
    document: Object.assign(new EventTarget(), {
      getElementById: element, hasFocus: () => true, createElement: () => ({}),
      body: { append(node) { this.panel = node; } }, head: { append() {} },
    }),
    focus() {}, setInterval: () => 1, clearInterval() {}, close() { this.closed = true; },
  });
  const window = makeWindow(), child = popup ? makeWindow() : null;
  window.open = () => child;
  const create = vm.runInNewContext(fs.readFileSync(`${__dirname}/web/teleop.js`, 'utf8') + '\ncreateTeleop',
    { document: window.document, window, URL, location: { href: "http://localhost/" }, innerWidth: 900, innerHeight: 600 });
  const calls = [], frames = [];
  const control = create(async (url, options) => {
    const action = url.split('/').pop();
    const payload = JSON.parse(options.body || '{}');
    calls.push(action === 'key' ? payload.key : action === 'speed' ? payload.speed : action);
    if (action === 'start') {
      frames.push(JSON.parse(options.body).frame);
      await started;
    }
    return { running: true, allowed: true };
  }, () => {});
  control.setAllowed(true);
  element('teleopOptions').onclick();
  const key = (code, type = 'keydown', props = {}) =>
    window.dispatchEvent(Object.assign(new Event(type), { code, key: 'Process', ...props }));
  return { calls, frames, key, control, element, window, child };
}

test('物理键、组合方向及同向多键按最后一次释放停车', async () => {
  const { calls, key } = setup();
  await tick();
  key('KeyW'); key('ArrowUp'); key('KeyD');
  await tick();
  key('KeyW', 'keyup'); key('KeyD', 'keyup'); key('ArrowUp', 'keyup');
  await tick();
  assert.deepEqual(calls, ['start', 'W', 'D', '4', '1']);
});

test('失焦和空格清空方向，回焦和自动重复不会恢复运动，任务结束关闭遥控', async () => {
  const { calls, key, window, control } = setup();
  await tick();
  key('KeyQ'); await tick();
  window.dispatchEvent(new Event('blur'));
  window.dispatchEvent(new Event('focus'));
  key('KeyQ', 'keydown', { repeat: true }); key('KeyQ', 'keyup');
  key('KeyA', 'keydown', { ctrlKey: true }); key('KeyE'); await tick();
  key('Space'); key('KeyE', 'keyup'); await tick();
  control.setAllowed(false); key('KeyW'); await tick();
  assert.deepEqual(calls, ['start', 'Q', ' ', 'E', ' ', 'stop']);
});

test('启动期间已松开的方向不补发，关闭后迟到的启动响应不重新启用', async () => {
  let ready;
  const started = new Promise((resolve) => { ready = resolve; });
  const a = setup(started), b = setup(started);
  await tick();
  a.key('KeyA'); a.key('KeyA', 'keyup'); a.key('KeyS');
  b.key('KeyW'); b.element('teleopClose').onclick();
  ready(); await tick();
  assert.deepEqual(a.calls, ['start', 'S']);
  assert.deepEqual(b.calls, ['start', 'stop']);
});


test('点击直接弹出控制窗，仅小窗接收按键，关闭时停止遥控', async () => {
  const { window, child, element, key, calls } = setup(undefined, true);
  assert.equal(child.document.body.panel, element('teleopDialog'));
  await tick();
  key('KeyD');
  child.dispatchEvent(Object.assign(new Event('keydown'), { code: 'KeyW', key: 'w' }));
  await tick();
  child.dispatchEvent(new Event('pagehide'));
  await tick();
  assert.equal(window.document.body.panel, element('teleopDialog'));
  assert.equal(element('teleopDialog').hidden, true);
  assert.deepEqual(calls, ['start', 'W', 'stop']);
});

test('切换场地 / 车头先停车，旧按键不带入新会话', async () => {
  const { calls, frames, key, element } = setup();
  await tick();
  key('KeyW'); await tick();
  element('teleopFrame').onclick(); await tick();
  key('KeyW', 'keydown', { repeat: true }); key('KeyW', 'keyup'); await tick();
  assert.deepEqual(frames, ['world', 'body']);
  assert.deepEqual(calls, ['start', 'W', 'stop', 'start']);
  key('KeyW'); await tick();
  assert.equal(calls.at(-1), 'W');
});

test('物理键、方向键和无 code 的大小写回退匹配各自的释放码', async () => {
  const { calls, key } = setup();
  await tick();
  for (const code of ['KeyW', 'KeyS', 'KeyA', 'KeyD', 'KeyQ', 'KeyE',
                      'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight', '']) {
    key(code, 'keydown', { key: code ? 'Process' : 'W' }); await tick();
    key(code, 'keyup', { key: code ? 'Process' : 'w' }); await tick();
  }
  assert.deepEqual(calls, ['start', ...'W1S2A3D4Q5E6W1S2A3D4W1']);
});


test('0/1/2 与小键盘选择平移档位，不与方向释放协议冲突', async () => {
  const { calls, key } = setup();
  await tick();
  key('KeyW'); await tick();
  key('Digit1'); key('Digit1', 'keydown', { repeat: true }); key('Numpad2'); key('Digit0');
  key('Digit3'); key('KeyW', 'keyup'); await tick();
  assert.deepEqual(calls, ['start', 'W', 1, 2, 0.5, '1']);
});
