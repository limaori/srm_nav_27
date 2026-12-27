'use strict';

function createTeleop(apiJson, pollFeedback) {
  const trigger = document.getElementById('teleopOptions');
  const panel = document.getElementById('teleopDialog');
  const handle = panel.querySelector('#teleopHandle');
  const pop = panel.querySelector('#teleopPop');
  const retry = panel.querySelector('#teleopStart');
  const state = panel.querySelector('#teleopState');
  const truth = panel.querySelector('#teleopTruth');
  const frame = panel.querySelector('#teleopFrame');
  let reference = 'world';
  const gears = [...panel.querySelectorAll('[data-speed]')];
  const buttons = [...panel.querySelectorAll('[data-teleop-key]')];
  const release = { w: '1', s: '2', a: '3', d: '4', q: '5', e: '6' };
  const arrows = { ArrowUp: 'w', ArrowDown: 's', ArrowLeft: 'a', ArrowRight: 'd' };
  // 多个输入可以按住同一方向（如 W 和 ↑），最后一个松开时才撤销。
  const inputs = new Map();
  let view = window, drag = null, heartbeat = null;
  let session = null, queue = Promise.resolve(), stopFeedback = () => {};

  function feedback(payload) {
    if (panel.hidden) return;
    const pose = payload?.truth?.at(-1);
    if (!payload?.active || !pose || !pose.slice(1, 4).every(Number.isFinite) ||
        payload.end - pose[0] > 750 || payload.snapshot_age_ms > 1000) {
      truth.textContent = '等待 Gazebo 真值…';
      return;
    }
    const [, x, y, yaw] = pose;
    truth.textContent = `真值 X${x.toFixed(2)} Y${y.toFixed(2)} ${Math.round(yaw * 180 / Math.PI)}°`;
  }

  function monitorFeedback() {
    stopFeedback();
    const win = view;
    const timer = win.setInterval(pollFeedback, 500);
    stopFeedback = () => win.clearInterval(timer);
    pollFeedback();
  }

  function render() {
    const held = new Set(inputs.values());
    for (const b of buttons) b.classList.toggle('held', held.has(b.dataset.teleopKey));
    const focused = view.document.hasFocus() && !view.document.hidden;
    state.classList.toggle('online', Boolean(session?.ready && focused));
    retry.hidden = Boolean(session);
    frame.disabled = !session?.ready;
    for (const gear of gears) {
      gear.disabled = !session?.ready;
      gear.setAttribute('aria-pressed', String(Number(gear.dataset.speed) === session?.speed));
    }
    if (!session) return;
    if (!session.ready) state.textContent = '正在连接底盘，等待速度链就绪…';
    else if (!focused) state.textContent = '窗口失焦 · 已清空按键，点回窗口再按';
    else if (held.size) state.textContent = `按住 ${[...held].join(' + ').toUpperCase()} · 松开即停`;
    else state.textContent = `已启用 · ${session.speed} m/s · ${session.yaw_rate} rad/s`;
  }

  function resetInputs() {
    inputs.clear();
    view.clearInterval(heartbeat);
    heartbeat = null;
    render();
  }

  // 将启停和按键都串行化，避免快速重开时旧请求覆盖新会话。
  function disconnect() {
    if (!session) return;
    session = null;
    resetInputs();
    queue = queue.then(() => apiJson('/api/teleop/stop', { method: 'POST', keepalive: true })).catch(() => {});
  }

  function send(action, key) {
    const current = session;
    if (!current) return;
    queue = queue.then(async () => {
      if (current !== session) return;
      if (action === 'heartbeat' && !inputs.size) return;
      // 网络恢复后不重放已释放的方向。
      if (key && /^[WASDQE]$/.test(key) && ![...inputs.values()].includes(key.toLowerCase())) return;
      const payload = action === 'start' ? { frame: current.frame } : action === 'speed' ? { speed: key } : { key };
      const result = await apiJson(`/api/teleop/${action}`, {
        method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(payload), keepalive: true,
      });
      if (current !== session) return;
      if (!result.allowed || !result.running) throw Error(result.error || result.reason || '控制进程已退出');
      if (action === 'speed') {
        current.speed = result.speed;
        render();
      }
      if (action === 'start') {
        Object.assign(current, result, { ready: true });
        // 启动中已松开的键绝不补发。
        for (const held of new Set(inputs.values())) send('key', held.toUpperCase());
        render();
      }
    }).catch((error) => {
      if (current !== session) return;
      disconnect();
      state.textContent = `遥控中断：${error.message}`;
    });
  }

  function start() {
    if (session || trigger.hidden) return;
    session = { ready: false, frame: reference };
    render();
    send('start');
  }

  function stopMotion() {
    resetInputs();
    if (session?.ready) send('key', ' ');
  }

  function press(source, key) {
    if (!session || inputs.has(source)) return;
    const first = ![...inputs.values()].includes(key);
    inputs.set(source, key);
    if (first && session.ready) send('key', key.toUpperCase());
    if (heartbeat === null) {
      // 在实际控制窗口计时，独立窗口前台时不受调试台后台定时器限频影响。
      heartbeat = view.setInterval(() => {
        if (view.document.hidden || !view.document.hasFocus()) stopMotion();
        else if (session?.ready) send('heartbeat');
      }, 300);
    }
    render();
  }

  function lift(source) {
    const key = inputs.get(source);
    if (!inputs.delete(source)) return;
    if (session?.ready && ![...inputs.values()].includes(key)) send('key', release[key]);
    if (!inputs.size) resetInputs();
    else render();
  }

  function editing(target) {
    return target?.isContentEditable || target?.closest?.('input, textarea, select, dialog[open]');
  }

  function bindWindow(win) {
    const active = () => view === win && !panel.hidden;
    win.addEventListener('keydown', (event) => {
      if (!active() || editing(event.target) || event.ctrlKey || event.altKey || event.metaKey) return;
      if (event.key === 'Escape') return close();
      // 中文输入法可能把 key 报为 Process；优先按物理键位识别。
      const code = event.code || event.key.toLowerCase();
      const digit = /^(?:Digit|Numpad)?([012])$/.exec(code);
      if (digit) {
        event.preventDefault();
        if (!event.repeat && session?.ready) send('speed', Number(digit[1]) || 0.5);
        return;
      }
      const key = arrows[code] || arrows[event.key] || (/^Key[WASDQE]$/.test(code) ? code[3] : event.key).toLowerCase();
      const space = code === 'Space' || event.key === ' ';
      if (!space && !Object.hasOwn(release, key)) return;
      event.preventDefault();
      if (event.repeat) return;
      if (space) stopMotion();
      else press(code, key);
    }, true);
    win.addEventListener('keyup', (event) => {
      if (active()) lift(event.code || event.key.toLowerCase());
    }, true);
    win.addEventListener('blur', () => { if (active()) stopMotion(); });
    win.addEventListener('focus', () => { if (active()) render(); });
    win.document.addEventListener('visibilitychange', () => {
      if (active() && win.document.hidden) stopMotion();
    });
    win.document.addEventListener('focusin', (event) => {
      if (active() && inputs.size && editing(event.target)) stopMotion();
    });
  }

  for (const gear of gears) {
    gear.onclick = () => {
      panel.focus();
      if (session?.ready) send('speed', Number(gear.dataset.speed));
    };
  }
  for (const button of buttons) {
    button.addEventListener('pointerdown', (event) => {
      if (event.button !== 0) return;
      event.preventDefault();
      panel.focus();
      button.setPointerCapture(event.pointerId);
      press(event.pointerId, button.dataset.teleopKey);
    });
    for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
      button.addEventListener(type, (event) => lift(event.pointerId));
    }
  }

  function place(x, y) {
    panel.style.left = `${Math.max(0, Math.min(innerWidth - panel.offsetWidth, x))}px`;
    panel.style.top = `${Math.max(0, Math.min(innerHeight - panel.offsetHeight, y))}px`;
  }
  handle.onpointerdown = (event) => {
    if (view !== window || event.button !== 0 || event.target.closest('button')) return;
    panel.focus();
    drag = { x: event.clientX - panel.offsetLeft, y: event.clientY - panel.offsetTop };
    handle.setPointerCapture(event.pointerId);
  };
  handle.onpointermove = (event) => {
    if (drag) place(event.clientX - drag.x, event.clientY - drag.y);
  };
  handle.onlostpointercapture = () => { drag = null; };
  window.addEventListener('resize', () => {
    if (!panel.hidden && view === window) place(panel.offsetLeft, panel.offsetTop);
  });

  // 移动同一份 DOM，两个窗口不同时接收按键，也不重复启动遥控进程。
  function dock() {
    const child = view;
    view = window;
    document.body.append(panel);
    pop.textContent = '独立窗口 ↗';
    if (!child.closed) child.close();
    if (!panel.hidden) place(panel.style.left ? panel.offsetLeft : innerWidth - panel.offsetWidth - 20, panel.style.top ? panel.offsetTop : 84);
  }
  function detach() {
    // 必须在用户点击的同一事件中打开，不能先 await 后端，否则会被浏览器拦截。
    const child = window.open('', '_blank', 'popup,width=342,height=360,resizable=yes');
    if (!child) return false;
    view = child;
    child.document.title = '仿真建图 · 键盘控制';
    const css = child.document.createElement('link');
    css.rel = 'stylesheet';
    css.href = new URL('ui.css', location.href).href;
    child.document.head.append(css);
    child.document.body.className = 'teleopDetached';
    child.document.body.append(panel);
    pop.textContent = '收回调试台';
    bindWindow(child);
    child.addEventListener('pagehide', () => { if (view === child) close(); }, { once: true });
    return true;
  }

  function focusPanel() {
    monitorFeedback();
    view.focus();
    panel.focus();
    render();
  }
  pop.onclick = () => {
    stopMotion();
    if (view !== window) dock();
    else if (!detach()) {
      state.textContent = '弹窗被拦截，请允许本站弹窗或使用当前浮窗';
      return;
    }
    focusPanel();
  };

  function close() {
    panel.hidden = true;
    stopFeedback();
    stopFeedback = () => {};
    disconnect();
    if (view !== window) dock();
  }
  trigger.onclick = () => {
    if (panel.hidden) truth.textContent = '等待 Gazebo 真值…';
    if (view === window) {
      stopMotion();
      if (!detach()) {
        // 拦截弹窗时保留可拖动的非模态控制，允许稍后重试弹出。
        panel.hidden = false;
        place(innerWidth - panel.offsetWidth - 20, 84);
        pop.textContent = '允许弹窗后重试 ↗';
      }
    }
    panel.hidden = false;
    focusPanel();
    start();
  };
  frame.onclick = () => {
    disconnect();
    reference = reference === 'world' ? 'body' : 'world';
    frame.textContent = reference === 'world' ? '场地 ↑ +X ⇄' : '跟随车头 ⇄';
    for (const label of panel.querySelectorAll('small[data-world]')) {
      label.textContent = label.dataset[reference];
    }
    panel.focus();
    start();
  };
  retry.onclick = start;
  panel.querySelector('#teleopStop').onclick = stopMotion;
  panel.querySelector('#teleopClose').onclick = close;
  bindWindow(window);
  window.addEventListener('pagehide', close);
  return {
    visible: () => !panel.hidden && !view.document.hidden,
    feedback,
    setAllowed(allowed) {
      trigger.hidden = !allowed;
      if (!allowed && !panel.hidden) close();
    },
  };
}
