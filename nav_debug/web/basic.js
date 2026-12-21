(() => {
  const $ = id => document.getElementById(id);
  const dialog = $('basicDialog'), confirm = $('basicConfirm');
  const button = name => dialog.querySelector('[data-basic="' + name + '"]');
  let timer, polling = false, revision = 0;
  function render(s) {
    const drive = s.mode === 'drive', radar = s.mode === 'lidar';
    button('lidar').disabled = !!s.mode;
    button('feedback').disabled = !!s.mode;
    confirm.disabled = !!s.mode && !drive;
    button('drive').disabled = !!s.mode || !confirm.checked;
    button('stop').disabled = !drive;
    for (const dir of ['forward', 'left', 'right', 'back'])
      button(dir).disabled = !(drive && confirm.checked && s.ready);
    $('basicRadar').textContent = radar ?
      '非空点云 ' + (s.cloud || 0) + ' Hz　·　IMU ' + (s.imu || 0) + ' Hz' :
      '启动驱动后，统计最近一秒的非空点云和 IMU 消息。';
    const rx = s.mode === 'feedback';
    const rate = s.feedback?.gimbal_yaw_rate_imu;
    $('basicSpeed').textContent = rx && s.speed ?
      s.speed + ' Hz · vx / vy (m/s) · wz (rad/s)　' + s.velocity.map(n => n.toFixed(2)).join(' / ') +
      '　底盘相对云台 ' + s.feedback.chassis_to_gimbal_yaw_deg.toFixed(1) + '°' +
      (rate == null ? '' : '　云台角速度 ' + rate.toFixed(2) + ' rad/s') :
      '只接收 0x0010，不发送任何指令。';
    $('basicResult').textContent = s.error || (radar ?
      (s.cloud && s.imu ? '雷达连通' : '等待点云和 IMU，请检查供电与网口 IP') :
      rx ? (s.speed ? '正在接收回传' : '等待有效 0x0010 帧') :
      drive ? (s.moving ? '正在点动' : s.ready ? '串口已打开，可点动' : '等待串口打开或点动间隔结束') :
      '请先停止导航和其他驱动，一次测试一项');
  }
  async function send(action) {
    if (action === 'status' && polling) return;
    const id = ++revision;
    if (action === 'status') polling = true;
    try {
      const response = await fetch('/api/basic', {
        method: 'POST', headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({action, confirmed: confirm.checked}), keepalive: action === 'close'
      });
      const state = await response.json();
      if (id === revision) render(state);
    } catch {
      if (id === revision) render({error: '调试服务失联，请确认车辆已停稳'});
    } finally {
      if (action === 'status') polling = false;
    }
  }
  $('openBasic').onclick = () => {
    confirm.checked = false;
    render({});
    dialog.showModal();
    send('status');
    timer = setInterval(() => send('status'), 250);
  };
  dialog.querySelectorAll('[data-basic]').forEach(b => {
    b.onclick = () => {
      if (b.dataset.basic === 'close') confirm.checked = false;
      send(b.dataset.basic);
    };
    b.onkeydown = e => { if (e.repeat) e.preventDefault(); };
  });
  confirm.onchange = () => send(confirm.checked ? 'status' : 'stop');
  dialog.onclose = () => { clearInterval(timer); send('close'); };
  window.addEventListener('pagehide', () => { if (dialog.open) dialog.close(); });
  document.addEventListener('visibilitychange', () => {
    if (document.hidden && dialog.open) dialog.close();
  });
})();
