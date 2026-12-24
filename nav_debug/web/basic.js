(() => {
  const $ = id => document.getElementById(id);
  const dialog = $('basicDialog'), confirm = $('basicConfirm');
  const button = name => dialog.querySelector('[data-basic="' + name + '"]');
  let timer, polling = false, revision = 0;
  function render(s) {
    const drive = s.mode === 'drive', passage = s.mode === 'passage', radar = s.mode === 'lidar';
    button('lidar').disabled = !!s.mode;
    button('feedback').disabled = !!s.mode;
    confirm.disabled = !!s.mode && !drive && !passage;
    button('drive').disabled = !!s.mode || !confirm.checked;
    button('passage').disabled = !!s.mode || !confirm.checked;
    button('stop').disabled = !drive;
    button('passage_enable').disabled = !(passage && confirm.checked && s.ready && !s.passage?.enabled);
    button('passage_disable').disabled = !(passage && confirm.checked && s.passage?.enabled);
    for (const dir of ['forward', 'left', 'right', 'back'])
      button(dir).disabled = !((drive || passage) && confirm.checked && s.ready &&
        (!passage || (s.passage?.enabled && s.passage?.ready)));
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
      passage ? (s.ready ? '协议已连接，请进入过洞姿态' : '等待串口打开或过洞回传') :
      '请先停止导航和其他驱动，一次测试一项');
    const safetyLabel = confirm.parentElement;
    if (safetyLabel) safetyLabel.lastChild.textContent = passage ?
      ' 已确认过洞测试区域空旷、云台周边清空，物理急停可用' :
      ' 已架空车轮、云台周边清空，物理急停可用';
    const p = s.passage || {};
    $('basicPassage').textContent = passage ?
      (p.protocol_ok ?
        `0x0010 回传 ${p.speed_hz || 0} Hz · ${p.enabled ?
          (p.ready ? '过洞姿态就绪，可验证速度方向' :
            `姿态控制中 · 对齐 ${p.aligned ? '完成' : '等待'} · 云台折叠 ${p.gimbal_lowered ? '完成' : '等待'}`) :
          '协议已连通，请点击“进入过洞姿态”'}` :
        '等待有效 0x0010 回传，检查串口和下位机过洞协议') :
      '启动后先验证 0x0010 速度回传，再进入过洞姿态。';
    if (passage) {
      if (s.error) $('basicResult').textContent = s.error;
      else if (!p.protocol_ok) $('basicResult').textContent = '等待过洞协议回传';
      else if (!p.enabled) $('basicResult').textContent = '协议已连通，请进入过洞姿态';
      else if (!p.ready) $('basicResult').textContent =
        `等待过洞姿态就绪 · 航向 ${p.aligned ? '到位' : '未到位'} · 云台 ${p.gimbal_lowered ? '已折叠' : '未折叠'}`;
      else if (p.direction && p.direction_ok === true) $('basicResult').textContent =
        `方向验证通过 · ${p.direction} · vx / vy ${s.velocity.slice(0, 2).map(n => n.toFixed(2)).join(' / ')} m/s`;
      else if (p.direction && p.direction_ok === false) $('basicResult').textContent =
        `方向验证失败 · ${p.direction} · vx / vy ${s.velocity.slice(0, 2).map(n => n.toFixed(2)).join(' / ')} m/s`;
      else $('basicResult').textContent = '过洞姿态已就绪，请按方向键做低速点动验证';
    }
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
