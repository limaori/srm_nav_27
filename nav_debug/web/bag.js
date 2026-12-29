// Runs in a disposable worker. No ROS transport: timestamps are bag receive times.
function readBag(SQL, bytes, name, mode) {
  const db = new SQL.Database(bytes);
  const d = { name, mode, events: [], topics: [], format: 'ROS 2 · SQLite3', skipped: 0 };
  const paths = {
    plan: 'plan',
    plan_smoothed: 'smooth',
    'FollowPath/minco_trajectory': 'local',
    'FollowPath/mpc_prediction': 'prediction',
    'FollowPath/planning_input_path': 'input',
    local_plan: 'alternate',
  };
  const velocities = {
    cmd_vel_nav_fake: 'fake',
    cmd_vel_nav_body: 'body',
    cmd_vel_controller: 'controller',
    cmd_vel_chassis: 'chassis',
    cmd_vel_sim: 'sim',
    chassis_speed: 'feedback',
  };
  const diagnostics = {
    'FollowPath/diagnostics': 'mpc',
    'planning/diagnostics': 'planner',
    'fake_vel_transform/diagnostics': 'transform',
    'zlio_bridge/events': 'bridge',
  };
  const routes = {
    ...paths,
    ...velocities,
    ...diagnostics,
    'avoidance/status': 'avoidance',
    'passage/state': 'passage',
    'planning/minco_trajectory': 'trajectory',
    'backend_node/localization_state': 'loc',
    'backend_node/localization_pose': 'backendPose',
    'zlio_bridge/matches': 'matches',
    odometry: 'odom',
    chassis_odometry_gt: 'truth',
    lidar_odometry: 'lidar',
    'zlio/odometry': 'rawPose',
    aft_mapped_to_init: 'rawPose',
    'zlio/frame': 'frontFrame',
    'livox/imu': 'imu',
    'livox/lidar': 'raw',
    registered_scan: 'registered',
    sensor_scan: 'scan',
    terrain_map: 'terrain',
    terrain_map_ext: 'extended',
    tf: 'tf',
    tf_static: 'static',
    map: 'grid',
    'local_costmap/costmap': 'costmap',
    'global_costmap/costmap': 'globalGrid',
    'navigate_to_pose/_action/status': 'nav',
    'navigate_through_poses/_action/status': 'through',
    gimbal_joint_angle: 'joint',
    chassis_to_gimbal_yaw_deg: 'offset',
  };
  let t = 0,
    totalPoints = 0,
    gridBytes = 0,
    samples = 0;
  function add(key, ...values) {
    if (++samples > 350000) throw Error('采样量超过导入上限，请截取较短片段');
    (d[key] ??= []).push([t, ...values]);
  }
  const decoder = new TextDecoder();
  // CDR alignment is relative to the end of the four-byte encapsulation.
  function decode(data, key, type) {
    if (data[0] !== 0 || data[1] !== 1) throw Error('仅支持小端 CDR');
    const v = new DataView(data.buffer, data.byteOffset + 4, data.byteLength - 4);
    let p = 0;
    function take(n, align = 1) {
      p = Math.ceil(p / align) * align;
      const at = p;
      p += n;
      if (p > v.byteLength) throw Error('截断的 CDR');
      return at;
    }
    const u = () => v.getUint32(take(4, 4), true),
      b = () => v.getUint8(take(1));
    const f = () => v.getFloat32(take(4, 4), true),
      num = () => v.getFloat64(take(8, 8), true);
    const text = () => {
      const n = u(),
        i = take(n);
      return decoder.decode(data.subarray(i + 4, i + 3 + n));
    };
    const header = () => {
      take(8, 4);
      return text().replace(/^\//, '');
    };
    const pose = (frame) => {
      const x = num(),
        y = num(),
        z = num();
      const a = num(),
        b = num(),
        c = num(),
        w = num();
      const yaw = Math.atan2(2 * (w * c + a * b), 1 - 2 * (b * b + c * c));
      // Preserve existing 2D path/grid layout. Pose streams: [ms,x,y,yaw,frame,quaternion,z].
      return frame === undefined ? [x, y, yaw] : [x, y, yaw, frame, [a, b, c, w], z];
    };
    const twist = () => {
      const x = num(),
        y = num();
      take(24, 8);
      return [x, y, num()];
    };
    const count = () => {
      const n = u();
      if (n > 100000) throw Error('序列过长');
      return n;
    };
    const series = (n, fn) => Array.from({ length: n }, fn);
    if (type === 'nav_msgs/msg/Path' || type === 'srm27_minco_interfaces/msg/MincoTrajectory') {
      const frame = header();
      let pts;
      if (key === 'trajectory') {
        take(24, 8);
        b();
        num();
        text();
        take(count() * 8, 8);
        const xs = series(count(), num),
          ys = series(count(), num);
        if (xs.length !== ys.length) throw Error('轨迹数组长度不一致');
        pts = xs.map((x, i) => [x, ys[i]]);
      } else
        pts = series(count(), () => {
          header();
          return pose().slice(0, 2);
        });
      totalPoints += pts.length;
      add(key, pts, frame);
    } else if (key === 'avoidance') {
      const status = JSON.parse(text());
      if (!['legacy', 'shadow', 'predictive'].includes(status?.mode) || typeof status.reason !== 'string')
        throw Error('无效避障诊断');
      add(key, status);
    } else if (key === 'passage') {
      take(8, 4); // builtin_interfaces/Time，没有 frame_id
      add(key, {
        phase: b(), lane_index: v.getInt32(take(4, 4), true), direction: v.getInt8(take(1)),
        target_yaw: num(), distance_to_entry: num(), committed: !!b(), under_beam: !!b(),
        lower_gimbal_requested: !!b(), chassis_ready: !!b(), blocked_lane: u(),
      });
    } else if (type === 'tf2_msgs/msg/TFMessage') {
      for (let n = count(); n--; ) {
        const parent = header(),
          child = text().replace(/^\//, ''),
          a = pose(parent);
        if (parent === 'map' && child === 'odom') add(key === 'static' ? 'fixed' : 'correction', ...a);
        if (parent === 'odom' && child === 'gimbal_yaw') add('tfPose', ...a);
      }
    } else if (key === 'backendPose') {
      add(key, ...pose(header()));
    } else if (type === 'nav_msgs/msg/Odometry') {
      const frame = header();
      text();
      const a = pose(frame);
      take(288, 8);
      const vel = twist();
      add(key, ...a);
      add(key + 'Vel', ...vel);
    } else if (type === 'geometry_msgs/msg/Twist' || type === 'geometry_msgs/msg/TwistStamped') {
      if (type.endsWith('Stamped')) header();
      add(key, ...twist());
    } else if (type === 'diagnostic_msgs/msg/DiagnosticArray') {
      header();
      for (let n = count(); n--; ) {
        const level = b(),
          label = text(),
          msg = text();
        text();
        const kv = { level, label, msg };
        for (let j = count(); j--; ) {
          const k = text(),
            s = text();
          if (/^[A-Za-z][\w.]{0,80}$/.test(k)) kv[k] = s.slice(0, 256);
        }
        add(key, kv);
        if (level >= 1 || key === 'bridge') d.events.push([t, label, msg, level > 1 ? 'bad' : 'warn']);
      }
    } else if (key === 'loc') {
      const rec = Object.fromEntries(
        text()
          .split(';')
          .map((s) => {
            const i = s.indexOf('=');
            return [s.slice(0, i), s.slice(i + 1)];
          }),
      );
      add(
        'loc',
        rec.status,
        rec.pose_trusted,
        rec.epoch,
        rec.reason,
        rec.tf_frozen,
        rec.generation,
        rec.pose_revision,
        rec.estimator_failure_count,
      );
    } else if (type === 'nav_msgs/msg/OccupancyGrid') {
      const frame = header();
      take(8, 4);
      const res = f(),
        w = u(),
        h = u(),
        a = pose(),
        size = u();
      if (!w || !h || size !== w * h || size > 4000000 || !Number.isFinite(res) || res <= 0)
        throw Error('栅格尺寸不支持');
      // 即使像素预算耗尽，滚动窗口的位置仍可回放。
      if (key === 'costmap') add('localBounds', { frame, res, w, h, a });
      if (gridBytes + size > 12000000) {
        d.gridLimit = true;
        return;
      }
      const start = take(size) + 4;
      gridBytes += size;
      add(key, { frame, res, w, h, a, values: data.slice(start, start + size) });
    } else if (type === 'sensor_msgs/msg/PointCloud2') {
      header();
      add(key, u() * u());
    } else if (key === 'imu') {
      header();
      take(15 * 8, 8);
      const z = num();
      add('imu', z);
    } else if (key === 'matches') add(key, u());
    else if (key === 'frontFrame') {
      take(24, 8);
      take(8, 4);
      header();
      text();
      take(85 * 8, 8);
      header();
      const points = u() * u();
      for (let n = count(); n--; ) {
        text();
        u();
        b();
        u();
      }
      b();
      u();
      u();
      take(u());
      b();
      add('matches', u(), b());
      add('frameCloud', points);
    } else if (key === 'joint' || key === 'offset') add(key, f());
    else if (type === 'action_msgs/msg/GoalStatusArray') {
      let newest = -1,
        state;
      for (let n = count(); n--; ) {
        take(16);
        const stamp = u() + u() / 1e9,
          code = b();
        if (stamp >= newest) {
          newest = stamp;
          state = code;
        }
      }
      if (state !== undefined) add(key, state);
    }
  }
  try {
    db.run('PRAGMA query_only=ON');
    const topics = db.exec('SELECT id,name,type FROM topics')[0]?.values || [];
    const selected = new Map(),
      suffixes = Object.keys(routes).sort((a, b) => b.length - a.length);
    const spaces = new Set();
    // Topic suffixes are not enough: a remapped topic can have an unrelated type.
    const types = {
      ...Object.fromEntries(Object.keys(paths).map((k) => [k, 'nav_msgs/msg/Path'])),
      ...Object.fromEntries(
        Object.keys(velocities).map((k) => [
          k,
          ['geometry_msgs/msg/Twist', 'geometry_msgs/msg/TwistStamped'],
        ]),
      ),
      ...Object.fromEntries(
        Object.keys(diagnostics).map((k) => [k, 'diagnostic_msgs/msg/DiagnosticArray']),
      ),
      'planning/minco_trajectory': 'srm27_minco_interfaces/msg/MincoTrajectory',
      'avoidance/status': 'std_msgs/msg/String',
      'passage/state': 'srm27_minco_interfaces/msg/PassageState',
      'backend_node/localization_state': 'std_msgs/msg/String',
      'backend_node/localization_pose': 'geometry_msgs/msg/PoseWithCovarianceStamped',
      'zlio_bridge/matches': 'std_msgs/msg/UInt32',
      'zlio/frame': 'localization_interfaces/msg/FrontendFrame',
      'livox/imu': 'sensor_msgs/msg/Imu',
      gimbal_joint_angle: 'std_msgs/msg/Float32',
      chassis_to_gimbal_yaw_deg: 'std_msgs/msg/Float32',
      ...Object.fromEntries(
        ['odometry', 'chassis_odometry_gt', 'lidar_odometry', 'zlio/odometry', 'aft_mapped_to_init'].map(
          (k) => [k, 'nav_msgs/msg/Odometry'],
        ),
      ),
      ...Object.fromEntries(['tf', 'tf_static'].map((k) => [k, 'tf2_msgs/msg/TFMessage'])),
      ...Object.fromEntries(
        ['livox/lidar', 'registered_scan', 'sensor_scan', 'terrain_map', 'terrain_map_ext'].map((k) => [
          k,
          'sensor_msgs/msg/PointCloud2',
        ]),
      ),
      ...Object.fromEntries(
        ['map', 'local_costmap/costmap', 'global_costmap/costmap'].map((k) => [
          k,
          'nav_msgs/msg/OccupancyGrid',
        ]),
      ),
      ...Object.fromEntries(
        ['navigate_to_pose/_action/status', 'navigate_through_poses/_action/status'].map((k) => [
          k,
          'action_msgs/msg/GoalStatusArray',
        ]),
      ),
    };
    for (const [id, n, type] of topics) {
      const suffix = suffixes.find((s) => n === s || n.endsWith('/' + s));
      if (!suffix || ![types[suffix]].flat().includes(type)) continue;
      if (
        ['map', 'odometry', 'plan', 'tf', 'tf_static'].includes(suffix) &&
        n.split('/').filter(Boolean).length > 2
      )
        continue;
      if (['odometry', 'plan', 'FollowPath/diagnostics', 'passage/state', 'avoidance/status'].includes(suffix))
        spaces.add(n.slice(0, -suffix.length));
      selected.set(id, [routes[suffix], type]);
    }
    if (spaces.size > 1) throw Error('检测到多台机器人，请先按命名空间拆包');
    if (!selected.size) throw Error('没有支持的导航话题');
    const bounds = db.exec('SELECT min(timestamp),max(timestamp) FROM messages')[0].values[0];
    d.end = Math.max(1, Math.round((bounds[1] - bounds[0]) / 1e6));
    const counts = new Map(db.exec('SELECT topic_id,count(*) FROM messages GROUP BY topic_id')[0]?.values);
    d.topics = topics.map(([id, n, type]) => [n, type, counts.get(id) || 0]);
    const ids = Array.from(selected.keys()).filter(Number.isSafeInteger);
    const stmt = db.prepare(
      `SELECT timestamp,topic_id,data FROM messages WHERE topic_id IN (${ids.join(',')}) ORDER BY timestamp,id`,
    );
    try {
      while (stmt.step()) {
        const [stamp, id, raw] = stmt.get();
        t = Math.round((stamp - bounds[0]) / 1e6);
        if (totalPoints > 600000 || samples > 350000) throw Error('样本过多，请截取较短片段');
        try {
          decode(raw, ...selected.get(id));
        } catch (e) {
          d.skipped++;
          if (d.skipped === 1) d.firstError = e.message;
        }
      }
    } finally {
      stmt.free();
    }
  } finally {
    db.close();
  }
  if (!samples) throw Error('未解析到可回放的 CDR 消息');
  return d;
}
