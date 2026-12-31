#!/usr/bin/env python3
"""Live ROS 2 telemetry collector for the SRM27 navigation debug dashboard.

The debug HTTP server starts this helper on demand inside the sourced ROS workspace.
It subscribes to the navigation stack's public topics and periodically writes:
  .nav_debug/live.json      rolling live data used by the dashboard's 实时 view
  .nav_debug/live-map.json  latest OccupancyGrid (values packed as base64)
"""
from __future__ import annotations
import array, base64, copy, csv, hashlib, importlib, json, math, os, re, sys, time
from pathlib import Path

import zlib

import rclpy
from rclpy.qos_event import SubscriptionEventCallbacks
from rclpy.serialization import deserialize_message
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy, qos_profile_sensor_data
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import parameter_value_to_python

from nav_debug_clearance import PARAMETERS, estimate_gap
from nav_debug_resources import ProcessSampler, parse_session

ROOT = Path(__file__).resolve().parents[1]
LIVE_DIR = ROOT / ".nav_debug"
LIVE_JSON = LIVE_DIR / "live.json"
LAUNCH_SESSION = LIVE_DIR / "launch-session.json"
LIVE_MAP = LIVE_DIR / "live-map.json"
RECORD_DIR = LIVE_DIR / "recordings"
RECORD_PENDING = RECORD_DIR / "pending"
RECORD_CONTROL = LIVE_DIR / "record-control.json"
RECORD_STATUS = LIVE_DIR / "record-status.json"
MAX_RECORD_ROWS = 350000
MAX_RECORD_PATH_POINTS = 600000
MAX_RECORD_GRID_BYTES = 12000000
COSTMAP_RECORD_INTERVAL = 1.0
# 长程 UL 往返时给后半程留出空间，保持原有内存上限和实时显示频率。
LONG_RECORD_COSTMAP_INTERVAL = 6.0
LONG_RECORD_LOCAL_PATH_MS = 100
IDLE_RESET_S = 5.0
ACTIVE_WINDOW_S = 3.0

TWIST_TYPES = {"geometry_msgs/msg/Twist", "geometry_msgs/msg/TwistStamped"}
ROUTES = {
    "avoidance/status": ("avoidance", {"std_msgs/msg/String"}, "avoidance", "reliable"),
    "passage/state": ("passage", {"srm27_minco_interfaces/msg/PassageState"}, "passage", "reliable"),
    "decision/status": ("decision", {"std_msgs/msg/String"}, "decision", "reliable"),
    "decision/tree": ("decisionTree", {"std_msgs/msg/String"}, "decision", "latched"),
    "srm/sefdefined": ("robotIdentity", {"rm_decision_interfaces/msg/Sefdefined"}, "referee", "sensor"),
    "decision_sim/identity": ("simIdentity", {"rm_decision_interfaces/msg/Sefdefined"}, "referee", "sensor"),
    "FollowPath/minco_trajectory": ("local", {"nav_msgs/msg/Path"}, "path", "reliable"),
    "FollowPath/planning_input_path": ("input", {"nav_msgs/msg/Path"}, "path", "reliable"),
    "FollowPath/mpc_prediction": ("prediction", {"nav_msgs/msg/Path"}, "path", "reliable"),
    "planning/minco_trajectory": ("trajectory", {"srm27_minco_interfaces/msg/MincoTrajectory"}, "minco", "reliable"),
    "plan_smoothed": ("smooth", {"nav_msgs/msg/Path"}, "path", "reliable"),
    "plan": ("plan", {"nav_msgs/msg/Path"}, "path", "reliable"),
    "cmd_vel_nav_fake": ("fake", TWIST_TYPES, "twist", "sensor"),
    "cmd_vel_nav_body": ("body", TWIST_TYPES, "twist", "sensor"),
    "cmd_vel_controller": ("controller", TWIST_TYPES, "twist", "sensor"),
    "cmd_vel_chassis": ("chassis", TWIST_TYPES, "twist", "sensor"),
    "cmd_vel_sim": ("sim", TWIST_TYPES, "twist", "sensor"),
    "rotation_cmd": ("rotation", TWIST_TYPES, "twist", "sensor"),
    "cmd_gimbal_vel": ("gimbalCommand", {"std_msgs/msg/Float64"}, "float", "sensor"),
    "joint_states": ("gimbalJoints", {"sensor_msgs/msg/JointState"}, "joint_state", "sensor"),
    "chassis_speed": ("feedback", TWIST_TYPES, "twist", "sensor"),
    "FollowPath/diagnostics": ("mpc", {"diagnostic_msgs/msg/DiagnosticArray"}, "diagnostics", "reliable"),
    "planning/diagnostics": ("planner", {"diagnostic_msgs/msg/DiagnosticArray"}, "diagnostics", "reliable"),
    "fake_vel_transform/diagnostics": ("transform", {"diagnostic_msgs/msg/DiagnosticArray"}, "diagnostics", "reliable"),
    "zlio_bridge/events": ("bridge", {"diagnostic_msgs/msg/DiagnosticArray"}, "diagnostics", "reliable"),
    "odometry": ("odom", {"nav_msgs/msg/Odometry"}, "odometry", "sensor"),
    "chassis_odometry_gt": ("truth", {"nav_msgs/msg/Odometry"}, "odometry", "sensor"),
    "lidar_odometry": ("lidar", {"nav_msgs/msg/Odometry"}, "odometry", "sensor"),
    "backend_node/localization_state": ("loc", {"std_msgs/msg/String"}, "loc", "reliable"),
    "zlio_bridge/sim_disturbance": ("disturbance", {"std_msgs/msg/String"}, "disturbance", "reliable"),
    "zlio_bridge/matches": ("matches", {"std_msgs/msg/UInt32"}, "u32", "sensor"),
    "navigate_to_pose/_action/status": ("nav", {"action_msgs/msg/GoalStatusArray"}, "nav", "reliable"),
    "navigate_through_poses/_action/status": ("nav", {"action_msgs/msg/GoalStatusArray"}, "nav", "reliable"),
    "map": ("grid", {"nav_msgs/msg/OccupancyGrid"}, "map", "map"),
    "local_costmap/costmap": ("costmap", {"nav_msgs/msg/OccupancyGrid"}, "costmap", "costmap"),
    "global_costmap/costmap": ("globalGrid", {"nav_msgs/msg/OccupancyGrid"}, "costmap", "costmap"),
    "livox/imu": ("imu", {"sensor_msgs/msg/Imu"}, "imu", "sensor"),
    "gimbal_joint_angle": ("joint", {"std_msgs/msg/Float32"}, "float", "sensor"),
    "tf_static": ("tf_static", {"tf2_msgs/msg/TFMessage"}, "tf", "tf_static"),
    "tf": ("tf", {"tf2_msgs/msg/TFMessage"}, "tf", "reliable"),
    "chassis_to_gimbal_yaw_deg": ("offset", {"std_msgs/msg/Float32"}, "float", "sensor"),
}
for prefix in ("referee", "decision_sim"):
    for suffix, msg_type in (("robot_status", "RobotStatus"), ("game_status", "GameStatus"),
                             ("rfid_status", "RfidStatus"), ("event_data", "EventData"),
                             ("projectile_allowance", "ProjectileAllowance")):
        ROUTES[prefix + "/" + suffix] = (
            ("sim" if prefix == "decision_sim" else "ref") + msg_type,
            {"rm_decision_interfaces/msg/" + msg_type}, "referee", "sensor")
SUFFIXES = sorted(ROUTES, key=len, reverse=True)
LIMITS = {"decisionTree": 1, "decision": 12, **{key: 3 for key, _, kind, _ in ROUTES.values() if kind == "referee"},
          "odom": 1200, "odomVel": 300, "truth": 300, "truthVel": 300,
          "resources": 120, "processes": 12, "lidar": 200, "mpc": 100, "planner": 100, "avoidance": 200,
          "transform": 100, "bridge": 100, "loc": 100, "nav": 100, "matches": 100,
          "terrain": 50, "registered": 50, "imu": 100, "joint": 100, "offset": 100,
          "fake": 200, "body": 200, "controller": 200, "chassis": 200, "sim": 200, "feedback": 200,
          "rotation": 200, "gimbalCommand": 200, "gimbalRate": 200,
          "correction": 100, "disturbance": 2}
ACTIONS = ["未知", "已接收", "执行中", "取消中", "成功", "已取消", "中止"]
PASSAGE_PHASES = ("空闲", "预瞄", "对齐", "穿越", "退回", "受阻")
KV_KEY = re.compile(r"^[A-Za-z][\w.]{0,80}$")
TYPE_CACHE = {}


def norm_type(value):
    parts = str(value).split("/")
    if len(parts) == 3:
        return str(value)
    if len(parts) == 2:
        return f"{parts[0]}/msg/{parts[1]}"
    return str(value)


def message_class(type_name):
    type_name = norm_type(type_name)
    if type_name not in TYPE_CACHE:
        parts = type_name.split("/")
        module = importlib.import_module(f"{parts[0]}.msg")
        TYPE_CACHE[type_name] = getattr(module, parts[-1])
    return TYPE_CACHE[type_name]


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def cpu_temperature(sysfs=Path('/sys')):
    """Hottest CPU package in °C. Ignore unrelated board, radio, GPU and disk sensors."""
    def read(path):
        try:
            return path.read_text(encoding='ascii').strip().lower()
        except (OSError, UnicodeError):
            return ''

    def temperature(path):
        try:
            value = int(read(path)) / 1000.
        except ValueError:
            return None
        return value if -40. <= value <= 150. else None

    packages, cores, controls = [], [], []
    for chip in (sysfs / 'class/hwmon').glob('hwmon*'):
        driver = read(chip / 'name')
        if driver not in ('coretemp', 'k10temp', 'zenpower'):
            continue
        for sensor in chip.glob('temp[0-9]*_input'):
            label = read(sensor.with_name(sensor.name.replace('_input', '_label')))
            if label.startswith('package id ') or label == 'tdie':
                group = packages
            elif label.startswith(('core ', 'tccd')):
                group = cores
            elif label == 'tctl':
                group = controls
            else:
                continue
            value = temperature(sensor)
            if value is not None:
                group.append(value)
    if packages:
        return max(packages)
    for zone in (sysfs / 'class/thermal').glob('thermal_zone*'):
        if read(zone / 'type') in ('x86_pkg_temp', 'cpu-thermal', 'cpu_thermal', 'cpu-thermal-zone'):
            value = temperature(zone / 'temp')
            if value is not None:
                packages.append(value)
    return max(packages or cores or controls, default=None)


def simulation_rate(truth, now_ms):
    """Estimate Gazebo seconds per wall second over the latest continuous 3 s."""
    if not truth or not 0 <= now_ms - truth[-1][0] <= 750:
        return None
    end = truth[-1][0]
    start = end
    oldest = newest = None
    for row in reversed(truth):
        if end - row[0] > 3000 or not 0 <= start - row[0] <= 750:
            break
        if len(row) <= 7 or not isinstance(row[7], (int, float)) or not math.isfinite(row[7]):
            break
        if oldest is not None and row[7] > oldest:
            break  # Clock jumped back. Never compare different simulation epochs.
        if newest is None:
            newest = row[7]
        start, oldest = row[0], row[7]
    if end - start < 1000:
        return None
    return (newest - oldest) * 1000. / (end - start)


def host_usage(previous):
    # /proc/stat 的 guest 已计入 user/nice。首帧没有时间差，不能当成 0%。
    with open('/proc/stat') as f:
        ticks = list(map(int, f.readline().split()[1:9]))
    total, idle = sum(ticks), sum(ticks[3:5])
    cpu = None
    if previous and total > previous[0]:
        cpu = max(0, min(100, 100 * (1 - (idle - previous[1]) / (total - previous[0]))))
    with open('/proc/meminfo') as f:
        mem = {line.split(':')[0]: int(line.split()[1]) for line in f if line.startswith(('MemTotal:', 'MemAvailable:'))}
    return (total, idle), [cpu, 100 * (1 - mem['MemAvailable'] / mem['MemTotal']),
                           (mem['MemTotal'] - mem['MemAvailable']) / 1048576, mem['MemTotal'] / 1048576,
                           cpu_temperature()]


class LiveRow(list):
    """Append-only live sample. Cache its wire representation until it rolls off."""
    __slots__ = ('encoded',)

    def as_json(self):
        if not hasattr(self, 'encoded'):
            self.encoded = json.dumps(self, ensure_ascii=False, separators=(',', ':'))
        return self.encoded


def encode_live(payload, samples, *, frame=False):
    """Keep a valid, flat JSON snapshot. A newline separates the rolling arrays."""
    header = {k: v for k, v in payload.items() if k not in samples}
    body = ','.join(json.dumps(key) + ':[' + ','.join(r.as_json() for r in rows) + ']'
                    for key, rows in samples.items())
    if frame and body:
        # Detect damage before the HTTP reader forwards this immutable part.
        header['_window_crc32'] = zlib.crc32(body.encode())
    meta = json.dumps(header, ensure_ascii=False, separators=(',', ':'))
    if not body:
        return meta
    return meta[:-1] + (',\n' if header else '') + body + '}'


def write_json_atomic(path, payload):
    write_text_atomic(path, json.dumps(payload, ensure_ascii=False, separators=(",", ":")))


def write_text_atomic(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, path)


def obstacle_replay(directory, truth, generation, *, flush_timeout=0.):
    """Join five simulator logs to recorded ground-truth stamps, offline only."""
    clocks = [(r[0], r[7]) for r in truth if len(r) > 7 and math.isfinite(r[7])]
    if len(clocks) < 2 or any(b[1] < a[1] for a, b in zip(clocks, clocks[1:])):
        raise ValueError("缺少连续仿真时钟")
    frames = [[ms, []] for ms, _ in clocks]
    events = []
    deadline = time.monotonic() + flush_timeout
    lag = 0.

    def complete_lines(source):
        # RandomObstacleSystem flushes every 25 rows (0.5 sim seconds).
        # Share one short wait across all five files. A partial final row
        # can be completed during that wait, but never fabricate a contact bit.
        pending = ""
        while True:
            pending += source.readline()
            if pending.endswith("\n"):
                yield pending
                pending = ""
            elif previous >= clocks[-1][1] - .02 or time.monotonic() >= deadline:
                return
            else:
                time.sleep(.025)

    for number in range(1, 6):
        path = directory / f"random_obstacle_legacy_{number}.csv"
        stat = path.stat()
        if stat.st_mtime < generation or stat.st_size > 8_000_000:
            raise ValueError("障碍车记录过期或过大")
        # Never use an older launch, bridge a clock reset or count a truncated
        # final line from a still-running simulator as a no-contact sample.
        previous = last_hit = -math.inf
        index = 0
        with path.open() as source:
            for row in csv.DictReader(complete_lines(source)):
                stamp, x, y = (float(row[key]) for key in ("t", "x", "y"))
                if (not all(map(math.isfinite, (stamp, x, y))) or stamp <= previous
                        or row["ego_contact"] not in ("0", "1")):
                    raise ValueError("障碍车记录无效")
                previous = stamp
                if stamp < clocks[0][1] - .05:
                    continue
                while index + 1 < len(clocks) and stamp > (clocks[index][1] + clocks[index + 1][1]) / 2:
                    index += 1
                ms, sim = clocks[index]
                if stamp > clocks[-1][1] + .01:
                    break
                if abs(sim - stamp) > .15:
                    continue
                cars = frames[index][1]
                hit = row["ego_contact"] == "1" and clocks[0][1] <= stamp <= clocks[-1][1]
                # Preserve even a single 50 Hz contact between 20 Hz poses.
                car = [number, round(x, 3), round(y, 3), hit]
                if cars and cars[-1][0] == number:
                    if not cars[-1][3]:
                        cars[-1] = car
                else:
                    cars.append(car)
                if hit:
                    if stamp - last_hit > .25:
                        events.append([ms, "动态车接触", f"{number} 号车 · 仿真 {stamp:.3f} s", "bad"])
                    last_hit = stamp
        lag = max(lag, clocks[-1][1] - previous)
        if lag > 1.:
            raise ValueError("障碍车记录未覆盖录制末尾")
    if not any(len(cars) == 5 for _, cars in frames):
        raise ValueError("缺少五车同步数据")
    if lag > .025:
        events.append([clocks[-1][0], "动态车回放截断", f"末尾 {lag:.2f} s 五车记录不全", "warn"])
    return frames, events


class Recording:
    """把实时采集器已经解码的同一套数据写成调试台可回放的包。"""

    def __init__(self, rid, title, started_at):
        self.id = rid
        self.title = title
        self.started_at = started_at
        self.t0 = time.monotonic()
        self.obstacle_generation = None
        self.launch = {}
        self.samples = {}
        self.paths = {}
        self.events = []
        self.grids = []
        self.grid_samples = {}
        self.rows = 0
        self.path_rows = 0
        self.path_points = 0
        self.grid_bytes = 0
        self.truncated = False
        self.end = 0

    def now_ms(self):
        return max(0, int((time.monotonic() - self.t0) * 1000.0))

    def _take_row(self, at=None):
        if self.rows >= MAX_RECORD_ROWS:
            self.truncated = True
            return None
        self.rows += 1
        self.end = max(self.end, self.now_ms() if at is None else at)
        return self.now_ms() if at is None else at

    def seed(self, samples, paths, map_payload, costmaps=None, *, cursor_ms=None):
        # 录制开始时先保留当前画面上下文，避免回放开头没有地图/路径/位姿。
        for key, rows in samples.items():
            if not rows:
                continue
            # 过洞接管状态只在 600 ms 内有效，不能把上一程的陈旧帧重置成首帧。
            if key in ("passage", "avoidance") and cursor_ms is not None and cursor_ms - rows[-1][0] > 600:
                continue
            row = copy.deepcopy(list(rows[-1]))
            row[0] = 0
            at = self._take_row(0)
            if at is None:
                break
            self.samples.setdefault(key, []).append(row)
        for key, row in paths.items():
            if not row:
                continue
            points = copy.deepcopy(row[1])
            if self.path_points + len(points) > MAX_RECORD_PATH_POINTS:
                self.truncated = True
                continue
            at = self._take_row(0)
            if at is None:
                break
            self.paths.setdefault(key, []).append([0, points, row[2]])
            self.path_rows += 1
            self.path_points += len(points)
        if map_payload:
            size = int(map_payload.get("w", 0)) * int(map_payload.get("h", 0))
            if self.grid_bytes + size > MAX_RECORD_GRID_BYTES:
                self.truncated = True
            elif size > 0:
                at = self._take_row(0)
                if at is not None:
                    self.grids.append([0, copy.deepcopy(map_payload)])
                    self.grid_bytes += size
        for key, payload in (costmaps or {}).items():
            self._add_grid_sample(key, payload, 0)

    def add_sample(self, key, values):
        at = self._take_row()
        if at is None:
            return
        self.samples.setdefault(key, []).append([at, *values])

    def add_event(self, title, note, cl):
        at = self._take_row()
        if at is None:
            return
        self.events.append([at, str(title), str(note), cl])

    def add_path(self, key, points, frame):
        # 局部轨迹和预测通常为 50 Hz，达到预算的 1/3 后按话题各保留 10 Hz。
        # 整程路径、平滑路径以及状态和事件仍逐帧记录。
        if (self.path_points >= MAX_RECORD_PATH_POINTS // 3 and key in ("local", "prediction")
                and self.paths.get(key) and self.now_ms() - self.paths[key][-1][0] < LONG_RECORD_LOCAL_PATH_MS):
            return
        if self.path_points + len(points) > MAX_RECORD_PATH_POINTS:
            self.truncated = True
            return
        at = self._take_row()
        if at is None:
            return
        self.paths.setdefault(key, []).append([at, points, frame])
        self.path_rows += 1
        self.path_points += len(points)

    def add_grid(self, payload):
        size = int(payload.get("w", 0)) * int(payload.get("h", 0))
        if self.grid_bytes + size > MAX_RECORD_GRID_BYTES:
            self.truncated = True
            return
        at = self._take_row()
        if at is None:
            return
        self.grids.append([at, payload])
        self.grid_bytes += size

    def _add_grid_sample(self, key, payload, at=None):
        size = int(payload.get("w", 0)) * int(payload.get("h", 0))
        if self.grid_bytes + size > MAX_RECORD_GRID_BYTES:
            self.truncated = True
            return False
        at = self._take_row(at)
        if at is None:
            return False
        self.grid_samples.setdefault(key, []).append([at, payload])
        self.grid_bytes += size
        return True

    def add_grid_sample(self, key, payload):
        return self._add_grid_sample(key, payload)

    def finish(self, mode, topic_counts, topic_types, static_tf=False, *, stopped_at=None):
        ended_at, duration_ms = stopped_at or (time.time(), self.now_ms())
        duration_ms = max(1, duration_ms)
        end_ms = max(1, duration_ms)
        data = {
            "kind": "srm27_nav_debug_recording",
            "launch": self.launch,
            "version": 1,
            "name": "实时录制",
            "staticTF": static_tf,
            "title": self.title,
            "format": "调试台录制",
            "mode": mode,
            "started_at": self.started_at,
            "ended_at": ended_at,
            "duration_ms": duration_ms,
            "end": end_ms,
            "truncated": self.truncated,
            "topics": [
                [name, topic_types.get(name, ""), count]
                for name, count in sorted(topic_counts.items())
            ],
            "events": sorted(self.events, key=lambda row: row[0]),
            "passage": [],  # 区分本次未收到状态与不支持独立采集的旧录制。
        }
        for key, rows in self.samples.items():
            data[key] = sorted(rows, key=lambda row: row[0])
        for key, rows in self.paths.items():
            data[key] = sorted(rows, key=lambda row: row[0])
        for key, rows in self.grid_samples.items():
            data[key] = sorted(rows, key=lambda row: row[0])
        if self.grids:
            data["grid"] = sorted(self.grids, key=lambda row: row[0])
        package = RECORD_PENDING / f"{self.id}.json"
        meta_path = RECORD_PENDING / f"{self.id}.meta.json"
        write_json_atomic(package, data)
        try:
            size = package.stat().st_size
        except OSError:
            size = 0
        meta = {
            "id": self.id,
            "title": self.title,
            "format": "调试台录制",
            "mode": mode,
            "saved": False,
            "started_at": self.started_at,
            "ended_at": ended_at,
            "end": end_ms,
            "duration_ms": duration_ms,
            "size": size,
            "rows": self.rows,
            "path_rows": self.path_rows,
            "path_points": self.path_points,
            "grid_bytes": self.grid_bytes,
            "truncated": self.truncated,
            "file": f"{self.id}.json",
        }
        write_json_atomic(meta_path, meta)
        return meta


class LiveCollector(Node):
    def __init__(self):
        super().__init__("srm27_nav_debug_live")
        self.parent_pid = os.getppid()
        self.origin = None
        self.session_wall = None
        self.last_data = 0.0
        self.last_write = 0.0
        self.dirty = False
        self.samples = {}
        self.paths = {}
        self.events = []
        self.topic_counts = {}
        self.topic_types = {}
        self.subs = {}
        self.selected_prefix = None
        self.gap_clients = {}
        self.gap_pending = None
        self.gap_values = None
        self.gap_started = self.gap_received = None
        self.gap_namespace = None
        self.gap_errors = []
        self.gap_pending_errors = []
        self.map_version = 0
        self.last_map_sig = None
        self.last_emit = {}
        self.diag_levels = {}
        self.prev_stop_reason = None
        self.prev_nav = None
        self.prev_loc = None
        self.seen_smooth = False
        self.seen_local = False
        self.last_plan_sig = None
        self.last_correction = None
        self.transforms = {}
        self.tf_received = None
        self.tf_static = False
        self.cpu_ticks = self.usage = None
        self.pick_seq = 0
        self.picks = []
        # 项目 RViz 两个教点工具用绝对话题，不参与机器人命名空间投票。
        from geometry_msgs.msg import PointStamped, PoseStamped
        self.create_subscription(PointStamped, '/clicked_point', self.capture_pick, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.capture_pick, 10)
        self.map_payload = None
        self.costmap_msgs = {}
        self.last_costmap_sig = {}
        self.last_costmap_record = {}
        self.recorder = None
        self.record_state = "idle"
        self.record_seq = 0
        self.record_meta = None
        self.record_error = None
        self.boot_wall = time.time()
        self.launch_generation = None
        self.process_sampler = ProcessSampler()
        self.last_record_status = 0.0
        self.init_record_state()
        self.create_timer(1.0, self.discover)
        self.create_timer(0.25, self.flush)
        self.create_timer(1.0, self.sample_host)
        self.create_timer(0.1, self.update_tf)
        self.create_timer(2.0, self.guard_parent)
        self.create_timer(0.2, self.record_tick)
        self.create_timer(1.0, self.poll_gap_parameters)
        self.discover()

    def poll_gap_parameters(self):
        """低频异步读取当前命名空间的运行参数，不阻塞话题采集，不写参数。"""
        prefix = self.selected_prefix
        now = time.monotonic()
        if prefix != self.gap_namespace:
            self.reset_gap_parameters(prefix)
        if prefix is None:
            return
        if self.gap_pending is not None:
            if not all(future.done() for future in self.gap_pending.values()) and now - self.gap_started < 2.0:
                return
            values, errors = {}, list(self.gap_pending_errors)
            for node, future in self.gap_pending.items():
                try:
                    if not future.done():
                        self.gap_clients[node].remove_pending_request(future)
                        future.cancel()
                        raise TimeoutError("参数读取超时")
                    response = future.result()
                    if response is None or len(response.values) != len(PARAMETERS[node]):
                        raise ValueError("参数响应不完整")
                    values[node] = dict(zip(PARAMETERS[node], map(parameter_value_to_python, response.values)))
                except Exception as exc:
                    errors.append(f"{prefix}/{node} {exc}")
            self.gap_values, self.gap_errors = values, errors
            self.gap_received = now
            self.gap_pending = None
            self.dirty = True
        if self.gap_started is not None and now - self.gap_started < 3.0:
            return
        self.gap_started = now
        self.gap_pending, self.gap_pending_errors = {}, []
        for node, names in PARAMETERS.items():
            try:
                client = self.gap_clients.get(node)
                if client is None:
                    client = self.create_client(GetParameters, f"{prefix}/{node}/get_parameters")
                    self.gap_clients[node] = client
                if not client.service_is_ready():
                    raise RuntimeError("参数服务未就绪")
                request = GetParameters.Request()
                request.names = names
                self.gap_pending[node] = client.call_async(request)
            except Exception as exc:
                self.gap_pending_errors.append(f"{prefix}/{node} {exc}")

    def reset_gap_parameters(self, prefix):
        for node, future in (self.gap_pending or {}).items():
            self.gap_clients[node].remove_pending_request(future)
            future.cancel()
        for client in self.gap_clients.values():
            self.destroy_client(client)
        self.gap_clients = {}
        self.gap_pending = self.gap_values = None
        self.gap_started = self.gap_received = None
        self.gap_namespace = prefix
        self.gap_errors = []
        self.gap_pending_errors = []

    def gap_snapshot(self):
        if self.gap_received is None or self.selected_prefix != self.gap_namespace:
            return dict(status="unavailable", width_m=None, reason="等待读取当前栈运行参数")
        return estimate_gap(self.gap_values or {}, self.gap_namespace,
                            time.monotonic() - self.gap_received, self.gap_errors)

    # ---------- session / time ----------
    def now_ms(self):
        return int((time.monotonic() - self.origin) * 1000.0) if self.origin else 0

    def sample_host(self):
        try:
            self.cpu_ticks, self.usage = host_usage(self.cpu_ticks)
        except (OSError, KeyError, ValueError, ZeroDivisionError):
            self.usage = None
            return
        # 沿用已采集的底盘真值时间，不为测速增加 ROS 订阅。
        self.usage.append(simulation_rate(self.samples.get('truth'), self.now_ms())
                          if self.origin is not None and self.current_mode() == 'sim' else None)
        # 系统采样不能延长 ROS 会话，也不能让空录制看起来有导航数据。
        if self.origin is not None and time.monotonic() - self.last_data < ACTIVE_WINDOW_S:
            self.add_sample('resources', self.usage)
            # Short live view. The recorder keeps every 1 Hz process sample independently.
            self.add_sample('processes', self.process_sampler.sample())

    def capture_pick(self, msg):
        point = msg.pose.position if hasattr(msg, 'pose') else msg.point
        yaw = yaw_from_quat(msg.pose.orientation) if hasattr(msg, 'pose') else None
        if not all(math.isfinite(v) for v in (point.x, point.y, yaw or 0)):
            return
        self.pick_seq += 1
        self.picks.append([self.pick_seq, msg.header.frame_id.lstrip('/'), point.x, point.y, yaw])
        del self.picks[:-128]
        self.dirty = True

    def clear_data(self):
        self.samples.clear()
        self.paths.clear()
        self.events.clear()
        self.topic_counts.clear()
        self.last_emit.clear()
        self.diag_levels.clear()
        self.prev_stop_reason = None
        self.prev_nav = None
        self.prev_loc = None
        self.seen_smooth = False
        self.seen_local = False
        self.last_plan_sig = None
        self.last_correction = None
        self.last_map_sig = None
        self.costmap_msgs.clear()
        self.last_costmap_sig.clear()
        self.last_costmap_record.clear()
        self.dirty = True

    def reset_session(self, now):
        self.origin = now
        self.session_wall = int(time.time() * 1000)
        self.clear_data()

    def touch(self):
        now = time.monotonic()
        if self.origin is None:
            self.origin = now
            self.session_wall = int(time.time() * 1000)
        elif self.last_data and now - self.last_data > IDLE_RESET_S:
            self.reset_session(now)
        self.last_data = now
        return int((now - self.origin) * 1000.0)

    # ---------- sample helpers ----------
    def add_sample(self, key, values, limit=None):
        row = LiveRow([self.now_ms(), *values])
        rows = self.samples.setdefault(key, [])
        rows.append(row)
        cap = limit or LIMITS.get(key, 100)
        if len(rows) > cap:
            del rows[:len(rows) - cap]
        self.record_hook("add_sample", key, values)
        self.dirty = True

    def add_event(self, title, note, cl="info"):
        event = [self.now_ms(), str(title), str(note), cl]
        if self.events and self.events[-1][1:] == event[1:] and event[0] - self.events[-1][0] < 1500:
            return
        self.events.append(event)
        if len(self.events) > 200:
            del self.events[:-200]
        self.record_hook("add_event", title, note, cl)
        self.dirty = True

    def throttle(self, key, hz):
        now = time.monotonic()
        last = self.last_emit.get(key, 0.0)
        if now - last < 1.0 / hz:
            return False
        self.last_emit[key] = now
        return True

    # ---------- discovery ----------
    def route_for(self, topic, types):
        name = topic.lstrip("/")
        for suffix in SUFFIXES:
            if name == suffix or name.endswith("/" + suffix):
                key, allowed, category, qos = ROUTES[suffix]
                prefix = topic[:len(topic) - len(suffix)].rstrip("/")
                if prefix and prefix.count("/") > 1:
                    return None
                actual = next((t for t in types if norm_type(t) in {norm_type(a) for a in allowed}), None)
                if actual is None:
                    return None
                return key, category, qos, prefix, actual
        return None

    def discover(self):
        try:
            topics = self.get_topic_names_and_types()
        except Exception:
            return
        matches = []
        for name, types in topics:
            route = self.route_for(name, types)
            # 切换栈后采集器自己的订阅仍在图中，不能让它参与命名空间投票。
            if route and (name not in self.subs or self.count_publishers(name)):
                matches.append((name, route))
        if not matches:
            return
        prefixes = {}
        for name, (_, _, _, prefix, _) in matches:
            prefixes[prefix] = prefixes.get(prefix, 0) + 1
        best_count = max(prefixes.values())
        leaders = [prefix for prefix, count in prefixes.items() if count == best_count]
        if self.selected_prefix in leaders:
            selected = self.selected_prefix
        else:
            selected = max(leaders, key=lambda p: (p == "/red_standard_robot1", p == ""))
        if self.selected_prefix is not None and selected != self.selected_prefix:
            # 换了一套栈（仿真命名空间 <-> 实车根命名空间）时不要混入上一套的数据。
            self.clear_data()
            self.transforms.clear()
            self.tf_received = None
            self.tf_static = False
            self.map_payload = None
            self.map_version = 0
            self.origin = None
            self.session_wall = None
            self.last_data = 0.0
        self.selected_prefix = selected
        for name, (key, category, qos, prefix, actual_type) in matches:
            if (prefix != selected and name != "/srm/sefdefined") or name in self.subs:
                continue
            try:
                cls = message_class(actual_type)
                if qos == "sensor":
                    qos_profile = qos_profile_sensor_data
                elif qos in {"map", "costmap", "tf_static", "latched"}:
                    qos_profile = QoSProfile(depth=50 if qos == 'tf_static' else 1,
                                             reliability=QoSReliabilityPolicy.RELIABLE,
                                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
                else:
                    qos_profile = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.RELIABLE)
                sub = self.create_subscription(
                    cls, name,
                    lambda msg, k=key, c=category, t=name, p=prefix: self.on_message(k, c, t, p, msg),
                    qos_profile,
                    # Passive telemetry only. Keep the QoS profiles, avoid one
                    # extra ROS waitable per topic in every executor iteration.
                    event_callbacks=SubscriptionEventCallbacks(use_default_callbacks=False),
                    raw=category in ('imu', 'odometry', 'twist'),
                )
                self.subs[name] = sub
                self.topic_types[name] = actual_type
            except Exception as exc:
                print(f"[live] 跳过话题 {name} ({actual_type}): {exc}", file=sys.stderr, flush=True)

    # ---------- message conversion ----------
    def on_message(self, key, category, topic, prefix, msg):
        try:
            if prefix != self.selected_prefix and topic != "/srm/sefdefined":
                return
            self.topic_counts[topic] = self.topic_counts.get(topic, 0) + 1
            if category == "tf":
                self.handle_tf(msg, key == 'tf_static')
                return
            if category == "costmap":
                self.handle_costmap(key, msg)
                return
            ms = self.touch()
            # Count every receipt, but only materialize nested ROS objects
            # when the existing display or recording interval is due.
            if category in ("imu", "odometry", "twist"):
                if category == "odometry":
                    pose_due = self.throttle(key, 20)
                    twist_due = self.throttle(key + "Vel", 10)
                    if not (pose_due or twist_due):
                        return
                elif category == "imu":
                    if not self.throttle("imu", 5):
                        return
                elif not self.throttle("twist:" + key, 15):
                    return
                if isinstance(msg, bytes):
                    msg = deserialize_message(msg, message_class(self.topic_types[topic]))
            if category == "decision":
                info = json.loads(msg.data)
                if not isinstance(info, dict):
                    return
                rows = self.samples.get(key)
                old = rows[-1][1] if rows else {}
                # A replay jump to an event must already see the new state.
                self.add_sample(key, [info])
                if key == "decision":
                    if info.get("mode") != old.get("mode") or info.get("spin_mode") != old.get("spin_mode"):
                        self.add_event("决策 · " + str(info.get("mode")), f'{info.get("spin_mode")} · {info.get("hp")} HP')
                    if old.get("hp", 0) > info.get("hp", 0):
                        self.add_event("扣血", f'{old["hp"]} → {info["hp"]} HP', "warn")
            elif category == "avoidance":
                info = json.loads(msg.data)
                if (isinstance(info, dict) and info.get("mode") == "predictive"
                        and isinstance(info.get("reason"), str)):
                    self.add_sample(key, [info])
            elif category == "passage":
                self.handle_passage(msg)
            elif category == "referee":
                if self.throttle(key, 10):
                    fields = {k: getattr(msg, k) for k in msg.get_fields_and_field_types()
                              if isinstance(getattr(msg, k), (int, bool, str, float))}
                    self.add_sample(key, [fields])
            elif category == "path":
                self.handle_path(key, msg)
            elif category == "minco":
                self.handle_minco(key, msg)
            elif category == "twist":
                self.handle_twist(key, msg)
            elif category == "odometry":
                self.handle_odometry(key, msg, pose_due, twist_due)
            elif category == "diagnostics":
                self.handle_diagnostics(key, msg)
            elif category == "nav":
                self.handle_nav(key, msg, topic.split("/")[-3])
            elif category == "loc":
                self.handle_loc(msg)
            elif category == "disturbance":
                info = json.loads(msg.data)
                previous = self.samples.get("disturbance")
                old = previous[-1][1] if previous else {}
                last = info.get("last") or {}
                if last and (old.get("session") != info["session"]
                             or (old.get("last") or {}).get("sequence") != last["sequence"]):
                    self.add_event("随机定位扰动", f"Δx {last['dx']:+.3f} m，Δy {last['dy']:+.3f} m，"
                                   f"Δyaw {last['yaw_deg']:+.1f}°", "warn")
                self.add_sample("disturbance", [info])
            elif category == "u32":
                if self.throttle("matches", 5):
                    self.add_sample("matches", [int(msg.data), None, None])
            elif category == "map":
                self.handle_map(msg, ms)
            elif category == "imu":
                self.add_sample("imu", [float(msg.angular_velocity.z)])
            elif category == "float":
                if self.throttle("float:" + key, 5):
                    self.add_sample(key, [float(msg.data)])
            elif category == "joint_state":
                self.handle_joint_state(msg)
        except Exception as exc:
            print(f"[live] 处理 {topic} 失败: {exc}", file=sys.stderr, flush=True)

    def handle_passage(self, msg):
        # 直接订阅执行器，即便没有运行决策树也能记录短暂的预瞄、退回和受阻。
        rows = self.samples.get("passage")
        previous = rows[-1][1]["phase"] if rows else 0
        state = {
            "phase": msg.phase, "lane_index": msg.lane_index, "direction": msg.direction,
            "target_yaw": msg.target_yaw if math.isfinite(msg.target_yaw) else None,
            "distance_to_entry": msg.distance_to_entry if math.isfinite(msg.distance_to_entry) else None,
            "committed": msg.committed, "under_beam": msg.under_beam,
            "lower_gimbal_requested": msg.lower_gimbal_requested, "chassis_ready": msg.chassis_ready,
            "blocked_lane": msg.blocked_lane,
        }
        self.add_sample("passage", [state])
        if msg.phase != previous:
            label = PASSAGE_PHASES[msg.phase] if 0 <= msg.phase < len(PASSAGE_PHASES) else f"未知 ({msg.phase})"
            self.add_event("过洞阶段", label, "warn" if msg.phase >= 4 else "info")

    def handle_path(self, key, msg):
        frame = getattr(msg.header, "frame_id", "") or ""
        points = [[float(p.pose.position.x), float(p.pose.position.y)] for p in msg.poses]
        if not points:
            return
        self.paths[key] = [self.now_ms(), points, frame]
        self.record_hook("add_path", key, points, frame)
        self.dirty = True
        if key == "plan":
            sig = (len(points), round(points[0][0], 3), round(points[0][1], 3),
                   round(points[-1][0], 3), round(points[-1][1], 3))
            if sig != self.last_plan_sig:
                self.add_event("全局路径更新" if self.last_plan_sig else "收到全局路径",
                               f"{len(points)} 个路径点", "info")
                self.last_plan_sig = sig
        elif key == "smooth" and not self.seen_smooth:
            self.add_event("收到平滑路径", "plan_smoothed", "info")
            self.seen_smooth = True
        elif key in {"local", "trajectory"} and not self.seen_local:
            self.add_event("收到 MINCO 轨迹", "FollowPath/minco_trajectory", "ok")
            self.seen_local = True

    def handle_minco(self, key, msg):
        frame = getattr(msg.header, "frame_id", "") or ""
        xs, ys = list(msg.x), list(msg.y)
        if not xs or len(xs) != len(ys):
            return
        points = [[float(x), float(y)] for x, y in zip(xs, ys)]
        self.paths[key] = [self.now_ms(), points, frame]
        self.record_hook("add_path", key, points, frame)
        self.dirty = True
        if key in {"local", "trajectory"} and not self.seen_local:
            self.add_event("收到 MINCO 轨迹", "planning/minco_trajectory", "ok")
            self.seen_local = True

    def handle_twist(self, key, msg):
        twist = msg.twist if hasattr(msg, "twist") else msg
        if not hasattr(twist, "linear"):
            return
        self.add_sample(key, [float(twist.linear.x), float(twist.linear.y), float(twist.angular.z),
                              None, getattr(getattr(msg, 'header', None), 'frame_id', '')])

    def handle_joint_state(self, msg):
        try:
            index = msg.name.index("gimbal_yaw_joint")
        except ValueError:
            return
        if not self.throttle("gimbal_joints", 10):
            return
        if index < len(msg.position) and math.isfinite(msg.position[index]):
            self.add_sample("joint", [float(msg.position[index])])
        if index < len(msg.velocity) and math.isfinite(msg.velocity[index]):
            self.add_sample("gimbalRate", [float(msg.velocity[index])])

    def handle_odometry(self, key, msg, pose_due, twist_due):
        if pose_due:
            pose = msg.pose.pose
            q = pose.orientation
            values = [float(pose.position.x), float(pose.position.y), yaw_from_quat(q),
                      (getattr(msg.header, "frame_id", "") or "odom").lstrip('/'),
                      [float(q.x), float(q.y), float(q.z), float(q.w)], float(pose.position.z)]
            if key == "truth":
                stamp = msg.header.stamp
                values.append(stamp.sec + stamp.nanosec * 1.e-9)
            self.add_sample(key, values)
        if twist_due:
            twist = msg.twist.twist
            self.add_sample(key + "Vel", [float(twist.linear.x), float(twist.linear.y), float(twist.angular.z),
                                          None, msg.child_frame_id])

    def handle_diagnostics(self, key, msg):
        for status in msg.status:
            raw_level = status.level
            level = raw_level[0] if isinstance(raw_level, (bytes, bytearray)) and raw_level else int(raw_level)
            label = status.name or ""
            kv = {"level": level, "label": label, "msg": status.message}
            for pair in status.values:
                if KV_KEY.match(pair.key or ""):
                    kv[pair.key] = (pair.value or "")[:256]
            prev = self.diag_levels.get(label)
            if level >= 1 and (prev is None or prev < 1):
                self.add_event(label, status.message, "bad" if level > 1 else "warn")
            self.diag_levels[label] = level
            if key == "mpc":
                reason = kv.get("stop_reason")
                if reason is not None:
                    if reason != self.prev_stop_reason and reason not in {"none", ""}:
                        self.add_event("控制状态", reason, "warn")
                    self.prev_stop_reason = reason
            if self.throttle("diag:" + key, 5):
                self.add_sample(key, [kv])

    def handle_nav(self, key, msg, action):
        # Both action servers retain completed goals. Do not let a late
        # single-pose status overwrite a newer through-poses mission.
        def stamp_ns(status):
            stamp = status.goal_info.stamp
            return stamp.sec * 1_000_000_000 + stamp.nanosec

        status = max(msg.status_list, key=stamp_ns, default=None)
        if status is None:
            return
        stamp = stamp_ns(status)
        if self.prev_nav and stamp < self.prev_nav[0]:
            return
        uid = bytes(status.goal_info.goal_id.uuid).hex()
        state = int(status.status)
        current = (stamp, action, uid, state)
        if current != self.prev_nav:
            label = ACTIONS[state] if 0 <= state < len(ACTIONS) else str(state)
            kind = "整程" if action == "navigate_through_poses" else "单点"
            self.add_event("导航动作", f"{kind} · {label} · {uid[:8]}", "warn" if state > 4 else "info")
            self.prev_nav = current
            self.add_sample(key, [state, action, uid])

    def handle_loc(self, msg):
        rec = {}
        for part in str(msg.data).split(";"):
            if "=" in part:
                k, v = part.split("=", 1)
                rec[k.strip()] = v.strip()
        status = rec.get("status", "UNKNOWN")
        # Do not throttle away short SUSPECT / LOST transitions. Sample first
        # so that the state is visible at the exact time of a replay event.
        if self.throttle("loc", 10) or status != self.prev_loc:
            self.add_sample("loc", [status, rec.get("pose_trusted", "false"), rec.get("epoch"),
                                    rec.get("reason"), rec.get("tf_frozen"), rec.get("generation"),
                                    rec.get("pose_revision"), rec.get("estimator_failure_count")])
        if self.prev_loc is None:
            self.add_event("定位状态", status, "ok" if status == "NORMAL" else "warn")
            self.prev_loc = status
        elif status != self.prev_loc:
            self.add_event("定位状态变化", status, "ok" if status == "NORMAL" else "warn")
            self.prev_loc = status

    def grid_geometry(self, msg):
        info = msg.info
        return {'frame': (msg.header.frame_id or 'map').lstrip('/'), 'res': float(info.resolution),
                'w': int(info.width), 'h': int(info.height),
                'a': [float(info.origin.position.x), float(info.origin.position.y), yaw_from_quat(info.origin.orientation)]}

    def grid_payload(self, msg):
        info = msg.info
        width, height = int(info.width), int(info.height)
        values = msg.data
        if width <= 0 or height <= 0 or len(values) != width * height:
            return None
        # ROS OccupancyGrid stores signed int8 values in an array. Copy its
        # byte buffer directly to avoid a Python loop over up to 900,000 cells.
        try:
            if isinstance(values, array.array):
                packed = memoryview(values).cast("B").tobytes()
            else:
                packed = bytes((int(v) & 0xFF) for v in values)
        except (TypeError, ValueError):
            packed = bytes((int(v) & 0xFF) for v in values)
        return {
            **self.grid_geometry(msg),
            "values_b64": base64.b64encode(packed).decode("ascii"),
        }

    def grid_signature(self, payload):
        return (
            payload["frame"], payload["w"], payload["h"], round(payload["res"], 6), tuple(payload['a']),
            hashlib.sha1(payload["values_b64"].encode("ascii")).hexdigest(),
        )

    def handle_map(self, msg, ms):
        payload = self.grid_payload(msg)
        if payload is None:
            return
        version = int(time.time() * 1000)
        payload["version"] = version
        payload["namespace"] = (self.selected_prefix or "").strip("/")
        # 与栅格一起快照 SLAM 的动态校正，避免离线对齐在对称场地搜索到反方向。
        tf = self.transforms.get(("map", "odom"))
        if tf and not self.tf_static and time.monotonic() - self.tf_received < 1:
            x, y, _, qx, qy, qz, qw = tf
            yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
            payload["map_from_odom"] = [x, y, yaw]
        payload["ms"] = ms
        write_json_atomic(LIVE_MAP, payload)
        self.map_version = version
        self.map_payload = payload
        self.record_hook("add_grid", payload)
        sig = (payload["frame"], payload["w"], payload["h"], round(payload["res"], 6))
        if sig != self.last_map_sig:
            self.add_event("地图已就绪", f"{payload['w']}×{payload['h']} @ {payload['res']:.3f} m", "info")
            self.last_map_sig = sig
        self.dirty = True

    def handle_costmap(self, key, msg):
        # 无论是否录制都保留最新消息，供录制开始时作为膨胀层初始画面；
        # 未录制时不做整张栅格的编码，避免实时视图额外变慢。
        self.costmap_msgs[key] = msg
        if self.recorder is None:
            return
        if key == 'costmap' and self.throttle('localBounds', 5):
            self.record_hook('add_sample', 'localBounds', [self.grid_geometry(msg)])
        now = time.monotonic()
        interval = COSTMAP_RECORD_INTERVAL
        if key == "costmap" and self.recorder.grid_bytes >= MAX_RECORD_GRID_BYTES // 3:
            interval = LONG_RECORD_COSTMAP_INTERVAL
        if now - self.last_costmap_record.get(key, -interval) < interval:
            return
        payload = self.grid_payload(msg)
        if payload is None:
            return
        self.last_costmap_record[key] = now
        sig = self.grid_signature(payload)
        if sig == self.last_costmap_sig.get(key):
            return
        self.last_costmap_sig[key] = sig
        self.record_hook("add_grid_sample", key, payload)

    # ---------- TF map->odom ----------
    def handle_tf(self, msg, static=False):
        for tr in msg.transforms:
            parent = (tr.header.frame_id or "").lstrip("/")
            child = (tr.child_frame_id or "").lstrip("/")
            if parent != "map" or child != "odom":
                continue
            t, q = tr.transform.translation, tr.transform.rotation
            self.tf_received = time.monotonic()
            self.tf_static = static
            self.transforms[(parent, child)] = (
                float(t.x), float(t.y), float(t.z),
                float(q.x), float(q.y), float(q.z), float(q.w),
            )

    def update_tf(self):
        if self.origin is None or not self.last_data:
            return
        if time.monotonic() - self.last_data > ACTIVE_WINDOW_S:
            return
        if not self.throttle("tf", 5):
            return
        value = self.transforms.get(("map", "odom"))
        if value is None:
            return
        x, y, z, qx, qy, qz, qw = value
        key = (round(x, 4), round(y, 4), round(z, 4), round(qx, 4), round(qy, 4), round(qz, 4), round(qw, 4))
        if not self.tf_static and time.monotonic() - self.tf_received > 1:
            return
        if self.tf_static and key == self.last_correction:
            return
        self.last_correction = key
        yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        self.add_sample("correction", [x, y, yaw, "map", [qx, qy, qz, qw], z])

    # ---------- output ----------
    def current_mode(self):
        # 仿真和实车都会发 chassis_speed，不能拿它当实车证据；cmd_vel_sim 才是仿真的专用出口。
        if any(t.endswith("/cmd_vel_sim") or t.endswith("/chassis_odometry_gt") for t in self.topic_counts):
            return "sim"
        if any(t.endswith("/cmd_vel_chassis") for t in self.topic_counts):
            return "real"
        return "sim" if self.selected_prefix == "/red_standard_robot1" else "real"

    def snapshot(self):
        now = time.monotonic()
        active = bool(self.origin is not None and self.last_data and now - self.last_data < ACTIVE_WINDOW_S)
        payload = {
            "name": "实时栈", "format": "ROS 实时", "updated": int(time.time() * 1000),
            "active": active, "session": self.session_wall, "launch_generation": self.launch_generation,
            "end": self.now_ms() if self.origin is not None else 0,
            "mode": self.current_mode(),
            "host": self.usage, "tf_static": self.tf_static,
            "tf_age_ms": int((now - self.tf_received) * 1000) if self.tf_received is not None else None,
            "pick_source": self.boot_wall, "picks": self.picks,
            "events": self.events, "topics": [
                [name, self.topic_types.get(name, ""), count]
                for name, count in sorted(self.topic_counts.items())
            ],
            "map_version": self.map_version,
            "gap_clearance": self.gap_snapshot(),
        }
        payload.update(self.samples)
        for key, row in self.paths.items():
            payload[key] = [row]
        return payload

    # ---------- recording ----------
    def init_record_state(self):
        try:
            if RECORD_STATUS.is_file():
                status = json.loads(RECORD_STATUS.read_text(encoding="utf-8"))
                self.record_seq = int(status.get("seq") or 0)
        except Exception:
            self.record_seq = 0
        self.recorder = None
        self.record_state = "idle"
        self.record_meta = None
        self.record_error = None
        self.write_record_status()

    def write_record_status(self):
        if self.recorder is not None:
            rec = self.recorder
            status = {
                "state": self.record_state,
                "id": rec.id,
                "title": rec.title,
                "format": "调试台录制",
                "started_at": rec.started_at,
                "duration_ms": rec.now_ms(),
                "end": rec.now_ms(),
                "rows": rec.rows,
                "path_rows": rec.path_rows,
                "path_points": rec.path_points,
                "grid_bytes": rec.grid_bytes,
                "truncated": rec.truncated,
                "mode": self.current_mode(),
            }
        elif self.record_meta is not None:
            status = dict(self.record_meta)
            status["state"] = self.record_state
        else:
            status = {
                "state": self.record_state,
                "id": None,
                "title": "",
                "format": "调试台录制",
            }
        if self.record_error:
            status["error"] = self.record_error
        else:
            status.pop("error", None)
        status["seq"] = self.record_seq
        status["boot"] = self.boot_wall
        status["updated_at"] = time.time()
        try:
            write_json_atomic(RECORD_STATUS, status)
        except Exception as exc:
            print(f"[live] 写录制状态失败: {exc}", file=sys.stderr, flush=True)
        self.last_record_status = time.time()

    def record_hook(self, name, *args):
        rec = self.recorder
        if rec is None:
            return
        try:
            getattr(rec, name)(*args)
        except Exception as exc:
            if self.record_error is None:
                self.record_error = f"录制追加失败: {exc}"
                print(f"[live] {self.record_error}", file=sys.stderr, flush=True)

    def start_recording(self, control):
        rid = str(control.get("id") or "").strip()
        if not rid:
            self.record_state = "error"
            self.record_error = "录制控制缺少 id"
            self.write_record_status()
            return
        try:
            started_at = float(control.get("started_at") or time.time())
        except (TypeError, ValueError):
            started_at = time.time()
        title = str(control.get("title") or "实时录制")
        try:
            costmaps = {}
            signatures = {}
            for key, msg in self.costmap_msgs.items():
                payload = self.grid_payload(msg)
                if payload is None:
                    continue
                costmaps[key] = payload
                signatures[key] = self.grid_signature(payload)
            recorder = Recording(rid, title, started_at)
            recorder.obstacle_generation = control.get("obstacle_generation")
            recorder.launch = control.get("launch", {})
            recorder.seed(self.samples, self.paths, self.map_payload, costmaps, cursor_ms=self.now_ms())
            if 'costmap' in costmaps:
                recorder.add_sample('localBounds', [self.grid_geometry(self.costmap_msgs['costmap'])])
            self.last_costmap_sig = signatures
            self.last_costmap_record = {key: time.monotonic() for key in costmaps}
        except Exception as exc:
            self.record_state = "error"
            self.record_error = f"初始化录制失败: {exc}"
            print(f"[live] {self.record_error}", file=sys.stderr, flush=True)
            self.write_record_status()
            return
        self.recorder = recorder
        self.record_state = "recording"
        self.record_meta = None
        self.record_error = None
        print(f"[live] 开始实时录制: {rid}", flush=True)
        self.write_record_status()

    def finish_recording(self):
        rec = self.recorder
        if rec is None:
            return
        self.record_state = "stopping"
        stopped_at = time.time(), rec.now_ms()
        self.write_record_status()
        if (rec.obstacle_generation and rec.obstacle_generation == self.launch_generation
                and self.current_mode() == "sim"):
            try:
                # The 25-row Gazebo flush takes 0.5 sim seconds. A loaded
                # RMUC scene may run at 0.2x. Share one bounded wait across cars.
                cars, events = obstacle_replay(
                    Path(os.environ.get("SRM27_OBSTACLE_LOG_DIR") or ROOT / ".sim_run/obstacles"),
                    rec.samples.get("truth", []), rec.obstacle_generation, flush_timeout=3.)
                if rec.rows + len(cars) + len(events) <= MAX_RECORD_ROWS:
                    rec.samples["ulCars"] = cars
                    rec.events.extend(events)
                    rec.rows += len(cars) + len(events)
                else:
                    rec.truncated = True
            except (OSError, KeyError, ValueError, TypeError, csv.Error) as exc:
                if rec._take_row(stopped_at[1]) is not None:
                    rec.events.append([stopped_at[1], "缺少动态车回放", str(exc), "warn"])
        try:
            meta = rec.finish(self.current_mode(), self.topic_counts, self.topic_types,
                              self.tf_static, stopped_at=stopped_at)
        except Exception as exc:
            self.record_state = "error"
            self.record_error = f"写回放包失败: {exc}"
            self.record_meta = {
                "id": rec.id,
                "title": rec.title,
                "format": "调试台录制",
                "mode": self.current_mode(),
                "saved": False,
                "started_at": rec.started_at,
                "ended_at": time.time(),
                "end": max(1, rec.now_ms()),
                "duration_ms": max(1, rec.now_ms()),
                "rows": rec.rows,
                "truncated": rec.truncated,
            }
            self.recorder = None
            print(f"[live] {self.record_error}", file=sys.stderr, flush=True)
            self.write_record_status()
            return
        self.record_meta = meta
        self.recorder = None
        self.record_state = "stopped"
        self.record_error = None
        print(
            f"[live] 实时录制完成: {rec.id} ({meta.get('size', 0)} bytes, {meta.get('rows', 0)} rows)",
            flush=True,
        )
        self.write_record_status()

    def check_record_control(self):
        try:
            control = json.loads(RECORD_CONTROL.read_text(encoding="utf-8"))
        except Exception:
            return
        try:
            seq = int(control.get("seq") or 0)
        except (TypeError, ValueError):
            return
        if seq <= self.record_seq:
            return
        self.record_seq = seq
        action = control.get("action")
        if action == "start":
            if self.recorder is not None:
                print("[live] 已有实时录制在运行，忽略新的开始命令", file=sys.stderr, flush=True)
                self.write_record_status()
                return
            self.start_recording(control)
        elif action == "stop":
            if self.recorder is not None:
                self.finish_recording()
            else:
                self.write_record_status()

    def record_tick(self):
        # Reset even when launches share the same namespace and idle for <5 s.
        # This must precede recorder.seed(), including during Gazebo startup.
        try:
            generation, identity = parse_session(json.loads(LAUNCH_SESSION.read_text(encoding="ascii")))
        except (OSError, ValueError):
            generation = None
        if generation is not None and generation != self.launch_generation:
            self.launch_generation = generation
            self.process_sampler = ProcessSampler(identity)
            self.clear_data()
            self.transforms.clear()
            self.tf_received = self.map_payload = self.origin = self.session_wall = None
            self.tf_static = False
            self.map_version = 0
            self.last_data = 0.0
        self.check_record_control()
        if self.recorder is not None and time.time() - self.last_record_status >= 1.0:
            self.write_record_status()

    def flush(self):
        try:
            active = self.origin is not None and time.monotonic() - self.last_data < ACTIVE_WINDOW_S
            # Keep the heartbeat after shutdown without rewriting stale rolling windows.
            if not self.dirty and time.time() - self.last_write < (.25 if active else 1.0):
                return
            payload = self.snapshot()
            if payload['active']:
                write_text_atomic(LIVE_JSON, encode_live(payload, self.samples, frame=True))
            else:
                for key in self.samples:
                    payload.pop(key, None)
                for key in self.paths:
                    payload.pop(key, None)
                write_json_atomic(LIVE_JSON, payload)
            self.last_write = time.time()
            self.dirty = False
        except Exception as exc:
            print(f"[live] 写实时数据失败: {exc}", file=sys.stderr, flush=True)

    def guard_parent(self):
        if os.getppid() != self.parent_pid:
            print("[live] 调试服务已退出，结束实时采集。", flush=True)
            if self.recorder is not None:
                try:
                    self.finish_recording()
                except Exception as exc:
                    print(f"[live] 退出前完成录制失败: {exc}", file=sys.stderr, flush=True)
            os._exit(0)


def main():
    rclpy.init()
    node = LiveCollector()
    print("[live] 实时采集器已启动", flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.recorder is not None:
            try:
                node.finish_recording()
            except Exception as exc:
                print(f"[live] 退出前完成录制失败: {exc}", file=sys.stderr, flush=True)
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
