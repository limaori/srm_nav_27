#!/usr/bin/env python3
"""Local control plane for the SRM27 navigation debug dashboard.

Run from the workspace: ./nav_debug/start_nav_debug.sh
Then open http://127.0.0.1:8765/.
Only a typed, allow-listed configuration is accepted; the browser never sends a shell command.
"""
from __future__ import annotations
import atexit, base64, functools, importlib.util, json, math, os, re, select, shlex, signal, subprocess, sys, tempfile, threading, time
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from nav_debug_resources import launch_identity, read_stat

try:
    import yaml
except ImportError:  # pragma: no cover - 运行环境没有 PyYAML 时退化为文本计数
    yaml = None

APP_DIR = Path(__file__).resolve().parent
ROOT = APP_DIR.parent
VERSION = (APP_DIR / 'VERSION').read_text(encoding='utf-8').strip()
HOST, PORT = os.environ.get("NAV_DEBUG_HOST", "127.0.0.1"), int(os.environ.get("NAV_DEBUG_PORT", "8765"))
SCRIPT = ROOT / "scripts" / "bringup"
STATIC = APP_DIR / 'web'
COLLECTOR = APP_DIR / 'nav_debug_live.py'
MISSION_DIR = ROOT / "missions"
WAYPOINT_LOG = ROOT / ".nav_debug" / "waypoints.log"
LOG = ROOT / ".nav_debug" / "launch.log"
LOG.parent.mkdir(parents=True, exist_ok=True)
LOG_GROUPS = (
    ("launcher", "启动器", LOG),
    ("waypoint", "航点任务", WAYPOINT_LOG),
    ("sim", "仿真", ROOT / ".sim_run" / "logs"),
    ("real", "实车导航", ROOT / ".real_run" / "logs"),
    ("real_mapping", "实车建图", ROOT / ".real_mapping_run" / "logs"),
)
live_dir = ROOT / ".nav_debug"
LIVE_JSON = live_dir / "live.json"
LAUNCH_SESSION = live_dir / "launch-session.json"
LIVE_MAP = live_dir / "live-map.json"
LIVE_LOG = live_dir / "live.log"
RECORD_ROOT = live_dir / "recordings"
RECORD_PENDING = RECORD_ROOT / "pending"
RECORD_SAVED = RECORD_ROOT / "saved"
RECORD_CONTROL = live_dir / "record-control.json"
RECORD_STATUS = live_dir / "record-status.json"
RECORD_ID_RE = re.compile(r"^[0-9]{8}-[0-9]{6}-[0-9a-f]{4}$")
TELEOP_SCRIPT = ROOT / "scripts" / "manual" / "teleop_wasd.py"
TELEOP_LOG = live_dir / "teleop.log"
TELEOP_DEFAULT_NAMESPACE = os.environ.get("NAV_DEBUG_TELEOP_NAMESPACE", os.environ.get("ROBOT_NS", "red_standard_robot1"))
TELEOP_SPEED = 0.5
TELEOP_GEARS = {0.5: "7", 1.0: "8", 2.0: "9"}  # 1–6 已用于方向键释放。
TELEOP_YAW_RATE = 0.5
TELEOP_KEYS = frozenset("WASDQE123456 .")
MAX_LOG_BYTES = 256 * 1024
TAIL_LOG_BYTES = 64 * 1024
live_lock = threading.Lock()
live_proc = None
live_started_at = 0.0
live_error = None
record_lock = threading.Lock()
teleop_lock = threading.RLock()
teleop_proc = None
teleop_frame = "body"
teleop_speed = TELEOP_SPEED
teleop_error = None

lock = threading.Lock()
proc = None
proc_started = 0.0
proc_exit_code = None
last_config = None
last_command = []
last_result = ""
disturbance_session = None
ul_control = None

waypoint_lock = threading.Lock()
waypoint_proc = None
waypoint_started_at = 0.0
waypoint_exit_code = None
waypoint_result = ""
waypoint_file = ""
waypoint_pass_through = False
waypoint_command = []

MAP_ROOT = ROOT / "maps"
MAP_PKG_INSTALL = ROOT / "install/srm27_nav_bringup/share/srm27_nav_bringup/map"
MAP_PKG_SRC = ROOT / "src/bringup/srm27_nav_bringup/map"
SIM_MAP_SRC = ROOT / "src/bringup/srm27_nav_bringup/map/simulation"
SIM_MAP_INSTALL = ROOT / "install/srm27_nav_bringup/share/srm27_nav_bringup/map/simulation"
SIMULATOR_SRC = ROOT / "src/simulation/srm27_gazebo_simulator"
SIMULATOR_INSTALL = ROOT / "install/srm27_gazebo_simulator/share/srm27_gazebo_simulator"
PCD_DIR = MAP_ROOT / "pcd"
BUNDLE_DIR = PCD_DIR / "map_bundles"
PCD_PKG_REAL_DIRS = (
    ROOT / "install/srm27_nav_bringup/share/srm27_nav_bringup/pcd/real",
    ROOT / "src/bringup/srm27_nav_bringup/pcd/real",
)
ROBOT_MODELS = ("legacy", "cos", "dongshao")
DYNAMIC_OBSTACLE_MAPS = ("rmul_2027", "rmuc_2027")
OBSTACLE_PROFILES = {
    "classic": "经典随机",
    "patrol": "环线巡游",
    "wander": "自由游走",
    "stop_go": "随机启停",
}
FRONTENDS = {"zlio", "point_lio"}
BACKENDS = {"none", "small_gicp", "zloc_backend"}
PLANNERS = {"theta_star", "yastar"}
SMOOTHERS = {"none", "minimum_snap"}
OPTIMIZATIONS = {"none", "prior", "loop", "uwb", "prior_loop"}
CONTROLLERS = {"minco_mpc", "pid_pursuit"}

def clean(v, default=""):
    return v if isinstance(v, str) else default

def _maps_in_workspace():
    names = set()
    if MAP_ROOT.is_dir():
        for p in MAP_ROOT.glob("*/*.yaml"):
            if p.parent.name == p.stem:
                names.add(p.stem)
        for p in MAP_ROOT.glob("*.yaml"):
            names.add(p.stem)
    return names

def _real_package_map_dir():
    if MAP_PKG_INSTALL.is_dir():
        return MAP_PKG_INSTALL
    return MAP_PKG_SRC if MAP_PKG_SRC.is_dir() else None

def _sim_package_map_dir():
    if SIM_MAP_SRC.is_dir():
        return SIM_MAP_SRC
    return SIM_MAP_INSTALL if SIM_MAP_INSTALL.is_dir() else None

def available_maps(mode=None):
    names = _maps_in_workspace()
    if mode in (None, "sim"):
        sim_dir = _sim_package_map_dir()
        if sim_dir is not None:
            names.update(p.stem for p in sim_dir.glob("*.yaml"))
    if mode in (None, "real"):
        base = _real_package_map_dir()
        if base is not None:
            for sub in ("real", "simulation"):
                d = base / sub
                if d.is_dir():
                    names.update(p.stem for p in d.glob("*.yaml"))
    return names

def available_worlds():
    names = {"srm_empty"}
    if MAP_ROOT.is_dir():
        for sim_yaml in MAP_ROOT.glob("*/simulation/sim.yaml"):
            names.add(sim_yaml.parent.parent.name)
            try:
                text = sim_yaml.read_text(encoding="utf-8", errors="ignore")
            except OSError:
                continue
            m = re.search(r"^world:\s*([^\s#]+)", text, re.M)
            if m:
                names.add(m.group(1).strip("'\""))
    for base in (SIMULATOR_SRC, SIMULATOR_INSTALL):
        if not base.is_dir():
            continue
        wdir = base / "worlds"
        if wdir.is_dir():
            names.update(p.stem for p in wdir.glob("*.sdf"))
        rdir = base / "resource" / "worlds"
        if rdir.is_dir():
            for p in rdir.glob("*_world.sdf"):
                stem = p.stem[:-6]
                if stem != "empty":
                    names.add(stem)
    return names

def _rel_asset(path):
    try:
        return path.relative_to(ROOT).as_posix()
    except ValueError:
        return str(path)

def _resolve_local_path(value):
    text = clean(value).strip()
    if not text:
        return None
    path = Path(text).expanduser()
    if not path.is_absolute():
        path = ROOT / path
    try:
        return path.resolve()
    except OSError:
        return None

def resolve_prior_pcd(value):
    path = _resolve_local_path(value)
    if path is None or not path.is_file() or path.suffix.lower() != ".pcd":
        return None
    return path

def resolve_zloc_map(value):
    path = _resolve_local_path(value)
    if path is None or not path.is_dir():
        return None
    if not (path / "keyframes.txt").is_file():
        return None
    if not (path / "clouds").is_dir() or not (path / "sc_descriptors.bin").is_file():
        return None
    return path

def _zloc_bundle_source_map(bundle):
    """Return the saved 2-D map name associated with a prior bundle, if known.

    New bundles carry ``nav_debug.json``.  Older dashboard bundles did not, so
    retain the historical same-name convention as a safe fallback.  This is
    deliberately only a compatibility check: a bundle whose output name was
    changed is accepted when its metadata records the original map.
    """
    path = Path(bundle)
    metadata = _read_json_file(path / "nav_debug.json")
    if isinstance(metadata, dict):
        for key in ("map_name", "source_map", "source"):
            value = metadata.get(key)
            if isinstance(value, str) and re.fullmatch(r"[\w.-]{1,128}", value):
                return Path(value).stem
    # The first dashboard implementation emitted bundle/map with the same
    # name and no metadata.  Only use this fallback if that map really exists.
    name = path.name
    if re.fullmatch(r"[\w.-]{1,128}", name):
        candidate = MAP_ROOT / name / f"{name}.yaml"
        if candidate.is_file():
            return name
    return None


def _validate_zloc_map_pair(config, bundle):
    """Reject a silent 2-D-map / 3-D-prior mismatch before ROS is started."""
    if config.get("mode") != "sim":
        return
    selected = Path(clean(config.get("map"))).stem
    source = _zloc_bundle_source_map(bundle)
    if not selected or not source or selected == source:
        return
    # Only reject when both map assets are present locally.  This avoids
    # imposing a naming convention on externally managed/real-robot bundles.
    if (MAP_ROOT / source / f"{source}.yaml").is_file() and selected in available_maps("sim"):
        raise ValueError(
            f"二维地图与 Z-Localization 先验不匹配：当前选择 {selected}，"
            f"但先验包对应 {source}。请把“地图”改为 {source}，"
            f"或选择与 {selected} 同源的先验包；不能把不同建图结果混用。")

def _gicp_pcd_paths():
    paths = {}
    for folder in (PCD_DIR, MAP_ROOT, *PCD_PKG_REAL_DIRS):
        if not folder.is_dir():
            continue
        for path in folder.glob("*.pcd"):
            try:
                resolved = path.resolve()
            except OSError:
                continue
            if resolved.is_file():
                paths[_rel_asset(resolved)] = resolved
    return paths

def _zloc_bundle_paths():
    bundles = {}
    if not BUNDLE_DIR.is_dir():
        return bundles
    for path in BUNDLE_DIR.iterdir():
        if not path.is_dir():
            continue
        if not (path / "keyframes.txt").is_file():
            continue
        if not (path / "clouds").is_dir() or not (path / "sc_descriptors.bin").is_file():
            continue
        try:
            resolved = path.resolve()
        except OSError:
            continue
        bundles[_rel_asset(resolved)] = resolved
    return bundles

def _scene_zloc_bundle(map_name):
    sim_yaml = MAP_ROOT / map_name / "simulation" / "sim.yaml"
    if not sim_yaml.is_file():
        return ""
    try:
        text = sim_yaml.read_text(encoding="utf-8", errors="ignore")
    except OSError:
        return ""
    match = re.search(r"^zloc_bundle:\s*([^\s#]+)", text, re.M)
    return match.group(1).strip("'\"") if match else ""

def _default_map_pcd(map_name):
    if not map_name:
        return ""
    pcds = _gicp_pcd_paths()
    candidates = [
        PCD_DIR / f"{map_name}_mapframe.pcd",
        PCD_DIR / f"{map_name}.pcd",
        MAP_ROOT / f"{map_name}_mapframe.pcd",
        MAP_ROOT / f"{map_name}.pcd",
    ]
    for folder in PCD_PKG_REAL_DIRS:
        candidates.append(folder / f"{map_name}.pcd")
    for path in candidates:
        try:
            if not path.is_file():
                continue
            rel = _rel_asset(path.resolve())
        except OSError:
            continue
        if rel in pcds:
            return rel
    return ""

def _default_zloc_map(map_name):
    if not map_name:
        return ""
    bundles = _zloc_bundle_paths()
    # 仿真场景可以显式绑定与当前 world.sdf 同源的先验包。优先使用场景绑定，
    # 再回退到同名包，避免 real/sim 两个同名包时调试台悄悄选错。
    scene_bundle = _scene_zloc_bundle(map_name)
    candidates = []
    if scene_bundle:
        candidates.append(scene_bundle)
    if map_name not in candidates:
        candidates.append(map_name)
    for name in candidates:
        try:
            rel = _rel_asset((BUNDLE_DIR / name).resolve())
        except OSError:
            continue
        if rel in bundles:
            return rel
    return ""

def _pcd_labels(values):
    basenames = {}
    for value in values:
        basenames[Path(value).name] = basenames.get(Path(value).name, 0) + 1
    return {value: (Path(value).name if basenames[Path(value).name] == 1 else value) for value in values}

def pcd_options():
    pcd_paths = _gicp_pcd_paths()
    pcd_values = sorted(pcd_paths)
    zloc_paths = _zloc_bundle_paths()
    zloc_values = sorted(zloc_paths)
    maps = sorted(available_maps())
    return {
        "pcds": pcd_values,
        "pcd_labels": _pcd_labels(pcd_values),
        "pcd_defaults": {name: _default_map_pcd(name) for name in maps},
        "zloc_maps": zloc_values,
        "zloc_labels": {value: f"{zloc_paths[value].name}（map.pcd）" for value in zloc_values},
        "zloc_sources": {value: _zloc_bundle_source_map(zloc_paths[value]) for value in zloc_values},
        "zloc_defaults": {name: _default_zloc_map(name) for name in maps},
    }

def _mission_meta(path):
    text = path.read_text(encoding="utf-8", errors="replace")
    data = None
    if yaml is not None:
        try:
            data = yaml.safe_load(text)
        except Exception:
            data = None
    if isinstance(data, dict):
        waypoints = data.get("waypoints")
        count = len(waypoints) if isinstance(waypoints, list) else 0
        frame = clean(data.get("frame_id"), "map").strip() or "map"
    else:
        count = len(re.findall(r"^\s*-\s*(?:\{[^}]*\bx\s*:|\bx\s*:)", text, re.M))
        match = re.search(r"^frame_id:\s*([^\s#]+)", text, re.M)
        frame = match.group(1).strip("'\"") if match else "map"
    return count, frame

def mission_default_pass_through(filename):
    # Path-point execution defaults to continuous traversal. The run dialog still
    # lets the operator explicitly switch back to stop-at-each-point mode.
    return True

def waypoint_missions():
    entries = []
    if MISSION_DIR.is_dir():
        for path in sorted(list(MISSION_DIR.glob("*.yaml")) + list(MISSION_DIR.glob("*.yml"))):
            if not path.is_file():
                continue
            try:
                count, frame = _mission_meta(path)
            except OSError:
                continue
            if count <= 0:
                continue
            entries.append({
                "file": path.name,
                "name": path.stem,
                "count": count,
                "frame_id": frame,
                "default_pass_through": mission_default_pass_through(path.name),
            })
    return entries

def _recommend_mission(entries, map_name):
    if not map_name or not entries:
        return ""
    files = {entry["file"] for entry in entries}
    for suffix in ("waypoints.yaml", "waypoints.yml", "waypoint1.yaml", "waypoint1.yml",
                   "waypoint.yaml", "waypoint.yml"):
        candidate = f"{map_name}_{suffix}"
        if candidate in files:
            return candidate
    return ""

def _refresh_waypoint_locked():
    global waypoint_proc, waypoint_exit_code, waypoint_result
    if waypoint_proc is None:
        return
    rc = waypoint_proc.poll()
    if rc is None:
        return
    waypoint_exit_code = rc
    if waypoint_result in {"stopping", "stopped"}:
        waypoint_result = "stopped"
    elif rc == 0:
        waypoint_result = "completed"
    else:
        waypoint_result = "error"
    waypoint_proc = None

def _waypoint_payload_locked():
    _refresh_waypoint_locked()
    alive = waypoint_proc is not None and waypoint_proc.poll() is None
    if alive:
        state = "stopping" if waypoint_result == "stopping" else "running"
    else:
        state = waypoint_result or "idle"
    error = None
    if state == "error":
        error = (f"航点任务退出（退出码 {waypoint_exit_code}），请查看航点日志"
                 if waypoint_exit_code is not None else "航点任务失败，请查看航点日志")
    return {
        "state": state,
        "pid": waypoint_proc.pid if alive else None,
        "file": waypoint_file,
        "pass_through": waypoint_pass_through,
        "started_at": waypoint_started_at if waypoint_started_at else None,
        "command": shell_display(waypoint_command) if waypoint_command else "",
        "exit_code": waypoint_exit_code,
        "error": error,
        "log_tail": _tail_text(WAYPOINT_LOG, 8000),
    }

def waypoint_status():
    with waypoint_lock:
        return _waypoint_payload_locked()

def waypoint_options():
    entries = waypoint_missions()
    with lock:
        map_name = clean((last_config or {}).get("map"))
    with waypoint_lock:
        _refresh_waypoint_locked()
        running_file = waypoint_file if waypoint_proc is not None else ""
    default = running_file if running_file in {entry["file"] for entry in entries} else ""
    if not default:
        default = _recommend_mission(entries, map_name)
    return {"missions": entries, "default": default, "map": map_name, "running": running_file,
            "maps": {name: next_mission_file(name) for name in sorted(available_maps())}}


def next_mission_file(name):
    for i in range(10000):
        stem = f'{name}_waypoint{i or "s"}'
        if not any(os.path.lexists(MISSION_DIR / (stem + suffix)) for suffix in ('.yaml', '.yml')):
            return stem + '.yaml'
    raise ValueError('该地图的路径点文件编号已用完')


def save_waypoints(c):
    name = clean(c.get('map'))
    if not name or Path(name).name != name or name not in available_maps():
        raise ValueError('请指定已存在的地图')
    rows = c.get('points')
    if not isinstance(rows, list) or not 1 <= len(rows) <= 2000:
        raise ValueError('请录制 1–2000 个路径点')
    points = []
    for row in rows:
        if not isinstance(row, list) or len(row) != 3 or not all(
                type(v) in (int, float) and math.isfinite(v) for v in row):
            raise ValueError('每个路径点必须包含有限的 x、y、yaw')
        points.append(dict(zip(('x', 'y', 'yaw'), (round(v, 6) for v in row))))
    if yaml is None:
        raise ValueError('保存路径点需要安装 PyYAML')
    text = yaml.safe_dump({'frame_id': 'map', 'waypoints': points}, sort_keys=False)
    MISSION_DIR.mkdir(exist_ok=True)
    # 只发布完整文件；并发保存或同名符号链接都不能覆盖已有任务。
    with tempfile.NamedTemporaryFile(mode='w', encoding='utf8', dir=MISSION_DIR) as tmp:
        tmp.write(text)
        tmp.flush()
        with waypoint_lock:
            file = next_mission_file(name)
            os.link(tmp.name, MISSION_DIR / file)
    return {'file': file, 'count': len(points)}


def delete_waypoint(c):
    """Delete one managed mission file without allowing path traversal or symlinks."""
    filename = clean(c.get('file')).strip()
    if not re.fullmatch(r'[A-Za-z0-9_.-]{1,128}\.(?:yaml|yml)', filename):
        raise ValueError('路径点文件名无效')
    path = MISSION_DIR / filename
    try:
        if path.resolve().parent != MISSION_DIR.resolve() or path.is_symlink() or not path.is_file():
            raise ValueError('路径点文件不存在或不是 missions 中的普通文件')
    except OSError:
        raise ValueError('路径点文件不存在或无法访问')
    with waypoint_lock:
        _refresh_waypoint_locked()
        if waypoint_proc is not None and waypoint_file == filename:
            raise ValueError('当前航点任务正在使用该文件，请先停止任务')
        try:
            path.unlink()
        except OSError as exc:
            raise ValueError(f'删除路径点文件失败：{exc}') from exc
    return {'file': filename, 'deleted': True}


def waypoint_capture(action='poll'):
    # 开始时排除旧点；停止前等到下一次快照，避免最后一次点选还没刷盘。
    requested = int(time.time() * 1000)
    data = live_snapshot()
    if action in ('start', 'stop'):
        deadline = time.monotonic() + (3 if action == 'start' else 1.5)
        while data.get('updated', 0) < requested or not data.get('pick_source'):
            if time.monotonic() >= deadline:
                raise ValueError(data.get('error') or '未收到新的教点快照，请检查采集器并核对最后一个点')
            time.sleep(0.1)
            data = live_snapshot()
    if not data.get('pick_source') or time.time() * 1000 - data.get('updated', 0) > 2000:
        raise ValueError(data.get('error') or '等待实时采集器就绪')
    result = {'source': data['pick_source'], 'picks': data['picks'], 'pose': None}
    # 教点取车体导航里程计，不取雷达原点或 Gazebo 世界坐标。
    if not data['active'] or not data.get('odom'):
        return result
    if data.get('launch', {}).get('localization_backend') == 'zloc_backend' and not data.get('loc'):
        return result
    stamp, x, y, yaw, frame = data['odom'][-1][:5]
    age = time.time() * 1000 - data['updated']
    if data['end'] - stamp + age > 800:
        return result
    if frame.lstrip('/') == 'odom' and data.get('correction'):
        if not data.get('tf_static') and (data['tf_age_ms'] is None or data['tf_age_ms'] + age > 1000):
            return result
        _, tx, ty, a = data['correction'][-1][:4]
        x, y = tx + x * math.cos(a) - y * math.sin(a), ty + x * math.sin(a) + y * math.cos(a)
        yaw += a
    elif frame.lstrip('/') != 'map':
        return result
    if data.get('loc'):
        loc = data['loc'][-1]
        if data['end'] - loc[0] + age > 1200 or loc[2] != 'true' or loc[5] == 'true':
            return result
    result['pose'] = [x, y, math.atan2(math.sin(yaw), math.cos(yaw))]
    return result

def start_waypoint_mission(c):
    global waypoint_proc, waypoint_started_at, waypoint_exit_code, waypoint_result
    global waypoint_file, waypoint_pass_through, waypoint_command
    if not isinstance(c, dict):
        raise ValueError("配置必须是 JSON 对象")
    wanted = clean(c.get("file")).strip()
    entries = waypoint_missions()
    match = next((entry for entry in entries if entry["file"] == wanted), None)
    if match is None:
        raise ValueError("路径点文件不存在或不在 missions/ 中")
    pass_through = c.get("pass_through", mission_default_pass_through(match["file"]))
    if not isinstance(pass_through, bool):
        raise ValueError("pass_through 必须是布尔值")
    backtrack_guard = c.get("backtrack_guard", False)
    if not isinstance(backtrack_guard, bool):
        raise ValueError("backtrack_guard 必须是布尔值")
    script = SCRIPT / "start_waypoints.sh"
    if not script.is_file():
        raise ValueError("找不到 start_waypoints.sh")
    target = MISSION_DIR / match["file"]
    argv = [str(script), "--file", str(target)]
    if pass_through:
        argv.append("--pass-through")
        argv.append("--backtrack-guard" if backtrack_guard else "--no-backtrack-guard")
    with waypoint_lock:
        _refresh_waypoint_locked()
        if waypoint_proc is not None:
            raise ValueError("已有航点任务在运行，请先停止或等它结束")
        env = os.environ.copy()
        env["PYTHONUNBUFFERED"] = "1"
        WAYPOINT_LOG.parent.mkdir(parents=True, exist_ok=True)
        try:
            with WAYPOINT_LOG.open("a") as out:
                out.write(f"[{time.strftime('%F %T')}] WAYPOINT START {shell_display(argv)}\n")
                out.flush()
                waypoint_proc = subprocess.Popen(
                    argv, cwd=ROOT, env=env, stdout=out, stderr=subprocess.STDOUT,
                    start_new_session=True)
        except Exception:
            waypoint_result = "error"
            waypoint_exit_code = None
            raise
        waypoint_started_at = time.time()
        waypoint_exit_code = None
        waypoint_result = ""
        waypoint_file = match["file"]
        waypoint_pass_through = pass_through
        waypoint_command = argv
    return waypoint_status()

def stop_waypoint_mission():
    global waypoint_proc, waypoint_result
    with waypoint_lock:
        _refresh_waypoint_locked()
        proc_ = waypoint_proc
        if proc_ is None:
            return _waypoint_payload_locked()
        waypoint_result = "stopping"
    for sig, wait_seconds in ((signal.SIGINT, 5), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
        try:
            os.killpg(proc_.pid, sig)
        except ProcessLookupError:
            break
        try:
            proc_.wait(timeout=wait_seconds)
            break
        except subprocess.TimeoutExpired:
            continue
    with waypoint_lock:
        _refresh_waypoint_locked()
        if waypoint_proc is not None:
            waypoint_result = "error"
    return waypoint_status()

def _stop_waypoint_on_exit():
    try:
        stop_waypoint_mission()
    except Exception:
        pass

atexit.register(_stop_waypoint_on_exit)

def behavior_trees():
    names = set()
    referenced = set()
    import xml.etree.ElementTree as ET

    for d in (
        ROOT / "install/srm27_behavior/share/srm27_behavior/decision_trees",
        ROOT / "src/decision/backend/srm27_behavior/decision_trees",
    ):
        if d.is_dir():
            for path in d.glob("*.xml"):
                try:
                    root = ET.parse(path).getroot()
                except (ET.ParseError, OSError):
                    continue
                names.update(
                    tree.get("ID") for tree in root.findall("BehaviorTree")
                    if tree.get("ID"))
                referenced.update(
                    subtree.get("ID") for subtree in root.iter("SubTree")
                    if subtree.get("ID"))
    return sorted(name for name in names - referenced if not name.startswith("Sub_"))

def _model_geometry(c):
    # 启动服务不依赖 ROS 环境；直接复用描述包中的 YAML 和描述子校验。
    description = str(ROOT / "src/simulation/srm27_robot_description")
    if description not in sys.path:
        sys.path.insert(0, description)
    from srm27_robot_description import load_geometry

    return load_geometry(model=c.get("robot_model", "legacy"), real=c["mode"] == "real",
                         dongshao_mode=c.get("dongshao_mode") or "normal")


def _real_imu_mount_height(c):
    """按实车建图 launch 的 URDF 与 Point-LIO 外参计算 livox_imu 高度。

    Z-Localization 实车里程计的 body frame 是 livox_imu。未标定车模不能用
    雷达外壳高度代替 IMU 高度，计算方式需与 nav2_stack_launch 保持一致。
    """
    helper_dir = ROOT / "src/bringup/srm27_nav_tools/scripts"
    if str(helper_dir) not in sys.path:
        sys.path.insert(0, str(helper_dir))
    from srm_robot_description import build_description, lidar_mounting

    params_file = ROOT / "src/bringup/srm27_nav_bringup/config/real/mapping_params.yaml"
    robot_xml, _ = build_description(
        str(params_file), "", "", robot_model=c.get("robot_model", "legacy"),
        dongshao_mode=c.get("dongshao_mode") or "normal", gimbal_is_root=True)
    import xml.etree.ElementTree as ET
    robot = ET.fromstring(robot_xml)
    return float(lidar_mounting(robot, "base_link", "livox_imu")["xyz"][2])


def validate_model_prior(c, bundle):
    geometry = _model_geometry(c)
    from srm27_robot_description import check_prior_height, scan_context_height
    real = c["mode"] == "real"
    if real and "real_scan_context_height" not in geometry["lidar"]:
        # 未标定的实车需在 ROS 启动时结合实际 livox_imu TF 校验。
        return
    check_prior_height(bundle, scan_context_height(geometry, real=real))


def selected_backend(c):
    if not c.get("backend_enabled", True):
        return "none"
    zlio = c.get("localization_mode", "lio") == "lio" and c.get("localization_frontend", "zlio") == "zlio"
    return clean(c.get("localization_backend"), "zloc_backend" if zlio else "none")


def supports_disturbance(c):
    return (c.get("mode") == "sim" and c.get("task") == "navigation"
            and c.get("localization_mode", "lio") == "lio"
            and c.get("localization_frontend", "zlio") == "zlio"
            and selected_backend(c) == "zloc_backend"
            and c.get("backend_optimization") in ("prior", "prior_loop")
            and not c.get("zloc_prior_initialization_only"))


def obstacle_seed(c):
    seed = c.get("obstacle_seed")
    if "obstacle_seed" not in c:
        try:
            seed = int(os.environ.get("SRM27_OBSTACLE_SEED", "2700"))
        except ValueError:
            raise ValueError("SRM27_OBSTACLE_SEED 必须是整数") from None
    # The other four cars use consecutive unsigned 32-bit seeds.
    if type(seed) is not int or not 0 <= seed <= 2**32 - 5:
        raise ValueError("障碍车种子必须是 0 至 4294967291 的整数")
    return seed


def validate(c):
    if not isinstance(c, dict): raise ValueError("配置必须是 JSON 对象")
    if c.get("robot_model", "legacy") not in ROBOT_MODELS: raise ValueError("机器人模型不支持")
    if c.get("robot_model") == "dongshao" and c.get("dongshao_mode", "normal") not in {"normal", "passage"}:
        raise ValueError("洞哨姿态只能是 normal 或 passage")
    mode, task = clean(c.get("mode")), clean(c.get("task"))
    if mode not in {"sim", "real"}: raise ValueError("mode 只能是 sim 或 real")
    if task not in {"mapping", "navigation"}: raise ValueError("task 只能是 mapping 或 navigation")
    world = clean(c.get("world")).strip()
    if mode == "real" and world:
        raise ValueError("Gazebo 世界只适用于仿真")
    if world and world not in available_worlds():
        raise ValueError(f"仿真世界不在允许列表: {world}")
    map_name = clean(c.get("map"))
    fixture = c.get("ul_sim_referee", False)
    route = c.get("ul_route", "bypass")
    ul = task == "navigation" and c.get("behavior") is True and clean(c.get("behavior_tree"), map_name) == "rmul_2027"
    if not isinstance(fixture, bool) or route not in ("passage", "bypass"):
        raise ValueError("仿真裁判必须是布尔值，UL 路线只能是 passage 或 bypass")
    if fixture and (not ul or mode != "sim"):
        raise ValueError("仿真裁判仅支持 UL 仿真导航")
    if "ul_route" in c and not ul:
        raise ValueError("UL 路线仅支持 rmul_2027 决策")
    if ul:
        if mode == "sim" and (map_name != "rmul_2027" or world not in ("", map_name)):
            raise ValueError("UL 决策需要 RMUL 2027 配套的仿真世界和地图")
        if route == "passage" and (c.get("robot_model") != "dongshao" or c.get("dongshao_mode", "normal") != "normal"):
            raise ValueError("UL 过洞需要常态洞哨")
    delay = c.get("delay_first_match", False)
    if not isinstance(delay, bool) or (delay and not (
            ul and fixture and supports_disturbance(c) and c.get("robot_model") == "dongshao")):
        raise ValueError("延迟首次匹配测试仅支持带模拟裁判的 UL 洞哨仿真和 ZLIO 持续先验")
    disturb = c.get("disturb_localization_on_start", False)
    if not isinstance(disturb, bool):
        raise ValueError("启动随机定位扰动必须是布尔值")
    if disturb and not supports_disturbance(c):
        raise ValueError("随机定位扰动仅支持仿真导航和 ZLIO + Z-Localization 持续先验定位")
    dynamic_obstacles = c.get("dynamic_obstacles", False)
    if not isinstance(dynamic_obstacles, bool):
        raise ValueError("随机障碍开关必须是布尔值")
    if dynamic_obstacles and (mode != "sim" or task != "navigation" or
                              map_name not in DYNAMIC_OBSTACLE_MAPS or world != map_name):
        raise ValueError("随机障碍适用于 RMUL / RMUC 2027 仿真，地图和世界应一致")
    if dynamic_obstacles:
        if clean(c.get("obstacle_profile", "classic")) not in OBSTACLE_PROFILES:
            raise ValueError("未知障碍车配置")
        obstacle_seed(c)
    elif "obstacle_profile" in c or "obstacle_seed" in c:
        raise ValueError("请先启用随机障碍车")
    frontend = clean(c.get("localization_frontend"), "zlio")
    if frontend not in FRONTENDS: raise ValueError("定位前端不支持")
    mapping_frontend = clean(c.get("mapping_frontend"), "point_lio" if task == "mapping" and mode == "sim" else frontend)
    if mapping_frontend not in FRONTENDS: raise ValueError("建图点云前端不支持")
    if task == "mapping":
        if mode == "real":
            name = clean(c.get("mapping_name"), map_name).strip()
            if not name or not re.fullmatch(r"[A-Za-z0-9_.-]+", name):
                raise ValueError("建图会话名只能包含字母/数字/下划线/点/短横线")
        else:
            # Gazebo 世界可选。留空时交给启动脚本使用默认世界。
            pass
        return c
    if map_name not in available_maps(mode):
        raise ValueError(f"地图不在允许列表: {map_name or '(空)'}")
    locmode = clean(c.get("localization_mode"), "lio")
    if locmode not in {"ground_truth", "lio"}: raise ValueError("定位模式不支持")
    backend = selected_backend(c)
    if backend not in BACKENDS: raise ValueError("定位后端不支持")
    optimization = clean(c.get("backend_optimization"), "none")
    if optimization not in OPTIMIZATIONS: raise ValueError("后端优化选项不支持")
    if backend != "zloc_backend" and optimization != "none":
        raise ValueError("只有 Z-Localization backend 支持这些后端优化选项")
    if locmode == "ground_truth":
        if mode == "real": raise ValueError("真值定位只适用于仿真")
        if backend != "none": raise ValueError("Gazebo 真值定位不能同时启用定位后端")
    elif backend == "small_gicp":
        if frontend != "point_lio":
            raise ValueError("small_gicp 需要 Point-LIO 前端，请切换定位前端")
        if resolve_prior_pcd(c.get("prior_pcd")) is None:
            raise ValueError("small_gicp 需要选择一个存在的先验 PCD")
    elif backend == "zloc_backend":
        if frontend != "zlio":
            raise ValueError("Z-Localization backend 当前要求 ZLIO 前端")
        if optimization in {"prior", "prior_loop"}:
            bundle = resolve_zloc_map(c.get("zloc_prior_map"))
            if bundle is None:
                raise ValueError(
                    "Z-Localization 先验约束需要选择有效的先验地图包"
                    "（目录需含 keyframes.txt、clouds/、sc_descriptors.bin）")
            validate_model_prior(c, bundle)
            _validate_zloc_map_pair(c, bundle)
    planner = clean(c.get("planner_frontend"), "yastar")
    if planner not in PLANNERS: raise ValueError("规划前端不支持")
    if clean(c.get("planner_backend"), "minimum_snap") not in SMOOTHERS: raise ValueError("规划后端不支持")
    controller = clean(c.get("controller"), "minco_mpc")
    if controller not in CONTROLLERS: raise ValueError("控制器不支持")
    if mode == "sim" and controller == "pid_pursuit":
        raise ValueError("当前仿真入口没有 PID Pursuit 控制器，请改用 MINCO + MPC")
    if mode == "real" and controller == "pid_pursuit" and planner == "yastar":
        raise ValueError("实车 PID Pursuit（Omni 旧链）不支持 YAstar，请把规划前端改为 Theta*")
    if c.get("behavior", False):
        tree = clean(c.get("behavior_tree"), map_name)
        if tree == "test_rmul_avoidance" and (
                mode != "sim" or map_name not in DYNAMIC_OBSTACLE_MAPS or world not in ("", map_name)
                or c.get("robot_model") != "dongshao"
                or c.get("dongshao_mode", "normal") != "normal"):
            raise ValueError("test_rmul_avoidance 仅适用于 RMUL / RMUC 2027 常态洞哨仿真")
        if tree not in behavior_trees():
            raise ValueError("请选择一个可用的决策行为树")
    return c

def build_command(c):
    validate(c)
    mode, task = c["mode"], c["task"]
    common = ["--robot-model", c.get("robot_model", "legacy")]
    if c.get("robot_model") == "dongshao":
        common += ["--dongshao-mode", c.get("dongshao_mode") or "normal"]
    world = clean(c.get("world")).strip()
    if mode == "sim":
        common.append("--gui" if c.get("gazebo_gui", True) else "--no-gui")
    if task == "mapping":
        name = clean(c.get("mapping_name"), clean(c.get("map"), "mapping"))
        if mode == "sim":
            mapping_frontend = clean(c.get("mapping_frontend"), "point_lio")
            argv = [str(SCRIPT / "start_sim_slam.sh")]
            if world:
                argv += ["-w", world]
            argv += ["--lio-frontend", mapping_frontend]
            if not c.get("rviz", True): argv.append("--no-rviz")
        else:
            argv = [str(SCRIPT / "start_real_slam.sh"), "--lio-frontend",
                    clean(c.get("mapping_frontend"), c.get("localization_frontend", "zlio")), "--name", name]
            if not c.get("rviz", True): argv.append("--no-rviz")
            if not c.get("start_chassis", False): argv.append("--no-chassis")
            if c.get("record_bag"): argv += ["--record-bag"]
            if c.get("save_pcd"): argv += ["--save-pcd"]
        return argv + common
    sim = mode == "sim"
    argv = [str(SCRIPT / ("start_sim_nav.sh" if sim else "start_real_nav.sh")), "-m", c["map"]]
    if c.get("dynamic_obstacles", False):
        argv += ["--dynamic-obstacles", "--obstacle-profile", c.get("obstacle_profile", "classic"),
                 "--obstacle-seed", str(obstacle_seed(c))]
    if sim:
        # 显式选择 Gazebo 世界时透传 -w。调试台选择“无”时不加 -w，交给启动脚本处理。
        # 未带 world 字段的旧 API 调用继续沿用保存地图时记录的配套世界。
        world = clean(c.get('world')).strip()
        if world:
            argv += ['-w', world]
        elif "world" not in c:
            # 自定义图名没有同名 Gazebo 世界时，沿用建图场地的配套世界。
            inferred_world = _mapping_source(c['map']).get('world')
            if inferred_world and inferred_world not in available_worlds():
                raise ValueError(f'找不到建图时的仿真世界：{inferred_world}')
            if inferred_world:
                argv += ['-w', inferred_world]
                scene = MAP_ROOT / inferred_world / 'simulation/sim.yaml'
                if scene.is_file():
                    argv += ['--sim-config', str(scene)]
    locmode = c.get("localization_mode", "lio")
    frontend = c.get("localization_frontend", "zlio")
    backend = selected_backend(c)
    optimization = c.get("backend_optimization", "none")
    if locmode == "ground_truth":
        # 真值模式不启动 LIO，也不能带 --lio-frontend（start_sim_nav.sh 直接拒绝）。
        argv += ["--ground-truth"]
    elif backend == "small_gicp":
        prior_pcd = resolve_prior_pcd(c.get("prior_pcd"))
        if prior_pcd is None:
            raise ValueError("small_gicp 需要选择一个存在的先验 PCD")
        argv += ["--prior-pcd", str(prior_pcd)]
        if sim:
            # --gicp 与 --lio/--lio-frontend 互斥，脚本会按 gicp 回退到 Point-LIO。
            argv += ["--gicp"]
        else:
            # 实车脚本默认定位于 zlio，--reloc 必须显式配 Point-LIO。
            argv += ["--reloc", "--lio-frontend", "point_lio"]
    elif backend == "zloc_backend":
        argv += ["--lio", "--lio-frontend", "zlio", "--zloc-backend"]
        if optimization in {"prior", "prior_loop"}:
            zloc_map = resolve_zloc_map(c.get("zloc_prior_map"))
            if zloc_map is None:
                raise ValueError(
                    "Z-Localization 先验约束需要选择有效的先验地图包"
                    "（目录需含 keyframes.txt、clouds/、sc_descriptors.bin）")
            argv += ["--zloc-prior", "--zloc-map", str(zloc_map)]
            # 允许调试台在保留先验开关的同时只用先验建立初始 map->odom。
            # 运动阶段由 ZLIO 连续传播，避免仿真场景与三维先验细节不完全一致时
            # 先验周期性重定位到错误关键帧。回环开关仍按 optimization 单独透传。
            if c.get("zloc_prior_initialization_only", False):
                argv.append("--zloc-prior-once")
        if optimization in {"loop", "prior_loop"}: argv += ["--zloc-loop"]
        if optimization == "uwb": argv += ["--zloc-uwb"]
    else:
        argv += ["--lio", "--lio-frontend", frontend]
    if not sim:
        argv += ["--controller", "omni" if c.get("controller") == "pid_pursuit" else "minco"]
        if c.get("rviz", True):
            # 调试台明确使用工作区配置，避免已安装的旧 RViz 视角覆盖源码修正。
            argv += ["--rviz-config", str(
                ROOT / "src/bringup/srm27_nav_bringup/rviz/nav2_default_view.rviz")]
    argv += ["--yastar-planner" if c.get("planner_frontend", "yastar") == "yastar" else "--no-yastar-planner"]
    argv += ["--minisnap-smoother" if c.get("planner_backend", "minimum_snap") == "minimum_snap" else "--no-minisnap-smoother"]
    if not c.get("behavior", False):
        argv += ["--no-behavior"]
    else:
        tree = clean(c.get("behavior_tree"), c["map"])
        argv += (["--test-behavior", tree] if tree.startswith("test_")
                 else ["--behavior", tree])
        if tree == "rmul_2027":
            argv += ["--ul-route", c.get("ul_route", "bypass")]
            if c.get("ul_sim_referee"):
                argv.append("--ul-sim-referee")
    if not c.get("rviz", True): argv += ["--no-rviz"]
    if not sim:
        argv.append("--chassis" if c.get("start_chassis", True) is True else "--no-chassis")
        if not c.get("joy", False): argv += ["--no-joy"]
    return argv + common

def shell_display(argv): return " ".join(shlex.quote(x) for x in argv)

def _group_alive(pgid):
    try:
        os.killpg(pgid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    # killpg(0) includes zombies. If the host exited, look for a live member
    # before reporting a failed stop or blocking the next launch.
    try:
        if os.getpgid(pgid) == pgid:
            read_stat(pgid)
            return True
    except (ProcessLookupError, FileNotFoundError):
        pass
    except (OSError, IndexError, ValueError):
        return True
    with os.scandir('/proc') as entries:
        for entry in entries:
            if not entry.name.isdecimal():
                continue
            try:
                if os.getpgid(int(entry.name)) == pgid:
                    read_stat(int(entry.name))
                    return True
            except (ProcessLookupError, FileNotFoundError):
                continue
            except (OSError, IndexError, ValueError):
                return True
    return False

def _running_locked():
    return proc is not None and _group_alive(proc.pid)

def _refresh_locked():
    """回收启动脚本进程；direct 模式下脚本可能先退出而把节点留在同一进程组里。"""
    global proc, proc_exit_code, last_result, mapping_ended
    if proc is None: return
    rc = proc.poll()
    if rc is not None:
        proc_exit_code = rc
        if not _group_alive(proc.pid):
            proc = None
            if mapping_dir:
                mapping_ended = time.time()
            if rc != 0 and last_result not in {"stopped", "stopping"}:
                last_result = "error"

def _tail_text(path, max_bytes=12000):
    if not path.is_file(): return ""
    try:
        with path.open("rb") as f:
            size = f.seek(0, os.SEEK_END)
            f.seek(max(0, size - max_bytes))
            data = f.read()
    except OSError:
        return ""
    return data.decode("utf-8", errors="replace")

def status():
    with lock:
        _refresh_locked()
        alive = _running_locked()
        if last_result == "stopping":
            state = "stopping"
        elif last_result == "cleanup_failed":
            state = "error"
        elif alive:
            state = "error" if (proc_exit_code not in (None, 0) and last_result != "stopped") else "running"
        elif last_result == "error":
            state = "error"
        else:
            state = "stopped"
        error = None
        if last_result == "cleanup_failed":
            error = "清理失败，请查看终端日志"
        elif state == "error":
            error = f"启动失败（退出码 {proc_exit_code}），请查看终端日志" if proc_exit_code is not None else "启动失败，请查看终端日志"
        return {"state": state, "pid": proc.pid if alive else None,
                "started_at": proc_started if alive else None, "command": shell_display(last_command),
                "disturbance_session": disturbance_session if state == "running" else None,
                "ul_session": ul_control.name if state == "running" and ul_control else None,
                "config": last_config, "log_tail": _tail_text(LOG), "error": error,
                "exit_code": proc_exit_code, "mapping_session": mapping_dir.name if mapping_dir else None,
                "mapping_cloud": bool(mapping_dir and (alive or (mapping_dir / "scans.pcd").is_file()))}

# 启动、停止、清理和导出互斥。不能在等前端退出写 PCD 时让另一个请求切换任务。
launch_operation = threading.RLock()
mapping_dir = None
mapping_ended = None


def _launch_operation(fn):
    @functools.wraps(fn)
    def run(*args, **kwargs):
        if not launch_operation.acquire(blocking=False):
            raise ValueError("正在启停、保存建图或转换先验包，请等待操作完成")
        try:
            return fn(*args, **kwargs)
        finally:
            launch_operation.release()
    return run


def _export_grid(name, directory, config):
    # 采集器原子写入未经抽稀的 OccupancyGrid。仅接受本次建图的命名空间和时间段，
    # 因此正常停止后也能导出最后一帧，且不会把上一场的地图误存为新地图。
    grid = _read_json_file(LIVE_MAP) or {}
    stamp = grid.get("version", 0) / 1000
    namespace = os.environ.get("ROBOT_NS", "red_standard_robot1").strip("/")
    grid_namespace = grid.get("namespace", "")
    # 实车根命名空间通常为空，仿真才使用 ROBOT_NS（例如 red_standard_robot1）。
    namespace_ok = grid_namespace == namespace or (config.get("mode") == "real" and not grid_namespace)
    if (stamp < proc_started or stamp > (mapping_ended or time.time())
            or not namespace_ok or grid.get("frame") != "map"):
        raise ValueError("还没有本次建图的 /map 数据，请等 RViz 出现地图后再试")
    w, h, res, origin = grid["w"], grid["h"], grid["res"], grid["a"]
    data = base64.b64decode(grid["values_b64"], validate=True)
    if (w <= 0 or h <= 0 or len(data) != w * h or len(origin) != 3 or res <= 0
            or not all(map(math.isfinite, [res, *origin])) or data.count(255) == len(data)):
        raise ValueError("本次栅格地图无效或全为未知区域，未保存")
    # OccupancyGrid 从左下角开始，PGM 从左上角开始；未知区域为灰色。
    shades = bytes(254 if v <= 25 else 0 if 65 <= v <= 100 else 205 for v in range(256))
    pixels = data.translate(shades)
    # 重新加载 PGM 时灰度 205 对应占用率 50/255。阈值需低于它，才能保留未知格。
    meta = {"image": f"{name}.pgm", "mode": "trinary", "resolution": res,
            "origin": origin, "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.196}
    # 同一文件系统先写好两个文件，再一次性发布目录。
    with tempfile.TemporaryDirectory(dir=MAP_ROOT) as tmp:
        pgm, config_path = Path(tmp) / f"{name}.pgm", Path(tmp) / f"{name}.yaml"
        with pgm.open("wb") as f:
            f.write(f"P5\n{w} {h}\n255\n".encode("ascii"))
            for row in reversed(range(h)):
                f.write(pixels[row*w:(row+1)*w])
        config_path.write_text(yaml.safe_dump(meta, sort_keys=False, allow_unicode=True), encoding="utf-8")
        source = dict(mode=config.get('mode', 'sim'), world=config.get('world') or config.get('map'),
                      robot_model=config.get('robot_model', 'legacy'),
                      dongshao_mode=config.get('dongshao_mode') or 'normal',
                      mapping_frontend=config.get('mapping_frontend', 'point_lio'))
        if 'map_from_odom' in grid:
            source['map_from_odom'] = grid['map_from_odom']
        (Path(tmp) / 'nav_debug.json').write_text(json.dumps(source, ensure_ascii=False), encoding='utf-8')
        Path(tmp).rename(directory)
    return [f"maps/{name}/{file.name}" for file in (pgm, config_path)]


def _check_binary_pcd(path):
    # 两个前端均写 binary PCD。仅检查头部和长度，不把大点云读进服务进程。
    with path.open("rb") as stream:
        fields = {}
        while stream.tell() < 4096:
            parts = stream.readline(1024).split()
            if not parts:
                break
            if parts[:2] == [b"#", b"frame:"]:
                fields[b"frame:"] = parts[2:]
            fields[parts[0]] = parts[1:]
            if parts[0] == b"DATA":
                break
        sizes = list(map(int, fields.get(b"SIZE", [])))
        counts = list(map(int, fields.get(b"COUNT", [1] * len(sizes))))
        points = int(fields.get(b"POINTS", [0])[0])
        stride = sum(a*b for a, b in zip(sizes, counts))
        if (fields.get(b"DATA") != [b"binary"] or points <= 0 or stride <= 0
                or len(sizes) != len(counts) or not {b"x", b"y", b"z"}.issubset(fields.get(b"FIELDS", []))
                or stream.tell() + points * stride != os.fstat(stream.fileno()).st_size):
            raise ValueError("点云数据不完整，请检查建图前端日志")
        return fields


def _mapping_name(value):
    name = clean(value).strip()
    if not re.fullmatch(r"[\w-]{1,64}", name) or name == "pcd" or name.startswith("-"):
        raise ValueError("请填写 1–64 位地图名（中文、字母、数字、下划线、短横线；不能以 - 开头或使用 pcd）")
    return name


def _passage_map_path(value):
    """Resolve a workspace map for the passage annotator.

    The browser only needs maps saved below ``maps/<name>/``.  Keep this
    separate from the launch map resolver so the annotator cannot read or
    write an arbitrary path supplied by a browser request.
    """
    name = _mapping_name(value)
    directory = MAP_ROOT / name
    yaml_path = directory / f"{name}.yaml"
    if (not yaml_path.is_file() or yaml_path.is_symlink() or
            directory.is_symlink()):
        raise ValueError(f"地图 {name} 不存在本地 YAML")
    return name, yaml_path


def _pgm_token(data, index):
    """Read one PGM header token, skipping whitespace and comments."""
    length = len(data)
    while index < length:
        byte = data[index]
        if byte in b" \t\r\n":
            index += 1
            continue
        if byte == ord('#'):
            end = data.find(b'\n', index)
            index = length if end < 0 else end + 1
            continue
        break
    start = index
    while index < length and data[index] not in b" \t\r\n#":
        index += 1
    if start == index:
        raise ValueError("PGM 文件头不完整")
    return data[start:index], index


def _read_pgm(path):
    """Read the 8-bit P5/P2 map image without loading an image library."""
    raw = path.read_bytes()
    magic, index = _pgm_token(raw, 0)
    if magic not in (b"P5", b"P2"):
        raise ValueError("地图图片必须是 PGM P5/P2 格式")
    width, index = _pgm_token(raw, index)
    height, index = _pgm_token(raw, index)
    maximum, index = _pgm_token(raw, index)
    try:
        width, height, maximum = int(width), int(height), int(maximum)
    except ValueError as exc:
        raise ValueError("PGM 尺寸无效") from exc
    if width <= 0 or height <= 0 or not 0 < maximum <= 255:
        raise ValueError("仅支持 8 位有效 PGM 地图")
    if magic == b"P5":
        # Consume the one delimiter after maxval.  Skipping arbitrary
        # whitespace here would eat a legitimate first pixel whose value is
        # itself 0x0a, 0x20, etc.
        if index >= len(raw) or raw[index] not in b" \t\r\n":
            raise ValueError("PGM 像素数据缺少头部分隔符")
        delimiter = raw[index]
        index += 1
        if delimiter == ord('\r') and index < len(raw) and raw[index] == ord('\n'):
            index += 1
        expected = width * height
        values = raw[index:index + expected]
        if len(values) != expected:
            raise ValueError("PGM 像素数据不完整")
    else:
        values = bytearray()
        while index < len(raw) and len(values) < width * height:
            token, index = _pgm_token(raw, index)
            try:
                value = int(token)
            except ValueError as exc:
                raise ValueError("PGM 像素数据无效") from exc
            if not 0 <= value <= maximum:
                raise ValueError("PGM 像素超出范围")
            values.append(value)
        if len(values) != width * height:
            raise ValueError("PGM 像素数据不完整")
    if maximum != 255:
        values = bytes(round(value * 255 / maximum) for value in values)
    return width, height, bytes(values)


def passage_map_options():
    options = []
    for name in sorted(_maps_in_workspace()):
        try:
            _, yaml_path = _passage_map_path(name)
            meta = yaml.safe_load(yaml_path.read_text(encoding="utf-8")) if yaml else None
            image_name = clean(meta.get("image")) if isinstance(meta, dict) else ""
            image = (yaml_path.parent / image_name).resolve()
            if (not image.is_file() or image.parent != yaml_path.parent.resolve() or
                    image.suffix.lower() != ".pgm"):
                continue
            semantic_path = yaml_path.parent / "semantic_map.yaml"
            options.append({"name": name, "profile": (yaml_path.parent / "passage_profile.yaml").is_file(),
                            "semantic": semantic_path.is_file() and not semantic_path.is_symlink()})
        except (OSError, ValueError, TypeError, AttributeError):
            continue
    return options


def passage_geometry_defaults():
    """Return the relative geometry reused by the RMUL passage calibrator."""
    scene_path = MAP_ROOT / "rmul_2027" / "simulation" / "sim.yaml"
    try:
        scene = yaml.safe_load(scene_path.read_text(encoding="utf-8"))
        row = scene["passage_model"][0]
        ax, ay, bx, by, width, wall_begin, wall_end, portal_begin, portal_end = row
        length = math.hypot(float(bx) - float(ax), float(by) - float(ay))
        return {
            "length": length,
            # The preview must use the same measured side-wall half width as
            # calibrate_rmul_passages.py.  The model width is retained for
            # reference, while the box drawn on the map follows the actual
            # wall projection used when the profile is generated.
            "half_width": float(scene.get("passage_static_half_width", width)),
            "model_half_width": float(width),
            "wall_begin": float(wall_begin),
            "wall_end": float(wall_end),
            "portal_begin": float(portal_begin),
            "portal_end": float(portal_end),
            "portal_center": 0.5 * (float(portal_begin) + float(portal_end)),
            "static_half_width": float(scene.get("passage_static_half_width", width)),
        }
    except (OSError, KeyError, IndexError, TypeError, ValueError, yaml.YAMLError) as exc:
        raise ValueError("找不到洞位预览所需的通道尺寸") from exc


def passage_map(value):
    if yaml is None:
        raise ValueError("洞位标注需要 PyYAML，请先安装 python3-yaml")
    name, yaml_path = _passage_map_path(value)
    meta = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    if not isinstance(meta, dict):
        raise ValueError("地图 YAML 不是对象")
    image_name = clean(meta.get("image"))
    image = (yaml_path.parent / image_name).resolve()
    if (not image.is_file() or image.parent != yaml_path.parent.resolve() or
            image.suffix.lower() != ".pgm"):
        raise ValueError("地图 YAML 必须引用同目录 PGM")
    width, height, values = _read_pgm(image)
    origin = meta.get("origin", [0.0, 0.0, 0.0])
    if not isinstance(origin, list) or len(origin) != 3:
        raise ValueError("地图 origin 无效")
    try:
        origin = [float(value) for value in origin]
    except (TypeError, ValueError) as exc:
        raise ValueError("地图 origin 无效") from exc
    if not all(math.isfinite(value) for value in origin):
        raise ValueError("地图 origin 无效")
    try:
        resolution = float(meta.get("resolution", 0.0))
    except (TypeError, ValueError) as exc:
        raise ValueError("地图分辨率无效") from exc
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError("地图分辨率无效")
    semantic_path = yaml_path.parent / "semantic_map.yaml"
    if semantic_path.is_symlink():
        raise ValueError("semantic_map.yaml 是符号链接，拒绝读取")
    if semantic_path.exists() and not semantic_path.is_file():
        raise ValueError("semantic_map.yaml 不是普通文件")
    semantic = (load_semantic_map(semantic_path, width, height, resolution, origin)
                if semantic_path.is_file() else {"frame_id": "map", "zones": []})
    return {
        "name": name,
        "width": width,
        "height": height,
        "resolution": resolution,
        "origin": origin,
        "negate": int(meta.get("negate", 0)),
        "values_b64": base64.b64encode(values).decode("ascii"),
        "profile": (yaml_path.parent / "passage_profile.yaml").is_file(),
        "semantic": semantic,
        "geometry": passage_geometry_defaults(),
    }


def _semantic_number(value, message):
    if isinstance(value, bool):
        raise ValueError(message)
    try:
        number = float(value)
    except (OverflowError, TypeError, ValueError) as exc:
        raise ValueError(message) from exc
    if not math.isfinite(number):
        raise ValueError(message)
    return number


def _semantic_local(x, y, resolution, origin):
    ox, oy, yaw = origin
    dx, dy = x - ox, y - oy
    c, s = math.cos(yaw), math.sin(yaw)
    return ((c * dx + s * dy) / resolution, (-s * dx + c * dy) / resolution)


def _normalize_semantic_map(value, width, height, resolution, origin):
    if not isinstance(value, dict):
        raise ValueError("语义地图必须是对象")
    frame_id = value.get("frame_id", "map")
    if not isinstance(frame_id, str) or frame_id.strip() != "map" or len(frame_id) > 128:
        raise ValueError("语义地图必须使用 map 坐标系")
    zones = value.get("zones")
    if not isinstance(zones, list) or len(zones) > 128:
        raise ValueError("语义地图 zones 必须是最多 128 个区域的列表")
    normalized, codes = [], set()
    for index, row in enumerate(zones, 1):
        if not isinstance(row, dict):
            raise ValueError(f"第 {index} 个语义区格式无效")
        code, zone_type = row.get("code"), row.get("type", "")
        if not isinstance(code, str) or not re.fullmatch(r"[\w-]{1,64}", code, re.UNICODE):
            raise ValueError(f"第 {index} 个语义区 code 无效")
        if code in codes:
            raise ValueError(f"语义区 code 重复：{code}")
        codes.add(code)
        if not isinstance(zone_type, str) or len(zone_type) > 64:
            raise ValueError(f"第 {index} 个语义区 type 无效")
        max_spin = _semantic_number(row.get("max_spin", 5.0), f"第 {index} 个语义区 max_spin 无效")
        if not 0.0 <= max_spin <= 20.0:
            raise ValueError(f"第 {index} 个语义区 max_spin 必须在 0–20 rad/s")
        polygon = row.get("polygon")
        if not isinstance(polygon, list) or not 3 <= len(polygon) <= 256:
            raise ValueError(f"第 {index} 个语义区需要 3–256 个多边形顶点")
        points, local_points = [], []
        for point in polygon:
            if not isinstance(point, (list, tuple)) or len(point) < 2:
                raise ValueError(f"第 {index} 个语义区顶点格式无效")
            x = _semantic_number(point[0], f"第 {index} 个语义区坐标无效")
            y = _semantic_number(point[1], f"第 {index} 个语义区坐标无效")
            u, v = _semantic_local(x, y, resolution, origin)
            if not (-1e-6 <= u <= width + 1e-6 and -1e-6 <= v <= height + 1e-6):
                raise ValueError(f"第 {index} 个语义区顶点位于地图外")
            points.append([x, y])
            local_points.append((u, v))
        area = sum(local_points[i][0] * local_points[(i + 1) % len(local_points)][1]
                   - local_points[(i + 1) % len(local_points)][0] * local_points[i][1]
                   for i in range(len(local_points)))
        if abs(area) < 1e-6:
            raise ValueError(f"第 {index} 个语义区面积为零")
        normalized.append({"code": code, "type": zone_type, "max_spin": max_spin, "polygon": points})
    return {"frame_id": "map", "zones": normalized}


def load_semantic_map(path, width, height, resolution, origin):
    if yaml is None:
        raise ValueError("语义区标注需要 PyYAML，请先安装 python3-yaml")
    if path.is_symlink():
        raise ValueError("semantic_map.yaml 是符号链接，拒绝读取")
    try:
        value = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    except (OSError, yaml.YAMLError) as exc:
        raise ValueError("semantic_map.yaml 无法读取") from exc
    return _normalize_semantic_map(value, width, height, resolution, origin)


def save_semantic_map(request):
    if yaml is None:
        raise ValueError("语义区标注需要 PyYAML，请先安装 python3-yaml")
    name, yaml_path = _passage_map_path(request.get("map"))
    meta = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    if not isinstance(meta, dict):
        raise ValueError("地图 YAML 不是对象")
    image = (yaml_path.parent / clean(meta.get("image"))).resolve()
    width, height, _ = _read_pgm(image)
    origin_value = meta.get("origin", [0.0, 0.0, 0.0])
    if not isinstance(origin_value, (list, tuple)) or len(origin_value) != 3:
        raise ValueError("地图 origin 无效")
    origin = [_semantic_number(v, "地图 origin 无效") for v in origin_value]
    resolution = _semantic_number(meta.get("resolution", 0.0), "地图分辨率无效")
    if len(origin) != 3 or resolution <= 0:
        raise ValueError("地图 origin 或分辨率无效")
    semantic = _normalize_semantic_map(request.get("semantic"), width, height, resolution, origin)
    target = yaml_path.parent / "semantic_map.yaml"
    overwrite = request.get("overwrite") is True
    if target.is_symlink():
        raise ValueError("已有 semantic_map.yaml 是符号链接，拒绝覆盖")
    if target.exists() and not overwrite:
        raise ValueError("已有 semantic_map.yaml，请勾选允许覆盖后再保存")
    content = yaml.safe_dump(semantic, sort_keys=False, allow_unicode=True)
    temporary = target.with_name(f".{target.name}.{os.getpid()}.tmp")
    try:
        with temporary.open("x", encoding="utf-8") as stream:
            stream.write(content)
        if target.exists() and not overwrite:
            raise ValueError("semantic_map.yaml 已由另一个操作创建，请刷新后确认覆盖")
        os.replace(temporary, target)
    finally:
        try:
            temporary.unlink()
        except FileNotFoundError:
            pass
    return {"map": name, "file": _rel_asset(target), "semantic": semantic}


def save_passage_profile(request):
    if yaml is None:
        raise ValueError("洞位标注需要 PyYAML，请先安装 python3-yaml")
    name, yaml_path = _passage_map_path(request.get("map"))
    holes = request.get("holes")
    if not isinstance(holes, list) or not holes:
        raise ValueError("请至少标注一个洞")
    if len(holes) > 64:
        raise ValueError("一次最多标注 64 个洞")
    normalized = []
    for row in holes:
        if not isinstance(row, dict):
            raise ValueError("洞位数据格式无效")
        try:
            x, y, angle = float(row["x"]), float(row["y"]), float(row["angle"])
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError("洞位需要有限的 X、Y、角度") from exc
        if not all(math.isfinite(value) for value in (x, y, angle)):
            raise ValueError("洞位需要有限的 X、Y、角度")
        normalized.append((x, y, angle))

    profile_script = ROOT / "scripts" / "mapping" / "calibrate_rmul_passages.py"
    spec = importlib.util.spec_from_file_location("srm27_passage_calibrator", profile_script)
    if spec is None or spec.loader is None:
        raise ValueError("找不到洞位标定脚本")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    profile = module.build_profile(yaml_path, normalized, confirmed=True)
    target = yaml_path.parent / "passage_profile.yaml"
    overwrite = request.get("overwrite") is True
    if target.is_symlink():
        raise ValueError("已有 passage_profile.yaml 是符号链接，拒绝覆盖")
    if target.exists() and not overwrite:
        raise ValueError("已有 passage_profile.yaml，请勾选允许覆盖后再保存")
    content = yaml.safe_dump(profile, sort_keys=False, allow_unicode=True)
    if overwrite:
        target.write_text(content, encoding="utf-8")
    else:
        with target.open("x", encoding="utf-8") as stream:
            stream.write(content)
    return {"map": name, "file": _rel_asset(target), "profile": profile}


def _mapping_source(name):
    source = _read_json_file(MAP_ROOT / name / 'nav_debug.json')
    return source if isinstance(source, dict) else {}


def _point_lio_inputs(name):
    name = _mapping_name(name)
    grid = MAP_ROOT / name / f"{name}.yaml"
    cloud = PCD_DIR / f"{name}.pcd"
    if (not grid.is_file() or not cloud.is_file() or grid.is_symlink() or cloud.is_symlink()
            or grid.parent.is_symlink() or PCD_DIR.is_symlink()):
        raise ValueError("需要同名的本地二维地图和 Point-LIO 原始 PCD")
    meta = yaml.safe_load(grid.read_text(encoding="utf-8"))
    image = grid.with_suffix('.pgm')
    if (not isinstance(meta, dict) or not image.is_file() or image.is_symlink()
            or (grid.parent / clean(meta.get('image'))).resolve() != image.resolve()):
        raise ValueError("地图 YAML 必须引用同目录同名的 PGM")
    fields = _check_binary_pcd(cloud)
    # Point-LIO 保存 PointXYZINormal，ZLIO 保存已重力对齐的 XYZ 云。
    # 两者都可以作为同一张二维栅格的先验转换输入，具体外参口径由保存时的前端元数据决定。
    fields_set = set(fields[b'FIELDS'])
    if not {b'x', b'y', b'z'}.issubset(fields_set):
        raise ValueError("点云缺少 x/y/z 字段")
    return grid, cloud


def point_lio_sources():
    sources = {}
    if yaml is not None:
        for name in sorted(_maps_in_workspace()):
            try:
                _point_lio_inputs(name)
            except (OSError, ValueError, IndexError, yaml.YAMLError):
                continue
            source = _mapping_source(name)
            if source.get('mapping_frontend', 'point_lio') in FRONTENDS:
                sources[name] = source
    return sources


def _prior_step(label, argv, env, log):
    with log.open('ab') as stream:
        tool = subprocess.Popen(argv, cwd=ROOT, env=env, stdout=stream, stderr=subprocess.STDOUT,
                                start_new_session=True)
        try:
            rc = tool.wait(timeout=900)
        except subprocess.TimeoutExpired:
            os.killpg(tool.pid, signal.SIGKILL)
            tool.wait()
            raise ValueError(f"{label}超时，已停止转换")
    if rc:
        tail = _tail_text(log, 1200).strip()
        errors = [line for line in tail.splitlines() if line.startswith(('[错误]', 'ValueError:'))]
        detail = '\n'.join(errors) or tail
        raise ValueError(f"{label}失败：\n{detail}")


@_launch_operation
def build_mapping_prior(request):
    with lock:
        _refresh_locked()
        if _running_locked():
            raise ValueError("请先停止建图或导航，再转换先验包")
    name = _mapping_name(request.get('name'))
    output = _mapping_name(request.get('output', name))
    mode, model = request.get('mode'), request.get('robot_model')
    pose = request.get('dongshao_mode') or 'normal'
    if mode not in ('sim', 'real') or model not in ROBOT_MODELS or pose not in ('normal', 'passage'):
        raise ValueError("请选择建图时的仿真/实车、车模和姿态")
    grid, cloud = _point_lio_inputs(name)
    source = _mapping_source(name)
    if source and (source.get('mapping_frontend', 'point_lio') not in FRONTENDS or source.get('mode') != mode
                   or source.get('robot_model') != model or source.get('dongshao_mode') != pose):
        raise ValueError('车模、姿态或前端与保存时不一致，请重新选择建图来源')
    target = BUNDLE_DIR / output
    if BUNDLE_DIR.is_symlink() or os.path.lexists(target):
        raise ValueError(f"先验包 {output} 已存在或目录不安全，请换一个输出名")
    geometry = _model_geometry(request)
    from srm27_robot_description import scan_context_height, check_prior_height
    lidar = geometry['lidar']
    imu_height = None
    if mode == 'real' and 'real_scan_context_height' not in lidar:
        imu_height = _real_imu_mount_height(request)
    height = scan_context_height(geometry, real=mode == 'real', imu_height=imu_height)
    env = dict(os.environ, SRM27_ROBOT_MODEL=model, SRM27_DONGSHAO_MODE=pose, SRM27_WS_DIR=str(ROOT),
               OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1',
               PYTHONUNBUFFERED='1', DRY_RUN='0', FORCE_BUNDLE='0')
    tools = ROOT / 'scripts/mapping'
    profile = ROOT / f'src/localization/backend/srm27_zlocalization_backend/config/srm27_localization_{mode}.yaml'
    # loam_interface 用同一车模外参把 camera_init 变换至 odom。优先采用建图当时的
    # map←odom，仍让工具校验实测残差。只有缺少 TF 的旧图才全局搜索。
    alignment = []
    if 'map_from_odom' in source:
        dx, dy, yaw = map(float, source['map_from_odom'])
        if not all(map(math.isfinite, (dx, dy, yaw))):
            raise ValueError('建图时的 map←odom 无效')
        alignment = ['--no-search', f'--yaw={math.degrees(yaw)}', f'--dx={dx}', f'--dy={dy}']
    # 中间点云仅用于建包。脚本的替换操作永远只作用于临时目录，验证后才发布到先验列表。
    BUNDLE_DIR.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=PCD_DIR, prefix='.prior-') as work:
        tmp = Path(work)
        aligned, leveled = tmp / 'cloud_mapframe.pcd', tmp / 'cloud_mapframe_leveled.pcd'
        bundle, log = tmp / 'bundle', tmp / 'conversion.log'
        _prior_step('栅格对齐', [sys.executable, tools / 'pcd_to_mapframe.py', '--pcd', cloud,
                    '--map', grid, '--out', aligned, '--level-mount', 'on', '--check-occupancy',
                    '--mount-xyz', *map(str, lidar['xyz']), '--mount-rpy', *map(str, lidar['rpy']),
                    *alignment], env, log)
        _prior_step('地面校平', [sys.executable, tools / 'level_map_pcd.py', '--pcd', aligned,
                    '--out', leveled], env, log)
        _prior_step('生成 Z-Localization 先验包', [tools / 'build_zloc_map_bundle.sh', '--name', name,
                    '--pcd', leveled, '--out-bundle', bundle, '--config', profile, '--sensor-z', str(height),
                    *(['--simulation'] if mode == 'sim' else [])], env, log)
        try:
            with (bundle / 'keyframes.txt').open() as stream:
                count = sum(1 for line in stream if line.strip() and not line.lstrip().startswith('#'))
            if not count or not (bundle / 'map.pcd').stat().st_size:
                raise ValueError('先验包的地图点云或关键帧为空')
            for i in range(count):
                if not (bundle / 'clouds' / f'{i:06d}.pcd').stat().st_size:
                    raise ValueError(f'先验包第 {i} 帧点云为空')
            check_prior_height(bundle, height)
            # Record the source map inside the bundle.  The output directory may
            # be renamed in the conversion dialog, so the basename alone is not
            # sufficient to detect a later map/prior mix-up.
            _atomic_write_json(bundle / 'nav_debug.json', {
                'map_name': name,
                'source_map': name,
                'mode': mode,
                'robot_model': model,
                'dongshao_mode': pose,
            })
            # Scan Context v1: magic、version 之后是 uint32 关键帧数。
            with (bundle / 'sc_descriptors.bin').open('rb') as stream:
                stream.seek(8)
                if int.from_bytes(stream.read(4), 'little') != count:
                    raise ValueError('先验包的描述子与关键帧数量不匹配')
        except FileNotFoundError as exc:
            raise ValueError(f'先验包不完整，缺少 {Path(exc.filename).name}') from exc
        if os.path.lexists(target):
            raise ValueError('先验包已存在，未覆盖')
        bundle.rename(target)
    return {'bundle': _rel_asset(target), 'keyframes': count}


@_launch_operation
def save_mapping(request):
    name = _mapping_name(request.get('name'))
    grid, cloud = request.get("map") is True, request.get("pcd") is True
    if not grid and not cloud:
        raise ValueError("请至少选择地图或 PCD")
    with lock:
        _refresh_locked()
        if not mapping_dir or request.get("session") != mapping_dir.name:
            raise ValueError("仿真建图会话已切换，请重新打开保存窗口")
        running = _running_locked()
        source = mapping_dir / "scans.pcd"
        config = last_config or {}
    prior = request.get('prior') is True
    if prior and not (grid and cloud and config.get('mode') in ('sim', 'real')
                      and config.get('mapping_frontend', 'point_lio') in FRONTENDS):
        raise ValueError("生成先验包需要同时保存二维地图与 PCD")
    target = MAP_ROOT / name
    pcd = PCD_DIR / f"{name}.pcd"
    if grid and (os.path.lexists(target) or name in available_maps()):
        raise ValueError(f"地图 {name} 已存在，请换名或只选 PCD")
    if cloud and os.path.lexists(pcd):
        raise ValueError(f"PCD {name}.pcd 已存在，请换名或只选二维地图")
    if cloud:
        if running and not grid:
            # 单独导出 PCD 时也不要在前端尚未收到数据时误停建图。
            live = _read_json_file(LIVE_JSON) or {}
            rows = live.get("lidar") or []
            if not rows or (live.get("session") or 0) + rows[-1][0] < proc_started * 1000:
                raise ValueError("本次建图还没有激光里程计数据，请等待前端就绪后再保存 PCD")
        PCD_DIR.mkdir(parents=True, exist_ok=True)
    if grid:
        MAP_ROOT.mkdir(parents=True, exist_ok=True)
    files = _export_grid(name, target, config) if grid else []
    warning = None
    if cloud:
        # 先存栅格再退出，校验完整性后发布本会话独立目录中的文件，绝不收取旧 scans.pcd。
        if running:
            stop()
        try:
            with lock:
                still_running = _running_locked()
            if still_running or not source.is_file():
                raise ValueError("前端没有生成本次点云，请检查激光数据和建图日志")
            _check_binary_pcd(source)
            os.link(source, pcd)
            source.unlink()
            files.append(f"maps/pcd/{pcd.name}")
        except (OSError, ValueError, IndexError) as exc:
            warning = f"PCD 未保存：{exc}"
    if prior and not warning:
        try:
            result = build_mapping_prior(dict(config, name=name, output=name,
                                              robot_model=config.get('robot_model', 'legacy')))
        except Exception as exc:  # 原件已保存，转换失败仍要将实际写入的文件返回给用户。
            warning = f"先验包未生成，可在「先验转换」中重试：{exc}"
        else:
            return {"files": files, "warning": None, **result}
    return {"files": files, "warning": warning}


basic_proc = None
basic_mode = None
basic_report = live_dir / "basic.json"


@_launch_operation
def basic_test(c):
    global basic_proc, basic_mode
    action = c.get("action")
    with lock:
        if action in ("lidar", "feedback", "drive", "passage"):
            if _running_locked() or (teleop_proc and teleop_proc.poll() is None):
                raise ValueError("请先停止导航、建图和遥控")
            if basic_proc and basic_proc.poll() is None:
                raise ValueError("请先结束当前测试")
            if action in ("drive", "passage") and c.get("confirmed") is not True:
                if action == "passage":
                    raise ValueError("请先确认过洞测试区域空旷、云台周边清空、物理急停可用")
                raise ValueError("请先确认车轮架空、云台周边清空、物理急停可用")
            setup = ROOT / "scripts/setup/env_srm27.sh"
            if not setup.is_file():
                raise ValueError("找不到 scripts/setup/env_srm27.sh")
            basic_report.unlink(missing_ok=True)
            with (live_dir / "basic.log").open("w") as log:
                basic_proc = subprocess.Popen(
                    ["bash", "-c", 'source "$1" && exec python3 "$2" "$3" "$4"',
                     "basic", str(setup), str(APP_DIR / "basic_worker.py"), action, str(basic_report)],
                    cwd=ROOT, stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT,
                    start_new_session=True)
            basic_mode = action
            return {"mode": action}
        if action not in ("status", "stop", "close", "forward", "back", "left", "right",
                          "passage_enable", "passage_disable"):
            raise ValueError("无效测试指令")
        if not basic_proc or basic_proc.poll() is not None:
            if basic_proc and basic_proc.returncode:
                with (live_dir / "basic.log").open("rb") as log:
                    log.seek(max(0, os.fstat(log.fileno()).st_size - 1024))
                    lines = log.read().decode(errors="replace").strip().splitlines()
                raise ValueError(lines[-1] if lines else "驱动启动失败")
            return {"mode": None}
        now = time.monotonic()
        state = json.loads(basic_report.read_text()) if basic_report.exists() else {}
        if now - state.get("at", 0) > .4:
            state = {}
        if action not in ("status", "close", "stop"):
            if action in ("passage_enable", "passage_disable"):
                if basic_mode != "passage" or not state.get("ready") or c.get("confirmed") is not True:
                    raise ValueError("过洞测试未就绪，请检查串口连接和安全确认")
            elif basic_mode not in ("drive", "passage") or not state.get("ready") or c.get("confirmed") is not True:
                raise ValueError("点动未就绪，请检查串口连接和安全确认")
        basic_proc.stdin.write((json.dumps([action, now]) + "\n").encode())
        basic_proc.stdin.flush()
        if action == "close":
            return {"mode": None}
        return dict(state, mode=basic_mode)


def _clear_ul_control():
    global ul_control
    if ul_control is not None:
        import shutil
        shutil.rmtree(ul_control, ignore_errors=True)
        ul_control = None


@_launch_operation
def damage_ul(request):
    current = status()
    config = current["config"] or {}
    if (not ul_control or not current["ul_session"] or config.get("mode") != "sim"
            or not config.get("ul_sim_referee") or config.get("behavior_tree", config.get("map")) != "rmul_2027"):
        raise ValueError("请先启动带仿真裁判的 UL 决策")
    if not isinstance(request, dict) or set(request) != {"session", "amount"} or request["session"] != current["ul_session"]:
        raise ValueError("仿真已切换或参数无效，请刷新实时数据")
    amount = request["amount"]
    if type(amount) is not int or not 1 <= amount <= 400:
        raise ValueError("扣血量应为 1 至 400 的整数")
    live = live_snapshot()
    states = live.get("decision") or []
    identities = live.get("simIdentity") or []
    state = states[-1][1] if states else {}
    if (not live.get("active") or live.get("ul_session") != request["session"]
            or live.get("snapshot_age_ms", 9999) > 1500 or not states or not identities
            or live["end"] - min(states[-1][0], identities[-1][0]) > 1500
            or state.get("tree") != "rmul_2027" or not state.get("status_valid")
            or state.get("game_progress") != 4 or state.get("hp", 0) <= 0
            or identities[-1][1].get("current_hp", 0) <= 0):
        raise ValueError("仅在当前仿真比赛中且存活、裁判状态新鲜时可扣血")
    # The fixture consumes each completed file once. A partial write is never visible.
    tmp = ul_control / (os.urandom(12).hex() + ".tmp")
    tmp.write_text(str(amount), encoding="ascii")
    tmp.replace(tmp.with_suffix(".damage"))
    return {"queued": amount}


@_launch_operation
def start_ul_match(request):
    current = status()
    config = current["config"] or {}
    session = current["ul_session"]
    if (current["state"] != "running" or not ul_control or not session
            or config.get("mode") != "sim" or not config.get("ul_sim_referee")
            or config.get("behavior_tree", config.get("map")) != "rmul_2027"):
        raise ValueError("请先启动带仿真裁判的 UL 决策")
    if not isinstance(request, dict) or request != {"session": session}:
        raise ValueError("仿真已切换或参数无效，请刷新实时数据")
    live = live_snapshot()
    games = live.get("simGameStatus") or []
    if (not live.get("active") or live.get("ul_session") != session
            or live.get("snapshot_age_ms", 9999) > 1500 or not games
            or live["end"] - games[-1][0] > 1500
            or games[-1][1].get("game_progress") != 1):
        raise ValueError("仿真裁判尚未就绪，或比赛已经开始")
    if (ul_control / "started").exists():
        raise ValueError("本次仿真比赛已经开始")
    command = ul_control / "start"
    if not command.exists():
        tmp = ul_control / (os.urandom(12).hex() + ".tmp")
        tmp.write_text(session, encoding="ascii")
        tmp.replace(command)
    return {"queued": True}


atexit.register(_clear_ul_control)


@_launch_operation
def start(c, dry_run=False):
    global ul_control
    global mapping_dir, mapping_ended, disturbance_session
    global proc, proc_started, proc_exit_code, last_config, last_command, last_result
    argv = build_command(c)
    c = dict(c, robot_model=c.get("robot_model", "legacy"),
             dongshao_mode=c.get("dongshao_mode", "normal") if c.get("robot_model") == "dongshao" else None,
             gazebo_gui=c["mode"] == "sim" and bool(c.get("gazebo_gui", True)))
    if c.get("dynamic_obstacles"):
        c.setdefault("obstacle_profile", "classic")
        c["obstacle_seed"] = obstacle_seed(c)
    if c["task"] == "navigation":
        c.setdefault("localization_mode", "lio")
        c.setdefault("localization_frontend", "zlio")
        c["localization_backend"] = selected_backend(c)
        c["backend_enabled"] = c["localization_backend"] != "none"
    with lock:
        _refresh_locked()
        if basic_proc and basic_proc.poll() is None:
            raise ValueError("请先结束基础测试")
        if _running_locked(): raise ValueError("已有一套启动实例在运行，请先停止")
        # 建图脚本意外退出时，不允许旧键盘控制进程跨任务持续发零速或运动指令。
        if teleop_proc is not None and teleop_proc.poll() is None:
            raise ValueError("上一套键盘控制尚未关闭，请先停止并清理")
        if dry_run:
            return {"state": "validated", "command": shell_display(argv), "config": c}
        last_config, last_command, last_result, proc_exit_code = c, argv, "", None
        if mapping_dir:
            try:
                mapping_dir.rmdir()  # 只清理空目录，不删除尚未命名导出的点云。
            except OSError:
                pass
        mapping_dir = mapping_ended = None
        proc_started = 0.0
        # 新起一套栈前，先停掉上一套栈遗留的航点任务，避免旧任务连到新导航栈。
        stop_waypoint_mission()
        LOG.parent.mkdir(parents=True, exist_ok=True)
        env = os.environ.copy(); env.update({"OPEN_MODE": "direct", "DRY_RUN": "0", "PREKILL": "1", "PYTHONUNBUFFERED": "1"})
        disturbance_session = None
        _clear_ul_control()
        env.pop("SRM27_UL_CONTROL_DIR", None)
        env.pop("SRM27_SIM_DELAY_FIRST_MATCH", None)
        if c.get("delay_first_match"):
            env["SRM27_SIM_DELAY_FIRST_MATCH"] = "1"
        if c.get("ul_sim_referee"):
            ul_control = Path(tempfile.mkdtemp(prefix="ul-", dir=live_dir))
            env["SRM27_UL_CONTROL_DIR"] = str(ul_control)
        env.pop("SRM27_SIM_DISTURBANCE_SESSION", None)
        env.pop("SRM27_SIM_DISTURBANCE_AUTO", None)
        if supports_disturbance(c):
            disturbance_session = "sim_" + os.urandom(8).hex()
            env["SRM27_SIM_DISTURBANCE_SESSION"] = disturbance_session
            env["SRM27_SIM_DISTURBANCE_AUTO"] = "1" if c.get("disturb_localization_on_start") else "0"
        if c["task"] == "mapping":
            mapping_dir = Path(tempfile.mkdtemp(prefix="mapping-", dir=live_dir))
            env["SRM27_SIM_MAPPING_DIR"] = str(mapping_dir)
            # Both frontends write their complete cloud only during orderly shutdown.
            # Give the real launcher the same isolated per-session destination used by sim.
            if c["mode"] == "real":
                argv += ["--save-pcd", "--save-pcd-path", str(mapping_dir / "scans.pcd")]
                last_command = argv
        # Real scripts historically opened terminals. The server passes direct; patched scripts honor it.
        try:
            with LOG.open("a") as out:
                out.write(f"[{time.strftime('%F %T')}] START {shell_display(argv)}\n")
                out.flush()
                proc = subprocess.Popen(argv, cwd=ROOT, env=env, stdout=out, stderr=subprocess.STDOUT, start_new_session=True)
        except Exception:
            _clear_ul_control()
            mapping_dir = None
            last_result = "error"
            raise
        proc_started = time.time()
        _atomic_write_json(LAUNCH_SESSION, launch_identity(proc.pid, proc_started))
    # 开始启栈时同时准备实时采集器，这样进入“实时”视图时能接上运行中的栈。
    ensure_live_collector()
    return status()

@_launch_operation
def disturb_localization(request):
    current = status()
    session = current["disturbance_session"]
    if (current["state"] != "running" or not session
            or not supports_disturbance(current["config"] or {})):
        raise ValueError("请先在调试台启动仿真导航与 ZLIO + Z-Localization 持续先验定位")
    if request != {"session": session}:
        raise ValueError("仿真已切换或参数无效，请刷新实时数据")
    # 只有服务端生成的本次会话名能送到 ROS，不接受用户指定偏移或服务路径。
    try:
        result = subprocess.run([sys.executable, str(APP_DIR / "disturbance_client.py"), session],
                                cwd=ROOT, timeout=7, capture_output=True, text=True)
    except subprocess.TimeoutExpired as exc:
        raise ValueError("定位扰动请求超时，请先检查实时状态再重试") from exc
    if result.returncode:
        raise ValueError("无法连接仿真扰动服务，请检查 ROS 工作区和桥接节点")
    reply = json.loads(result.stdout)
    if not reply["success"]:
        raise ValueError(reply["message"])
    delta = json.loads(reply["message"])
    with LOG.open("a") as out:
        out.write(f"[{time.strftime('%F %T')}] SIM localization disturbance {delta}\n")
    return delta


def _run_stop_script(errors, name, args=(), timeout=60):
    target = SCRIPT / name
    with LOG.open("a") as out:
        out.write(f"[{time.strftime('%F %T')}] STOP {name} {' '.join(args)}\n")
        out.flush()
        try:
            result = subprocess.run([str(target), *args], cwd=ROOT, env={**os.environ, "OPEN_MODE": "direct", "DRY_RUN": "0"},
                           stdout=out, stderr=subprocess.STDOUT, timeout=timeout)
            if result.returncode == 0:
                return
            reason = f"退出码 {result.returncode}"
        except subprocess.TimeoutExpired:
            reason = f"超时（{timeout} 秒）"
        except OSError as exc:
            reason = str(exc)
        errors.append(f"{name} {reason}")
        out.write(f"[错误] {errors[-1]}\n")

def _finish_stop(errors):
    global last_result
    with lock:
        _refresh_locked()
        if _running_locked():
            errors.append(f"进程组 {proc.pid} 仍在运行")
        last_result = "stopped" if not errors else "cleanup_failed"
    if errors:
        raise ValueError("；".join(errors))
    return status()


def _terminate_group(pgid):
    for sig, wait_s in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
        try:
            os.killpg(pgid, sig)
        except ProcessLookupError:
            return
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            with lock:
                _refresh_locked()
                alive = _running_locked()
            if not alive: return
            time.sleep(0.2)
        with lock:
            _refresh_locked()
            alive = _running_locked()
        if not alive: return

@_launch_operation
def stop():
    errors = []
    _stop_managed(errors)
    return _finish_stop(errors)

def _stop_managed(errors):
    global last_result
    if basic_proc and basic_proc.poll() is None:
        basic_test({"action": "close"})
    stop_teleop()
    try:
        stop_waypoint_mission()
    except Exception as exc:
        errors.append(f"停止航点任务失败 {exc}")
    with lock:
        _refresh_locked()
        snapshot = dict(last_config or {})
        _clear_ul_control()
        last_result = "stopping"
    mode, task = clean(snapshot.get("mode")), clean(snapshot.get("task"))
    if mode == "real":
        # 实车必须先走项目停止入口发零速，再清理进程组；顺序反了会在节点停掉后
        # 才补发零速。
        _run_stop_script(errors, "start_real_nav.sh" if task == "navigation" else "start_real_slam.sh", ("--stop",))
    with lock:
        _refresh_locked()
        pgid = proc.pid if proc is not None else None
    if pgid is not None:
        _terminate_group(pgid)
    if mode == "sim":
        for name in ("kill_nav.sh", "kill_gzb.sh", "kill_rviz.sh"):
            _run_stop_script(errors, name, timeout=30)


@_launch_operation
def cleanup():
    """一次性清理 Gazebo / RViz / Nav2 栈；如果调试服务托管的实例在跑，先按安全顺序停掉。"""
    global last_result
    errors = []
    if basic_proc and basic_proc.poll() is None:
        raise ValueError("请先结束基础测试")
    stop_teleop()
    try:
        stop_waypoint_mission()
    except Exception as exc:
        errors.append(f"停止航点任务失败 {exc}")
    with lock:
        _refresh_locked()
        active = _running_locked()
        mode = clean((last_config or {}).get("mode"))
        if not active:
            last_result = "cleaning"
    if active:
        _stop_managed(errors)
    # 实车建图用户通常直接点“清理栈”。若已勾选保存 PCD，停止后自动发布本次会话的完整点云，
    # 避免临时会话目录被误认为没有产物。二维栅格仍可在“保存地图 / PCD”中导出。
    with lock:
        config = dict(last_config or {})
        session_dir = mapping_dir
    if (config.get('task') == 'mapping' and config.get('mode') == 'real'
            and config.get('save_pcd') and session_dir is not None):
        source = session_dir / 'scans.pcd'
        try:
            if source.is_file() and source.stat().st_size > 0:
                name = _mapping_name(config.get('mapping_name') or config.get('map'))
                target = PCD_DIR / f'{name}.pcd'
                if not os.path.lexists(target):
                    _check_binary_pcd(source)
                    PCD_DIR.mkdir(parents=True, exist_ok=True)
                    os.link(source, target)
        except (OSError, ValueError, IndexError):
            pass
    # stop() 对仿真已经执行过三个 kill 脚本；实车 stop 走项目停止入口，仍再补一遍
    # 保证残留的 gzb / rviz / nav2 也被清掉。
    if not active or mode != "sim":
        for name in ("kill_nav.sh", "kill_gzb.sh", "kill_rviz.sh"):
            _run_stop_script(errors, name, timeout=30)
    return _finish_stop(errors)


def _teleop_allowed_locked():
    config = last_config or {}
    return (
        _running_locked()
        and proc_exit_code is None and last_result not in {"stopping", "error"}
        and config.get("mode") == "sim"
        and config.get("task") == "mapping"
    )


def teleop_status():
    with teleop_lock:
        proc_local = teleop_proc
        running = proc_local is not None and proc_local.poll() is None
        error = teleop_error
        frame = teleop_frame
        speed = teleop_speed
    with lock:
        allowed = _teleop_allowed_locked()
        config = dict(last_config or {})
    if not allowed and running:
        stop_teleop()
        running = False
    return {
        "allowed": allowed,
        "running": running,
        "namespace": TELEOP_DEFAULT_NAMESPACE,
        "frame": frame,
        "speed": speed,
        "yaw_rate": TELEOP_YAW_RATE,
        "error": error,
        "reason": None if allowed else "仅在调试台启动的仿真建图任务中启用键盘控制",
        "config": {"mode": config.get("mode"), "task": config.get("task")},
    }


def _teleop_setup_command():
    setup = _ros_setup_path()
    ws_setup = ROOT / "install" / "setup.bash"
    if setup is None or not ws_setup.is_file():
        raise ValueError("找不到 ROS 工作空间环境：请先构建并 source install/setup.bash")
    if not TELEOP_SCRIPT.is_file():
        raise ValueError(f"找不到键盘控制脚本: {TELEOP_SCRIPT}")
    return (
        f"cd {shlex.quote(str(ROOT))} && source {shlex.quote(str(setup))} && "
        f"source {shlex.quote(str(ws_setup))} && exec python3 {shlex.quote(str(TELEOP_SCRIPT))} "
        f"--namespace {shlex.quote(TELEOP_DEFAULT_NAMESPACE)} --speed {TELEOP_SPEED:g} "
        f"--yaw-rate {TELEOP_YAW_RATE:g} --heartbeat-timeout 1.0"
    )


def start_teleop(frame="body"):
    global teleop_proc, teleop_error, teleop_frame, teleop_speed
    if frame not in ("body", "world"):
        raise ValueError("遥控参考系必须是 body 或 world")
    with lock:
        _refresh_locked()
        if not _teleop_allowed_locked():
            raise ValueError("键盘控制只允许用于调试台启动的仿真建图")
    with teleop_lock:
        if teleop_proc is None or teleop_proc.poll() is not None:
            command = _teleop_setup_command() + f" --sim-frame {frame}"
            TELEOP_LOG.parent.mkdir(parents=True, exist_ok=True)
            out = TELEOP_LOG.open("a")
            read_fd, write_fd = os.pipe()
            try:
                teleop_proc = subprocess.Popen(
                    ["bash", "-lc", command], cwd=ROOT,
                    env={**os.environ, "PYTHONUNBUFFERED": "1", "SRM_TELEOP_READY_FD": str(write_fd)},
                    stdin=subprocess.PIPE, stdout=out, stderr=subprocess.STDOUT,
                    start_new_session=True, pass_fds=(write_fd,),
                )
                teleop_frame = frame
                teleop_speed = TELEOP_SPEED
                # Popen 并不代表 ROS 已完成发现，等速度订阅者和所需航向都就绪。
                os.close(write_fd)
                write_fd = None
                if not select.select([read_fd], [], [], 8)[0] or os.read(read_fd, 1) != b"1":
                    raise ValueError("底盘尚未就绪，请检查 Gazebo 和 cmd_mux 后重新连接")
            except Exception as exc:
                if teleop_proc is not None:
                    stop_teleop()
                teleop_error = f"启动键盘控制失败: {exc}"
                raise
            finally:
                if write_fd is not None:
                    os.close(write_fd)
                os.close(read_fd)
                out.close()
            teleop_error = None
        elif frame != teleop_frame:
            raise ValueError("请先关闭当前遥控再切换参考系")
    return teleop_status()


def _write_teleop_key(key, speed=None):
    global teleop_speed
    with lock:
        if not _teleop_allowed_locked():
            raise ValueError("当前任务不允许键盘控制")
    with teleop_lock:
        if teleop_proc is None or teleop_proc.poll() is not None:
            raise ValueError("键盘控制尚未启用")
        try:
            teleop_proc.stdin.write(key.encode("ascii"))
            teleop_proc.stdin.flush()
            if speed is not None:
                teleop_speed = speed
        except (BrokenPipeError, OSError) as exc:
            raise ValueError(f"键盘控制进程已退出: {exc}") from exc
    return teleop_status()


def set_teleop_speed(speed):
    if type(speed) not in (int, float) or speed not in TELEOP_GEARS:
        raise ValueError("平移速度只能选择 0.5、1 或 2 m/s")
    return _write_teleop_key(TELEOP_GEARS[speed], speed)


def teleop_key(key):
    if not isinstance(key, str) or key not in TELEOP_KEYS:
        raise ValueError("key 必须是单个允许的键位")
    return _write_teleop_key(key)


def teleop_heartbeat():
    return _write_teleop_key(".")


def stop_teleop():
    global teleop_proc, teleop_error
    with teleop_lock:
        p = teleop_proc
        teleop_proc = None
        teleop_error = None
        if p is None:
            return teleop_status()
        try:
            if p.poll() is None and p.stdin:
                p.stdin.write(b" ")
                p.stdin.flush()
                p.stdin.close()  # EOF makes the teleop finally block publish zero too.
        except (BrokenPipeError, OSError):
            pass
    if p.poll() is None:
        try:
            p.wait(timeout=2)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(p.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                p.wait(timeout=2)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
    return teleop_status()


def _stop_teleop_on_exit():
    try:
        stop_teleop()
    except Exception:
        pass


def _ros_setup_path():
    candidates = []
    distro = os.environ.get("ROS_DISTRO")
    if distro:
        candidates.append(Path("/opt/ros") / distro / "setup.bash")
    ros_root = Path("/opt/ros")
    if ros_root.is_dir():
        candidates.extend(sorted(ros_root.glob("*/setup.bash")))
    for path in candidates:
        if path.is_file():
            return path
    return None

def ensure_live_collector():
    """按需拉起 ROS 实时采集器；采集器由独立子进程运行，主服务不需要 source ROS。"""
    global live_proc, live_started_at, live_error
    with live_lock:
        now = time.time()
        if live_proc is not None:
            rc = live_proc.poll()
            if rc is None:
                return True
            tail = _tail_text(LIVE_LOG, 4000).strip().splitlines()
            live_error = tail[-1] if tail else f"实时采集器已退出（退出码 {rc}）"
            live_proc = None
            live_started_at = now
        if LIVE_JSON.is_file():
            try:
                if now - LIVE_JSON.stat().st_mtime < 2.0:
                    return True
            except OSError:
                pass
        if now - live_started_at < 3.0:
            return False
        setup = _ros_setup_path()
        ws_setup = ROOT / "install" / "setup.bash"
        if setup is None or not ws_setup.is_file():
            live_error = "找不到 ROS 工作空间环境：请先构建并 source install/setup.bash"
            live_started_at = now
            return False
        command = (
            f"cd {shlex.quote(str(ROOT))} && source {shlex.quote(str(setup))} && "
            f"source {shlex.quote(str(ws_setup))} && exec python3 {shlex.quote(str(COLLECTOR))}"
        )
        try:
            LIVE_LOG.parent.mkdir(parents=True, exist_ok=True)
            ros_log_dir = LIVE_LOG.parent / "roslog"
            ros_log_dir.mkdir(parents=True, exist_ok=True)
            out = LIVE_LOG.open("a")
            try:
                live_proc = subprocess.Popen(
                    ["bash", "-lc", command], cwd=ROOT,
                    env={**os.environ, "PYTHONUNBUFFERED": "1", "ROS_LOG_DIR": str(ros_log_dir)},
                    stdout=out, stderr=subprocess.STDOUT, start_new_session=True,
                )
            finally:
                out.close()
            live_started_at = now
            live_error = None
            return True
        except Exception as e:
            live_error = f"启动实时采集器失败: {e}"
            live_started_at = now
            return False

def _read_live_snapshot(raw, encoded):
    # Only the collector writes this file via atomic replacement. Older
    # versions and idle heartbeats are plain JSON without a marked window.
    if encoded and raw.endswith(b'}'):
        meta, sep, body = raw[:-1].partition(b',\n')
        if sep and b'"_window_crc32":' in meta:
            data = json.loads(meta + b'}')
            if data.pop('_window_crc32') != zlib.crc32(body):
                raise ValueError('实时样本校验失败')
            return data, body
    data = json.loads(raw)
    if not isinstance(data, dict):
        raise ValueError('实时数据格式错误')
    data.pop('_window_crc32', None)
    return data, b''


def live_snapshot(*, encoded=False):
    ensure_live_collector()
    data, window = None, b''
    read_error = None
    fresh = False
    try:
        with LIVE_JSON.open('rb') as stream:
            modified = os.fstat(stream.fileno()).st_mtime
            data, window = _read_live_snapshot(stream.read(), encoded)
            fresh = time.time() - modified < 3.0
    except FileNotFoundError:
        pass
    except Exception as e:
        read_error = f"实时数据读取失败: {e}"
    with live_lock:
        running = live_proc is not None and live_proc.poll() is None
        live_error_snapshot = live_error
    if data is None:
        data = {"active": False, "end": 0, "events": [], "topics": [], "mode": "real",
                "format": "ROS 实时", "name": "实时栈", "map_version": 0}
    data["active"] = bool(data.get("active")) and fresh
    data['snapshot_age_ms'] = max(0, int(time.time() * 1000) - data.get('updated', 0))
    if not fresh:
        data['host'] = None
    with lock:
        if _running_locked() and last_config:
            # A persistent collector can still be displaying the previous match
            # while Gazebo boots. Never attach a new damage session to that frame.
            if data.get('launch_generation') != proc_started:
                window = b''
                data = {"active": False, "end": 0, "events": [], "topics": [], "map_version": 0,
                        "format": "ROS 实时", "name": "实时栈"}
            data['mode'] = last_config['mode']
            data['launch'] = {key: last_config.get(key) for key in (
                'task', 'robot_model', 'dongshao_mode', 'localization_mode', 'localization_frontend', 'localization_backend',
                'backend_enabled', 'start_chassis', 'behavior_tree', 'ul_route', 'ul_sim_referee',
                'dynamic_obstacles', 'obstacle_profile', 'obstacle_seed')}
            data['ul_session'] = ul_control.name if ul_control else None
            if last_config.get('task') == 'mapping':
                mapping_frontend = last_config.get('mapping_frontend')
                if not mapping_frontend:
                    mapping_frontend = 'point_lio' if data['mode'] == 'sim' else last_config.get('localization_frontend')
                data['launch']['mapping_frontend'] = mapping_frontend
                data['launch']['localization_frontend'] = mapping_frontend
    data["error"] = read_error or live_error_snapshot
    data["collector"] = {"running": running or fresh}
    if encoded:
        meta = json.dumps(data, ensure_ascii=False, separators=(',', ':')).encode()
        return meta[:-1] + b',' + window + b'}' if window else meta
    return data

def _stop_live_collector():
    global live_proc
    with live_lock:
        p = live_proc
        live_proc = None
    if p is not None and p.poll() is None:
        try:
            os.killpg(p.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            p.wait(timeout=3)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass

atexit.register(_stop_live_collector)
atexit.register(_stop_teleop_on_exit)

def _atomic_write_json(path, payload):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(payload, ensure_ascii=False, separators=(",", ":")), encoding="utf-8")
    os.replace(tmp, path)

def _read_json_file(path):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return None

def _valid_record_id(rid):
    return isinstance(rid, str) and bool(RECORD_ID_RE.fullmatch(rid))

def _live_collector_running():
    with live_lock:
        p = live_proc
        if p is not None and p.poll() is None:
            return True
    try:
        return LIVE_JSON.is_file() and time.time() - LIVE_JSON.stat().st_mtime < 3.0
    except OSError:
        return False

def _write_record_control(payload):
    old = _read_json_file(RECORD_CONTROL) or {}
    status = _read_json_file(RECORD_STATUS) or {}
    try:
        old_seq = max(int(old.get("seq") or 0), int(status.get("seq") or 0))
    except (TypeError, ValueError):
        old_seq = 0
    seq = max(int(time.time() * 1000), old_seq + 1)
    control = dict(payload)
    control["seq"] = seq
    control["at"] = time.time()
    _atomic_write_json(RECORD_CONTROL, control)
    return seq

def _new_record_id():
    while True:
        rid = time.strftime("%Y%m%d-%H%M%S") + "-" + os.urandom(2).hex()
        if not _find_recording(rid):
            return rid

def _find_recording(rid):
    if not _valid_record_id(rid):
        return None
    for folder, saved in ((RECORD_SAVED, True), (RECORD_PENDING, False)):
        package = folder / f"{rid}.json"
        meta_path = folder / f"{rid}.meta.json"
        if (not folder.is_symlink() and not package.is_symlink() and not meta_path.is_symlink()
                and package.is_file() and meta_path.is_file()):
            return package, meta_path, saved
    return None

def recording_status():
    status = _read_json_file(RECORD_STATUS)
    if not isinstance(status, dict):
        status = {"state": "idle", "id": None}
    if status.get("state") in {"recording", "starting", "stopping"} and not _live_collector_running():
        status = dict(status)
        status["state"] = "error"
        status["error"] = "实时采集器已退出，录制可能中断"
    return status

def _wait_record_status(predicate, timeout):
    deadline = time.monotonic() + timeout
    status = recording_status()
    while True:
        if predicate(status) or time.monotonic() >= deadline:
            return status
        time.sleep(0.1)
        status = recording_status()

def recording_config(config):
    # Save only benchmark settings. Do not export local paths, command lines or session IDs.
    keys = ('mode', 'task', 'map', 'world', 'robot_model', 'dongshao_mode',
            'localization_mode', 'localization_frontend', 'localization_backend',
            'backend_optimization', 'zloc_prior_initialization_only', 'planner_frontend',
            'planner_backend', 'controller', 'rviz', 'gazebo_gui', 'dynamic_obstacles', 'obstacle_profile',
            'behavior', 'behavior_tree', 'ul_route', 'ul_sim_referee', 'delay_first_match')
    result = {k: config[k] for k in keys if k in config and isinstance(config[k], (str, bool))}
    if config.get('dynamic_obstacles'):
        result.setdefault('obstacle_profile', 'classic')
        result['obstacle_seed'] = obstacle_seed(config)
    return result


def record_start():
    with record_lock:
        current = recording_status()
        if current.get("state") in {"recording", "starting", "stopping"} and _live_collector_running():
            raise ValueError("已有实时录制在运行")
        if not ensure_live_collector():
            raise ValueError(live_error or "实时采集器未启动")
        rid = _new_record_id()
        title = "实时录制 " + time.strftime("%Y-%m-%d %H:%M:%S")
        obstacle_generation = None
        with lock:
            launch = recording_config(last_config) if _running_locked() and last_config else {}
            if launch.get("behavior"):
                tree = last_config.get("behavior_tree") or last_config.get("map")
                route = ("回家都绕行，第二次起出家过洞" if last_config.get("ul_route") == "passage" else "全程绕行") if tree == "rmul_2027" else ""
                title = f"{tree} {route}".rstrip() + f" · {title}"
            if launch.get("mode") == "sim" and launch.get("dynamic_obstacles"):
                # The test tree has no referee route. Its five cars still belong
                # to this launch and can be aligned to simulation time on stop.
                obstacle_generation = proc_started
                label = OBSTACLE_PROFILES[launch["obstacle_profile"]]
                title = f"{label} #{launch['obstacle_seed']} · {title}"
        _write_record_control({
            "action": "start", "id": rid, "title": title, "started_at": time.time(),
            "obstacle_generation": obstacle_generation, "launch": launch,
        })
        status = _wait_record_status(
            lambda s: s.get("id") == rid and s.get("state") in {"recording", "error"},
            12.0,
        )
        if status.get("id") == rid and status.get("state") == "recording":
            return status
        error = status.get("error")
        if status.get("id") != rid:
            error = error or "实时采集器未响应录制命令"
        raise ValueError(error or "启动实时录制失败")

def record_stop():
    with record_lock:
        status = recording_status()
        if status.get("state") not in {"recording", "starting", "stopping"}:
            raise ValueError("当前没有正在运行的实时录制")
        rid = clean(status.get("id")).strip()
        if not _valid_record_id(rid):
            raise ValueError("当前录制缺少有效 id")
        _write_record_control({"action": "stop", "id": rid})
        final = _wait_record_status(
            lambda s: s.get("id") == rid and s.get("state") in {"stopped", "error"},
            60.0,
        )
        if final.get("state") != "stopped":
            raise ValueError(final.get("error") or "停止实时录制超时")
        meta = _read_json_file(RECORD_PENDING / f"{rid}.meta.json")
        if not isinstance(meta, dict):
            raise ValueError("录制结束但没有生成回放包")
        if not meta.get("rows"):
            for path in (RECORD_PENDING / f"{rid}.json", RECORD_PENDING / f"{rid}.meta.json"):
                try:
                    path.unlink()
                except FileNotFoundError:
                    pass
            raise ValueError("没有录制到实时数据")
        return meta

def recording_list():
    recordings = []
    for folder, saved in ((RECORD_PENDING, False), (RECORD_SAVED, True)):
        if folder.is_symlink() or not folder.is_dir():
            continue
        for meta_path in folder.glob("*.meta.json"):
            if meta_path.is_symlink():
                continue
            meta = _read_json_file(meta_path)
            if not isinstance(meta, dict):
                continue
            rid = meta.get("id")
            found = _find_recording(rid)
            if not found or found[1] != meta_path:
                continue
            package = folder / f"{rid}.json"
            meta = dict(meta)
            meta["saved"] = saved
            meta.setdefault("file", package.name)
            recordings.append(meta)
    recordings.sort(key=lambda item: item.get("ended_at") or 0, reverse=True)
    return recordings

def recording_save(rid):
    if not _valid_record_id(rid):
        raise ValueError("无效的录制 id")
    with record_lock:
        found = _find_recording(rid)
        if found is None:
            raise ValueError("找不到这个录制")
        package, meta_path, saved = found
        meta = _read_json_file(meta_path)
        if not isinstance(meta, dict):
            raise ValueError("录制元数据损坏")
        if saved:
            return meta
        saved_package = RECORD_SAVED / f"{rid}.json"
        saved_meta = RECORD_SAVED / f"{rid}.meta.json"
        meta = dict(meta)
        meta["saved"] = True
        meta["saved_at"] = time.time()
        _atomic_write_json(saved_meta, meta)
        try:
            os.replace(package, saved_package)
        except OSError:
            try:
                saved_meta.unlink()
            except FileNotFoundError:
                pass
            raise
        try:
            meta_path.unlink()
        except FileNotFoundError:
            pass
        return meta

def recording_discard(rid):
    return _remove_recording(rid, saved=False)


def recording_delete(rid):
    return _remove_recording(rid, saved=True)


def _remove_recording(rid, *, saved):
    if not _valid_record_id(rid):
        raise ValueError("无效的录制 id")
    with record_lock:
        found = _find_recording(rid)
        if found is None:
            raise ValueError("找不到这个录制")
        package, meta_path, is_saved = found
        if saved != is_saved:
            raise ValueError("录制保存状态已变化，请刷新回放列表后重试")
        meta = _read_json_file(meta_path)
        if not isinstance(meta, dict) or meta.get("id") != rid:
            raise ValueError("录制元数据与录制 id 不一致")
        current = _read_json_file(RECORD_STATUS) if RECORD_STATUS.exists() else {}
        if not isinstance(current, dict):
            raise ValueError("录制状态异常，请刷新后重试")
        if current.get("id") == rid and current.get("state") in {"recording", "starting", "stopping"}:
            raise ValueError("录制仍在进行，不能删除")
        for path in (package, meta_path):
            try:
                path.unlink()
            except FileNotFoundError:
                pass
        return {"ok": True, "id": rid}

def _stop_recording_on_exit():
    try:
        status = recording_status()
        if status.get("state") not in {"recording", "starting", "stopping"}:
            return
        rid = clean(status.get("id")).strip()
        if not _valid_record_id(rid):
            return
        _write_record_control({"action": "stop", "id": rid})
        _wait_record_status(
            lambda s: s.get("id") == rid and s.get("state") in {"stopped", "error"},
            5.0,
        )
    except Exception:
        pass

def _resolve_log(file_id):
    if not isinstance(file_id, str) or not file_id: return None
    try:
        target = (ROOT / file_id).resolve()
    except OSError:
        return None
    for _, _, base in LOG_GROUPS:
        base = base.resolve()
        if base.is_file():
            if target == base: return target
        else:
            try:
                if target.is_relative_to(base) and target.is_file() and target.suffix == ".log":
                    return target
            except OSError:
                return None
    return None

def list_logs():
    # 脚本在启动器日志里打印了 "[direct] 标题 -> 日志路径"；用它把文件名换回中文步骤名。
    titles = {}
    for line in _tail_text(LOG, 512 * 1024).splitlines():
        m = re.match(r"^\[direct\] (.+) -> (.+)$", line)
        if not m:
            continue
        try:
            titles[str(Path(m.group(2)).resolve())] = m.group(1)
        except OSError:
            continue
    entries = []
    for group_id, group_name, base in LOG_GROUPS:
        targets = [base] if base.is_file() else (sorted(base.glob("*.log"), key=lambda p: p.stat().st_mtime, reverse=True) if base.is_dir() else [])
        for target in targets:
            try:
                st = target.stat()
            except OSError:
                continue
            entries.append({
                "id": target.relative_to(ROOT).as_posix(),
                "name": "启动器" if group_id == "launcher" else titles.get(str(target.resolve()), target.name),
                "group": group_id, "group_name": group_name,
                "size": st.st_size, "mtime": st.st_mtime,
            })
    return entries

def read_log(file_id, offset=0, tail=False):
    target = _resolve_log(file_id)
    if target is None or not target.is_file(): raise ValueError("日志不存在或不在允许目录")
    size = target.stat().st_size
    start = max(0, offset)
    reset = False
    if tail:
        start = max(0, size - TAIL_LOG_BYTES)
    if start > size:
        start, reset = 0, True
    with target.open("rb") as f:
        f.seek(start)
        data = f.read(MAX_LOG_BYTES)
        if start + len(data) < size:
            cut = data.rfind(b"\n")
            if cut >= 0: data = data[:cut + 1]
    return {"file": file_id, "content": data.decode("utf-8", errors="replace"),
            "offset": start + len(data), "size": size, "reset": reset, "eof": start + len(data) >= size}

class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_): pass
    def send_json(self, obj, code=200):
        self.send_json_bytes(json.dumps(obj, ensure_ascii=False).encode(), code)

    def send_json_bytes(self, data, code=200):
        self.send_response(code); self.send_header("Content-Type", "application/json; charset=utf-8"); self.send_header("Content-Length", str(len(data))); self.send_header("Cache-Control", "no-store"); self.end_headers(); self.wfile.write(data)
    def do_GET(self):
        parsed = urlparse(self.path)
        path, query = parsed.path, parse_qs(parsed.query)
        if path == "/api/launch/status": return self.send_json(status())
        if path == "/api/teleop/status": return self.send_json(teleop_status())
        if path == "/api/waypoints/options": return self.send_json(waypoint_options())
        if path == '/api/waypoints/capture':
            try:
                return self.send_json(waypoint_capture(query.get('action', ['poll'])[0]))
            except ValueError as e:
                return self.send_json({'error': str(e)}, 400)
        if path == "/api/waypoints/status": return self.send_json(waypoint_status())
        if path == "/api/record/status": return self.send_json(recording_status())
        if path == "/api/recordings": return self.send_json({"recordings": recording_list()})
        if path in {"/api/recordings/data", "/api/recordings/download"}:
            rid = (query.get("id") or [""])[0]
            found = _find_recording(rid)
            if found is None:
                return self.send_error(404)
            package, _, saved = found
            if path.endswith("/download") and not saved:
                return self.send_error(409, "Recording has not been saved")
            try:
                data = package.read_bytes()
            except FileNotFoundError:
                return self.send_error(404)
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            if path.endswith("/download"):
                self.send_header(
                    "Content-Disposition",
                    f'attachment; filename="srm27_nav_debug_{rid}.json"',
                )
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
            return
        if path == "/api/live": return self.send_json_bytes(live_snapshot(encoded=True))
        if path == "/api/live/map":
            if not LIVE_MAP.is_file(): return self.send_error(404)
            data = LIVE_MAP.read_bytes()
            self.send_response(200); self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data))); self.end_headers(); self.wfile.write(data); return
        if path == "/api/launch/logs": return self.send_json({"logs": list_logs()})
        if path == "/api/launch/log":
            file_id = (query.get("file") or [""])[0]
            if not file_id: return self.send_json({"log": status()["log_tail"]})
            target = _resolve_log(file_id)
            if target is None or not target.is_file(): return self.send_error(404)
            if (query.get("download") or ["0"])[0] in {"1", "true"}:
                data = target.read_bytes()
                self.send_response(200); self.send_header("Content-Type", "text/plain; charset=utf-8")
                self.send_header("Content-Disposition", f'attachment; filename="{target.name}"')
                self.send_header("Content-Length", str(len(data))); self.end_headers(); self.wfile.write(data); return
            try: offset = int((query.get("offset") or ["0"])[0])
            except ValueError: offset = 0
            try:
                payload = read_log(file_id, offset, (query.get("tail") or ["0"])[0] in {"1", "true"})
            except ValueError as e:
                return self.send_json({"error": str(e)}, 404)
            return self.send_json(payload)
        if path == "/api/launch/options":
            payload = {
                "maps": sorted(available_maps()),
                "maps_by_mode": {
                    "sim": sorted(available_maps("sim")),
                    "real": sorted(available_maps("real")),
                },
                "worlds": sorted(available_worlds()),
                "dynamic_obstacle_maps": DYNAMIC_OBSTACLE_MAPS,
                "obstacle_profiles": OBSTACLE_PROFILES,
                "robot_models": ROBOT_MODELS,
                "dongshao_modes": ["normal", "passage"],
                "frontends": sorted(FRONTENDS),
                "backends": sorted(BACKENDS),
                "planners": sorted(PLANNERS),
                "smoothers": sorted(SMOOTHERS),
                "controllers": sorted(CONTROLLERS),
                "optimizations": sorted(OPTIMIZATIONS),
                "behavior_trees": behavior_trees(),
            }
            payload.update(pcd_options())
            payload["point_lio_sources"] = point_lio_sources()
            return self.send_json(payload)
        if path == "/api/passage/maps":
            return self.send_json({"maps": passage_map_options()})
        if path == "/api/passage/map":
            name = (query.get("name") or [""])[0]
            try:
                return self.send_json(passage_map(name))
            except ValueError as e:
                return self.send_json({"error": str(e)}, 400)
        if path == "/api/semantic/map":
            name = (query.get("name") or [""])[0]
            try:
                result = passage_map(name)
                return self.send_json({"name": result["name"], "width": result["width"],
                                       "height": result["height"], "resolution": result["resolution"],
                                       "origin": result["origin"], "values_b64": result["values_b64"],
                                       "negate": result["negate"], "semantic": result["semantic"]})
            except ValueError as e:
                return self.send_json({"error": str(e)}, 400)
        if path == '/api/version':
            return self.send_json({'name': 'nav_debug', 'version': VERSION})
        if path == '/nav_debug/web/index.html':
            # 兼容迁移前已打开的旧服务页面，回到新的静态资源根目录。
            self.send_response(302)
            self.send_header('Location', '/')
            self.end_headers()
            return
        if path in ('/', '/nav-debug.html'):
            path = '/index.html'
        target = (STATIC / path.lstrip('/')).resolve()
        if not target.is_relative_to(STATIC) or not target.is_file():
            return self.send_error(404)
        types = {'.html': 'text/html; charset=utf-8', '.js': 'text/javascript; charset=utf-8',
                 '.css': 'text/css; charset=utf-8', '.png': 'image/png', '.txt': 'text/plain; charset=utf-8'}
        data = target.read_bytes()
        self.send_response(200)
        self.send_header('Content-Type', types.get(target.suffix, 'application/octet-stream'))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)
    def do_POST(self):
        path=urlparse(self.path).path
        try:
            n=int(self.headers.get("Content-Length", "0")); c=json.loads(self.rfile.read(n) or b"{}")
            if path in ("/api/launch/disturb-localization", "/api/decision/damage"):
                host = self.headers.get("Host", "")
                if (self.client_address[0] != "127.0.0.1"
                        or host not in (f"localhost:{PORT}", f"127.0.0.1:{PORT}")
                        or self.headers.get("Origin") != "http://" + host):
                    raise ValueError("仿真操作仅支持本机调试台")
                if path == "/api/decision/damage":
                    return self.send_json(damage_ul(c))
                return self.send_json(disturb_localization(c))
            if path == "/api/decision/start-match":
                host = self.headers.get("Host", "")
                if (self.client_address[0] != "127.0.0.1"
                        or host not in (f"localhost:{PORT}", f"127.0.0.1:{PORT}")
                        or self.headers.get("Origin") != "http://" + host):
                    raise ValueError("仿真操作仅支持本机调试台")
                return self.send_json(start_ul_match(c))
            if path == "/api/basic":
                host = self.headers.get("Host", "")
                if (self.client_address[0] != "127.0.0.1" or
                        host not in (f"localhost:{PORT}", f"127.0.0.1:{PORT}") or
                        self.headers.get("Origin") != "http://" + host):
                    raise ValueError("基础测试仅支持本机 localhost 或 127.0.0.1 访问")
                return self.send_json(basic_test(c))
            if path == "/api/mapping/prior": return self.send_json(build_mapping_prior(c))
            if path == "/api/mapping/save": return self.send_json(save_mapping(c))
            if path == "/api/passage/profile": return self.send_json(save_passage_profile(c))
            if path == "/api/semantic/map": return self.send_json(save_semantic_map(c))
            if path == "/api/launch/validate": return self.send_json({"valid": True, "command": shell_display(build_command(c))})
            if path == "/api/teleop/start": return self.send_json(start_teleop(c.get("frame", "body")))
            if path == "/api/teleop/speed": return self.send_json(set_teleop_speed(c.get("speed")))
            if path == "/api/teleop/key": return self.send_json(teleop_key(c.get("key")))
            if path == "/api/teleop/heartbeat": return self.send_json(teleop_heartbeat())
            if path == "/api/teleop/stop": return self.send_json(stop_teleop())
            if path == "/api/launch/start": return self.send_json(start(c, bool(c.get("dry_run"))), 200)
            if path == "/api/launch/stop": return self.send_json(stop())
            if path == "/api/launch/cleanup": return self.send_json(cleanup())
            if path == "/api/waypoints/start": return self.send_json(start_waypoint_mission(c), 200)
            if path == '/api/waypoints/save': return self.send_json(save_waypoints(c))
            if path == '/api/waypoints/delete': return self.send_json(delete_waypoint(c))
            if path == "/api/waypoints/stop": return self.send_json(stop_waypoint_mission())
            if path == "/api/record/start": return self.send_json(record_start())
            if path == "/api/record/stop": return self.send_json(record_stop())
            if path == "/api/recordings/save":
                return self.send_json(recording_save(clean(c.get("id")).strip()))
            if path in ("/api/recordings/delete", "/api/recordings/discard"):
                host = self.headers.get("Host", "")
                if (self.client_address[0] != "127.0.0.1"
                        or host not in (f"localhost:{PORT}", f"127.0.0.1:{PORT}")
                        or self.headers.get("Origin") != "http://" + host):
                    raise ValueError("删除录制仅支持本机调试台")
                if not isinstance(c, dict) or set(c) != {"id"}:
                    raise ValueError("仅允许指定一个录制 id")
                remove = recording_delete if path.endswith("/delete") else recording_discard
                return self.send_json(remove(c["id"]))
            self.send_error(404)
        except Exception as e: self.send_json({"valid":False, "error":str(e)}, 400)

if __name__ == "__main__":
    # 先绑定端口；重复启动失败时不要碰已有采集器的录制控制文件。
    server = ThreadingHTTPServer((HOST, PORT), Handler)
    RECORD_PENDING.mkdir(parents=True, exist_ok=True)
    RECORD_SAVED.mkdir(parents=True, exist_ok=True)
    try:
        RECORD_CONTROL.unlink()
    except FileNotFoundError:
        pass
    atexit.register(_stop_recording_on_exit)
    print(f"SRM27 Nav Debug v{VERSION} 正式版: http://{HOST}:{PORT}/", flush=True)
    with server:
        server.serve_forever()
