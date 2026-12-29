"""Select this workspace's ROS / Gazebo processes from Linux argv and process ancestry."""
import argparse
import os
import re
import signal
import sys
import time
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(os.environ.get('SRM27_WS_DIR') or Path(__file__).resolve().parents[2]).resolve()
DEFAULT_NS = 'red_standard_robot1'
NAV = set("""
controller_server planner_server smoother_server behavior_server bt_navigator waypoint_follower
velocity_smoother map_server amcl slam_toolbox async_slam_toolbox_node sync_slam_toolbox_node
lifecycle_manager component_container component_container_isolated static_transform_publisher
terrainAnalysis terrainAnalysisExt loam_interface sensor_scan_generation sensor_scan_generation_node
small_gicp_relocalization small_gicp_relocalization_node pointcloud_to_laserscan
pointcloud_to_laserscan_node ign_sim_pointcloud_tool ign_sim_pointcloud_tool_node cmd_mux
fake_vel_transform_node zlio_node pointlio_mapping zlio_bridge.py imu_saturation_guard.py
gimbal_joint_state_relay.py gimbal_spin_gate.py cloud_avoidance.py passage_spin_guard.py
srm27_zlocalization_backend_node
""".split())
NAV_LAUNCH = {'nav_srm_simulation_launch.py', 'nav_simulation_launch.py', 'nav_srm_real_launch.py',
              'nav2_stack_launch.py', 'sim_slam_launch.py'}
KINDS = {'nav': {'nav', 'nav-launch', 'referee', 'behavior'}, 'gzb': {'gazebo', 'bridge'},
         'rviz': {'rviz'}}


@dataclass(frozen=True)
class Process:
    pid: int
    parent: int
    start: int
    argv: tuple
    cwd: str


def stat(pid):
    fields = Path(f'/proc/{pid}/stat').read_bytes().rsplit(b')', 1)[1].split()
    if fields[0] in (b'Z', b'X'):
        raise ProcessLookupError
    return int(fields[1]), int(fields[19])


def snapshot():
    result = {}
    with os.scandir('/proc') as entries:
        for entry in entries:
            if not entry.name.isdecimal():
                continue
            pid = int(entry.name)
            try:
                if entry.stat().st_uid != os.getuid() or pid == os.getpid():
                    continue
                parent, start = stat(pid)
                path = Path(entry.path)
                argv = (path / 'cmdline').read_bytes().rstrip(b'\0').split(b'\0')
                if argv[0]:
                    result[pid] = Process(pid, parent, start, tuple(map(os.fsdecode, argv)),
                                          os.readlink(path / 'cwd'))
            except (OSError, ValueError, IndexError):
                continue
    return result


def option(argv, name, default=None):
    for token in reversed(argv):
        if token.startswith(name + ':='):
            return token[len(name) + 2:].strip('/')
    return default


def identify(proc, pattern=None):
    """Return (role, namespace). Never interpret shell commands or arbitrary argument substrings."""
    args = proc.argv
    if re.fullmatch(r'python[0-9.]*|ruby[0-9.]*', os.path.basename(args[0])) and len(args) > 1:
        args = args[1:]
    exe = os.path.basename(args[0])
    local = proc.cwd == str(ROOT) or proc.cwd.startswith(str(ROOT) + '/')
    if not local and not args[0].startswith(str(ROOT) + '/'):
        return None
    ns = option(args, '__ns')
    if exe == 'ros2':
        if args[1:4] == ('run', 'srm27_behavior', 'ul_referee_sim.py'):
            return 'referee', ns
        if args[1:3] == ('topic', 'pub') and 'geometry_msgs/msg/Twist' in args:
            for token in args:
                if token.startswith('/') and token.endswith('/rotation_cmd'):
                    return 'nav', token[:-len('/rotation_cmd')].strip('/')
        if len(args) < 4 or args[1] != 'launch':
            return None
        package, launch = args[2:4]
        if package == 'srm27_gazebo_simulator' and launch == 'srm_sim.launch.py':
            return 'gazebo', option(args, 'robot_name', DEFAULT_NS)
        if package == 'srm27_behavior' and launch == 'srm27_behavior_launch.py':
            return 'behavior', option(args, 'namespace', DEFAULT_NS)
        if package == 'srm27_nav_bringup' and launch == 'rviz_launch.py':
            return 'rviz', option(args, 'namespace', '')
        if pattern is not None:
            matches = pattern.search(' '.join(args))
        else:
            matches = package == 'srm27_nav_bringup' and launch in NAV_LAUNCH
        if matches:
            default = '' if launch in ('nav_srm_real_launch.py', 'nav2_stack_launch.py') else DEFAULT_NS
            return 'nav-launch', option(args, 'namespace', default)
        return None
    if exe in ('rviz', 'rviz2'):
        if ns is not None or any(a.startswith(str(ROOT) + '/') and a.endswith('.rviz') for a in args):
            return 'rviz', ns if ns is not None else DEFAULT_NS
    # Ignition rewrites argv[0] to a single title with the whole command. It has no __ns.
    if (args[0].startswith(('ign gazebo ', 'gz sim ')) or
            (exe, args[1:2]) in (('ign', ('gazebo',)), ('gz', ('sim',))) or
            exe in ('gazebo', 'gzserver', 'gzclient')):
        if any(str(ROOT) + '/' in token for token in args):
            return 'gazebo', None
    if exe == 'parameter_bridge' and any(a.startswith('/clock@rosgraph_msgs/msg/Clock[') for a in args):
        return 'bridge', ns if ns is not None else DEFAULT_NS
    if ns is None:
        return None
    if exe in ('parameter_bridge', 'srm_velocity_adapter', 'robot_state_publisher'):
        return 'bridge', ns
    if exe == 'ul_referee_sim.py':
        return 'referee', ns
    if exe in ('srm27_behavior_server', 'srm27_behavior_client'):
        return 'behavior', ns
    if exe in NAV:
        return 'nav', ns
    return None


def select(processes, kind, namespace, pattern=None, previous=()):
    roles = KINDS.get(kind, {kind})
    children = defaultdict(list)
    found = set()
    identified = {}
    for p in processes.values():
        children[p.parent].append(p.pid)
        role = identify(p, pattern)
        if role:
            identified[p.pid] = role
            if role[0] in roles and role[1] == namespace:
                found.add(p.pid)
        # Keep known descendants after their parent has exited and they have been reparented.
        if (p.pid, p.start) in previous:
            found.add(p.pid)
    if 'gazebo' in roles:
        for pid, role in identified.items():
            if role != ('gazebo', None):
                continue
            parent = processes[pid].parent
            while parent in processes and parent not in identified:
                parent = processes[parent].parent
            if parent not in identified and namespace == DEFAULT_NS:
                found.add(pid)
    queue = list(found)
    while queue:
        for child in children[queue.pop()]:
            if child not in found:
                found.add(child)
                queue.append(child)
    return {(pid, processes[pid].start) for pid in found}


def send(targets, sig):
    for pid, start in sorted(targets):
        try:
            # Pin the PID before checking its birth time. Never signal a replacement process.
            fd = os.pidfd_open(pid)
            try:
                if stat(pid)[1] == start:
                    signal.pidfd_send_signal(fd, sig)
            finally:
                os.close(fd)
        except (FileNotFoundError, ProcessLookupError):
            pass
        except OSError as exc:
            print(f'[警告] PID {pid} {sig.name} 失败，{exc}', file=sys.stderr)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('kind', choices=sorted(set(KINDS).union(*KINDS.values())))
    parser.add_argument('--running', action='store_true', help='仅检查，存在匹配进程时返回 0')
    args = parser.parse_args()
    ns = (os.environ.get('ROBOT_NS') or DEFAULT_NS).strip('/')
    if ns and not re.fullmatch(r'[\w]+(?:/[\w]+)*', ns):
        parser.error('ROBOT_NS 无效')
    seconds = os.environ.get('WAIT_SECONDS') or ('8' if args.kind == 'nav' else '5')
    if not seconds.isdecimal():
        parser.error('WAIT_SECONDS 必须是非负整数')
    override = os.environ.get('NAV_LAUNCH_PATTERN') if args.kind == 'nav' else None
    try:
        pattern = re.compile(override.replace('[[:space:]]', r'\s')) if override else None
    except re.error as exc:
        parser.error(f'NAV_LAUNCH_PATTERN 无效，{exc}')
    targets = select(snapshot(), args.kind, ns, pattern)
    if args.running:
        return 0 if targets else 1
    if not targets:
        print(f'[清理] /{ns} 未发现 {args.kind} 残留。')
        return 0
    for sig, wait in ((signal.SIGINT, int(seconds)), (signal.SIGTERM, 2), (signal.SIGKILL, 1)):
        print(f'[清理] /{ns} {args.kind} {sig.name} {sorted(pid for pid, _ in targets)}', flush=True)
        send(targets, sig)
        end = time.monotonic() + wait
        while True:
            targets = select(snapshot(), args.kind, ns, pattern, targets)
            if not targets:
                return 0
            remaining = end - time.monotonic()
            if remaining <= 0:
                break
            time.sleep(min(.2, remaining))
    print(f'[错误] /{ns} {args.kind} 仍有残留 {sorted(targets)}', file=sys.stderr)
    return 1


if __name__ == '__main__':
    sys.exit(main())
