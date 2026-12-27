#!/usr/bin/env python3
"""无通道 Gazebo 验收：定位后端断流，或 MINCO 输入里程计短时跳变。"""
import argparse
import gzip
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess as sp
import sys
import tempfile
import time
from types import SimpleNamespace

import psutil
import yaml

from navigation_report import fault_score, telemetry
from run_slalom_acceptance import HERE, MAP, NS, idle, launch_commands, monitor, prepare, snapshot, stack


FAULT_TOPIC = 'acceptance/minco_odom'
# (x offset in odom, yaw offset in degrees); do not change the deployed thresholds.
OFFSETS = {'position': (1., 0.), 'yaw': (0., 55.), 'yaw75': (0., 75.)}
BURST_NS = 200_000_000


def offset_pose(pose, mode):
    dx, degrees = OFFSETS[mode]
    pose.position.x += dx
    q = pose.orientation
    a = math.radians(degrees) / 2
    c, s = math.cos(a), math.sin(a)
    # Left multiplication: rotate about odom Z, preserving roll and pitch.
    q.x, q.y, q.z, q.w = (c * q.x - s * q.y, s * q.x + c * q.y,
                          c * q.z + s * q.w, c * q.w - s * q.z)


def planar(pose):
    q = pose.orientation
    return (pose.position.x, pose.position.y,
            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


def valid_jump(injection):
    dx, degrees = OFFSETS[injection['mode']]
    x, y, yaw = injection['raw']
    u, v, angle = injection['modified']
    return (injection['frames'] > 0 and injection['restored_ns'] - injection['first_ns'] >= BURST_NS
            and abs(u - x - dx) < 1e-6 and abs(v - y) < 1e-6
            and abs(math.remainder(angle - yaw - math.radians(degrees), math.tau)) < 1e-6)


def verify_jump_config(root):
    def plugin(server, name):
        data = yaml.safe_load((root / (server + '.yaml')).read_text())
        return data[NS + server]['ros__parameters'][name]
    follow = plugin('controller_server', 'FollowPath')
    grid = plugin('planner_server', 'GridBased')
    if (follow['odom_topic'] != FAULT_TOPIC or grid['odom_topic'] != FAULT_TOPIC
            or follow['state']['max_position_jump'] != .75 or follow['state']['max_yaw_jump'] != 1.2):
        raise RuntimeError('MINCO 里程计隔离或原跳变阈值核验失败')


def owned_backend(nav):
    candidates = [p for p in psutil.Process(nav.pid).children(recursive=True)
                  if p.name() == 'srm27_zlocalization_backend_node']
    if len(candidates) != 1:
        raise RuntimeError('本次导航进程树中没有唯一的定位后端，拒绝注入')
    backend, = candidates
    env = backend.environ()
    if (nav.poll() is not None or env.get('ROS_DOMAIN_ID') != '86'
            or env.get('ROS_LOCALHOST_ONLY') != '1' or env.get('IGN_PARTITION') != 'nav27_accept_86'
            or backend.status() == psutil.STATUS_STOPPED):
        raise RuntimeError('无法确认仿真进程归属，拒绝注入')
    return backend


def camera(scene):
    # The stock competition camera is not centered on this translated fixture.
    cfg = scene / 'gui.config'
    source = Path('install/srm27_gazebo_simulator/share/srm27_gazebo_simulator/resource/ign/gui.config')
    cfg.write_text(re.sub(r'<camera_pose>.*?</camera_pose>',
                          '<camera_pose>2.2 0.5 6.5 0 1.57 0</camera_pose>', source.read_text()))
    sim = scene / 'sim.yaml'
    data = yaml.safe_load(sim.read_text())
    data['gui_config'] = str(cfg)
    sim.write_text(yaml.safe_dump(data))


def watch(node, nav, run, args, root, processes, resources):
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import Twist
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock

    clock = running = trigger = previous = None
    pause_s = args.pause_seconds
    injected = {}
    backend = None
    phase = None
    zero_observed = False

    def tick(msg):
        nonlocal clock
        clock = (msg.clock.sec + msg.clock.nanosec * 1e-9, time.monotonic())

    def diagnostic(msg):
        nonlocal running, phase
        for status in msg.status:
            v = {kv.key: kv.value for kv in status.values}
            current = v.get('localization_gate')
            if current is None:
                continue
            running = time.monotonic() if current == 'running' else None
            if current != phase:
                phase = current
                print(f"[控制器] {phase}，执行代次 {v.get('execution_epoch')}", flush=True)

    def command(msg):
        nonlocal backend, zero_observed, trigger
        speed = math.hypot(msg.linear.x, msg.linear.y)
        if injected and not zero_observed and speed <= .001:
            zero_observed = True
            print('[速度出口] 平移命令已归零（也可能是正常到点），实际停稳由真值判分', flush=True)
        now = time.monotonic()
        if (injected or clock is None or now - clock[1] > .1 or running is None
                or now - running > .1 or not math.isfinite(speed) or speed < .6):
            return
        if args.fault != 'pause':
            trigger = (now, speed)
            return
        backend = owned_backend(nav)
        injected.update(inject=clock[0], start=now, trigger_mps=speed, requested_s=pause_s)
        backend.suspend()
        injected['start'] = time.monotonic()
        print(f'[注入] 平移命令 {speed:.2f} m/s，暂停仿真定位后端 {pause_s:.2f} 秒', flush=True)

    def relay(msg):
        nonlocal previous
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        now = time.monotonic()
        if (not injected and previous and trigger and now - trigger[0] < .1
                and running and now - running < .1 and clock and now - clock[1] < .1):
            listeners = {info.node_name for info in node.get_subscriptions_info_by_topic(NS + FAULT_TOPIC)}
            if (not {'controller_server', 'planner_server'} <= listeners
                    or node.count_publishers(NS + FAULT_TOPIC) != 1):
                raise RuntimeError('注入话题必须由测试独占发布且两个 MINCO 插件均已订阅')
            injected.update(mode=args.fault, inject=clock[0], trigger_mps=trigger[1],
                            first_ns=stamp, frames=0, previous=previous)
        restoring = False
        if injected and 'end' not in injected:
            if stamp - injected['first_ns'] < BURST_NS:
                raw = planar(msg.pose.pose)
                offset_pose(msg.pose.pose, args.fault)
                if not injected['frames']:
                    modified = planar(msg.pose.pose)
                    injected.update(raw=raw, modified=modified,
                                    step_m=math.dist(previous[:2], modified[:2]),
                                    step_deg=math.degrees(math.remainder(modified[2] - previous[2], math.tau)))
                    print(f"[注入] MINCO 里程计：相邻帧平移 {injected['step_m']:.3f} m，"
                          f"航向变化 {injected['step_deg']:.2f}°，保持偏置 0.20 s")
                injected['frames'] += 1
            else:
                restoring = True
        previous = planar(msg.pose.pose)
        publisher.publish(msg)
        if restoring:
            injected.update(end=clock[0], restored_ns=stamp)
            (root / 'injection.json').write_text(json.dumps(injected, indent=2) + '\n')
            print(f"[撤扰] 共 {injected['frames']} 帧，已恢复原始里程计；不代表控制器已经放行")

    if args.fault != 'pause':
        from nav_msgs.msg import Odometry
        publisher = node.create_publisher(Odometry, NS + FAULT_TOPIC, 10)
        node.create_subscription(Odometry, NS + 'odometry', relay, qos_profile_sensor_data)
    node.create_subscription(Clock, '/clock', tick, qos_profile_sensor_data)
    node.create_subscription(DiagnosticArray, NS + 'FollowPath/diagnostics', diagnostic, qos_profile_sensor_data)
    node.create_subscription(Twist, NS + 'cmd_vel_sim', command, qos_profile_sensor_data)
    deadline = time.monotonic() + 120
    sample_at = 0
    try:
        while run.poll() is None:
            now = time.monotonic()
            # Never depend on ROS time or the arrival of a new packet to resume the backend.
            if backend is not None and now - injected['start'] >= pause_s:
                backend.resume()
                backend = None
                injected['end'] = time.monotonic()
                (root / 'injection.json').write_text(json.dumps(injected, indent=2) + '\n')
                print('[恢复] 后端已恢复，等待可信状态和新路径', flush=True)
            if now > deadline:
                raise RuntimeError('验收进程超时')
            if now >= sample_at:
                monitor(processes, resources)
                sample_at = now + .5
            rclpy.spin_once(node, timeout_sec=.01)
    finally:
        if backend is not None:
            backend.resume()
    return injected


def evaluate(root, run_code, injection):
    route = root / 'run'
    result = json.loads((route / 'result.json').read_text())
    with gzip.open(route / 'telemetry.jsonl.gz', 'rt') as stream:
        events = [json.loads(line) for line in stream]
    report = telemetry(events, 50, require_backend=True)
    checks = report['checks'] = dict(result['checks'])
    report['legs'] = [{k: leg[k] for k in ('outcome', 'goal_error_m', 'recoveries',
                                           'post_result_peak_speed_mps')} for leg in result.get('legs', [])]
    checks['one_goal_reached_without_recovery'] = (
        run_code == 0 and len(result.get('legs', [])) == 1 and result['legs'][0]['recoveries'] == 0
        and sum(e['event'] == 'goal_sent' for e in events) == 1)
    checks['injected_and_restored'] = 'end' in injection
    if checks['injected_and_restored']:
        start = injection['inject']
        score = report['fault'] = fault_score(events, start, automatic=True)
        checks['sequence_ok'] = score['sequence_ok']
        times = score['times']
        checks['moving_before_fault'] = any(
            e['event'] == 'truth' and start - .15 <= e['sim'] < start and e['speed'] > .03
            for e in events)
        jump = 'mode' in injection
        reason = 'odom_invalid' if jump else 'projection_timeout'
        checks[reason] = any(
            e['event'] == 'controller' and e['sim'] == times.get('stop_request')
            and e['values'].get('localization_gate') == reason for e in events)
        # A new hold (e.g. not_stopped) invalidates evidence from an earlier planning attempt.
        window = []
        for event in events:
            if not times.get('stable', math.inf) <= event['sim'] <= times.get('commit', -1):
                continue
            phase = event.get('values', {}).get('localization_gate')
            if phase and phase not in ('await_new_path', 'await_validated_trajectory', 'running'):
                window.clear()
            else:
                window.append(event)
        checks['new_path_and_trajectory'] = fresh_plan(window, events, start)
        if jump:
            report['odom_jump'] = injection
            during = [e for e in events if start <= e['sim'] < injection['end']]
            speeds = [e['speed'] for e in during if e['event'] == 'truth']
            phases = sorted({e['values']['localization_gate'] for e in during
                             if e['event'] == 'controller' and e['values'].get('localization_gate')})
            checks['jump_observed'] = bool(speeds and phases and valid_jump(injection))
            if speeds:
                report['during_jump'] = dict(phases=phases, min_mps=min(speeds), max_mps=max(speeds))
                print(f"[扰动期间] 控制器 {phases}，真值速度 {min(speeds):.3f}–{max(speeds):.3f} m/s")
            checks['detected_before_restore'] = start <= times.get('stop_request', math.inf) < injection['end']
            checks['released_after_restore'] = times.get('commit', -1) > injection['end']
            if not checks['detected_before_restore']:
                print('[未检出] 撤扰前未观察到保护停车，正常到点也不算恢复通过')
        else:
            report['pause_wall_s'] = injection['end'] - injection['start']
        print('相对注入的仿真时间（仅统计保护停车及恢复，不计正常到点停车）：')
        for key, label in [('stop_request', '停车请求'), ('zero', '最终命令归零'), ('stopped', '真值停稳'),
                           ('trusted', '后端可信帧' if jump else '恢复可信'), ('stable', '持续稳定'), ('commit', '新代放行'),
                           ('resumed', '真值续行')]:
            print(f'  {label}: ' + (f'+{times[key] - start:.3f} s' if key in times else '缺失'))
    report['passed'] = not report['errors'] and all(checks.values())
    if report['legs']:
        print(f"真值到点误差：{report['legs'][0]['goal_error_m']:.3f} m")
    (root / 'fault.json').write_text(json.dumps(report, allow_nan=False, indent=2) + '\n')
    if not report['passed']:
        print('FAIL：', [k for k, v in checks.items() if not v], report['errors'],
              report.get('fault', {}).get('violations', []))
    return report['passed']


def fresh_plan(window, events, start):
    old = {(e['epoch'], e['version']) for e in events if e['event'] == 'request' and e['sim'] < start}
    requests, replies = set(), set()
    planned = accepted = False
    for e in window:
        if e['event'] == 'plan':
            planned = True
        if e['event'] == 'request' and planned:
            requests.add((e['epoch'], e['version']))
        if e['event'] == 'trajectory':
            replies.add((e['epoch'], e['version']))
        if e['event'] == 'controller' and e['values'].get('localization_gate') == 'running':
            accepted = e['values'].get('external_validation_result') == 'accepted'
            break
    return accepted and bool((requests & replies) - old)


def experiment(root, scene, processes, args):
    import rclpy
    from rclpy.signals import SignalHandlerOptions

    route = root / 'run'
    route.mkdir()
    meta = dict(test='short_backend_pause' if args.fault == 'pause' else args.fault,
                guard=True, source='topic', hz=50, prior=False, gui=args.gui, pause_seconds=args.pause_seconds)
    (route / 'meta.json').write_text(json.dumps(meta, indent=2))
    command = [sys.executable, HERE / 'stress_grid_navigation.py', scene, 'route', route,
               '--route-timeout', '18', '--settle', '.75', '--check-zlio', '--require-backend',
               '--forbid-contact-with', MAP.name, '--run-metadata', route / 'meta.json',
               '--goal', '4.4', '.8']
    for path in [scene.parent / 'rmul_slalom.pgm', scene.parent / 'rmul_slalom.yaml',
                 scene / 'world.sdf', root / 'commands.json', *root.glob('*.yaml'),
                 HERE / 'localization_guard_route.xml']:
        command.extend(['--snapshot', path])
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('nav_acceptance_fault_observer')
    try:
        with (route / 'trace.log').open('w') as stream, (root / 'resources.jsonl').open('w') as resources:
            run = sp.Popen(command, stdout=stream, stderr=sp.STDOUT)
            try:
                injection = watch(node, processes[1], run, args, root, processes, resources)
            finally:
                if run.poll() is None:
                    run.terminate()
                    run.wait(timeout=8)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if not (route / 'result.json').exists():
        raise RuntimeError(f'评测器未保存结果，查看 {route}/trace.log')
    return evaluate(root, run.returncode, injection)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gui', action='store_true', help='打开 Gazebo 俯视窗口')
    parser.add_argument('--fault', choices=['pause', *OFFSETS], default='pause',
                        help='pause 后端断流；position 里程计 x +1 m；yaw +55°；yaw75 +75° 对照')
    parser.add_argument('--pause-seconds', type=float, help='断流墙钟秒数，0.30–1.00')
    args = parser.parse_args()
    if args.fault == 'pause' and args.pause_seconds is None:
        args.pause_seconds = .45
    if args.fault != 'pause' and args.pause_seconds is not None:
        parser.error('--pause-seconds 仅适用于 pause')
    if args.fault == 'pause' and not .30 <= args.pause_seconds <= 1.0:
        parser.error('暂停时长必须在 0.30–1.00 秒之间')
    Path('.cache').mkdir(exist_ok=True)
    root = Path(tempfile.mkdtemp(prefix='nav-recovery-', dir='.cache')).resolve()
    print(f'本次验收目录：{root}', flush=True)
    os.environ.update(ROS_DOMAIN_ID='86', ROS_LOCALHOST_ONLY='1', IGN_PARTITION='nav27_accept_86',
                      GZ_PARTITION='nav27_accept_86', ROS_LOG_DIR=str(root / 'logs'))
    idle()
    with (root / 'preflight.json').open('w') as stream:
        sp.run([sys.executable, HERE.parent / 'smoke/check_nav_baseline.py'], stdout=stream, check=True)
    scene = prepare(root, 50, True)
    if args.fault != 'pause':
        path = root / 'params.yaml'
        config = yaml.safe_load(path.read_text())
        config['controller_server']['ros__parameters']['FollowPath']['odom_topic'] = FAULT_TOPIC
        path.write_text(yaml.safe_dump(config))
    if args.gui:
        camera(scene)
    commands = launch_commands(root, scene, 'topic', True, gui=args.gui)
    print('启动无通道 Gazebo，核对定位保护、控制器和规划器参数…', flush=True)
    with stack(root, commands) as processes:
        with (root / 'nav.log').open(errors='replace') as log:
            deadline = time.monotonic() + 90
            while not any('lifecycle_manager_navigation' in line and 'Managed nodes are active' in line
                          for line in log):
                if time.monotonic() > deadline or any(p.poll() is not None for p in processes):
                    raise RuntimeError(f'导航未激活，查看 {root}/nav.log')
                time.sleep(.25)
        snapshot(root, SimpleNamespace(hz=50, source='topic', guard=True, baseline=False))
        if args.fault != 'pause':
            verify_jump_config(root)
        print('发送单一目标 (4.4, 0.8)，等待车体运动…', flush=True)
        passed = experiment(root, scene, processes, args)
    idle()
    print(('PASS：扰动后停稳、重新规划、继续原目标并到点，无接触。' if passed else 'FAIL：验收未通过。'),
          f'报告：{root}/fault.json')
    return int(not passed)


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))
    raise SystemExit(main())
