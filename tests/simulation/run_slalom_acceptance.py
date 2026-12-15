#!/usr/bin/env python3
"""Serial, headless rmul_slalom Gazebo acceptance. Run from the sourced workspace root."""
import argparse
from contextlib import contextmanager
import json
import os
from pathlib import Path
import random
import shlex
import shutil
import signal
import subprocess as sp
import sys
import time
import xml.etree.ElementTree as ET

import psutil
import yaml


HERE = Path(__file__).resolve().parent
MAP = Path('maps/rmul_slalom').resolve()
PARAMS = Path('src/bringup/srm27_nav_bringup/config/simulation/nav2_params_srm_fakeyaw.yaml')
NS = '/red_standard_robot1/'


def prepare(root, hz, guard, baseline=False):
    # No prior: ZLIO starts at (0,0). Translate the whole fixture, not the measured poses.
    dest = root / MAP.name
    scene = dest / 'simulation'
    scene.mkdir(parents=True)
    sim = yaml.safe_load((MAP / 'simulation/sim.yaml').read_text())
    if sim.get('passage_model') or sim['robot']['yaw'] or sim['map_to_odom']['yaw']:
        raise ValueError('requires the zero-yaw static no-passage fixture')
    x, y = sim['robot']['x'], sim['robot']['y']
    world = ET.parse(MAP / 'simulation/world.sdf')
    model = world.find('./world/model[@name="rmul_slalom"]')
    if model is None or model.find('pose') is not None:
        raise ValueError('unexpected slalom world')
    ET.SubElement(model, 'pose').text = f'{-x} {-y} 0 0 0 0'
    world.write(scene / 'world.sdf')
    for k in ('robot', 'map_to_odom'):
        sim[k].update(x=0., y=0.)
    (scene / 'sim.yaml').write_text(yaml.safe_dump(sim))
    grid = yaml.safe_load((MAP / 'rmul_slalom.yaml').read_text())
    grid['origin'][0] -= x
    grid['origin'][1] -= y
    (dest / 'rmul_slalom.yaml').write_text(yaml.safe_dump(grid))
    shutil.copy(MAP / 'rmul_slalom.pgm', dest)
    goals = json.loads((MAP / 'simulation/goals.json').read_text())
    for pt in [goals['spawn'], goals['goal'], *goals['waypoints']]:
        pt['x'] -= x
        pt['y'] -= y
    (scene / 'goals.json').write_text(json.dumps(goals))
    if baseline:
        shutil.copy(PARAMS, root / 'params.yaml')
        return scene
    config = yaml.safe_load(PARAMS.read_text())
    control = config['controller_server']['ros__parameters']
    control['controller_frequency'] = float(hz)
    control['FollowPath']['diagnostics_period'] = 0.
    planner = config['planner_server']['ros__parameters']
    planner.setdefault('MincoPlanner', {})['diagnostics_period'] = 0.
    if guard:
        bt = config['bt_navigator']['ros__parameters']
        bt['default_nav_to_pose_bt_xml'] = str(HERE / 'localization_guard_route.xml')
    (root / 'params.yaml').write_text(yaml.safe_dump(config))
    return scene


def launch_commands(root, scene, source, guard, gui=False):
    dry = sp.check_output(['./scripts/bringup/start_sim_nav.sh', '--sim-config',
                           MAP / 'simulation/sim.yaml', '--no-gui', '--no-rviz',
                           '--no-chassis-spin', '--no-gimbal-spin', '--no-behavior',
                           '--lio', '--zloc-backend'], text=True,
                          env=dict(os.environ, DRY_RUN='1', PREKILL='0', OPEN_MODE='direct'))
    (root / 'dry.log').write_text(dry)
    commands = [['ros2', 'launch', *shlex.split(line.split('&& ros2 launch ')[1].split('; exec bash')[0])]
                for line in dry.splitlines() if '&& ros2 launch ' in line]
    if [cmd[2] for cmd in commands] != ['srm27_gazebo_simulator', 'srm27_nav_bringup']:
        raise RuntimeError('unexpected dry-run launch list')
    for cmd in commands:
        for i, arg in enumerate(cmd):
            cmd[i] = arg.replace(str(MAP), str(scene.parent))
            if arg.startswith('params_file:='):
                cmd[i] = f'params_file:={root}/params.yaml'
            elif arg.startswith('trajectory_source:='):
                cmd[i] = 'trajectory_source:=' + source
    if gui:
        commands[0][commands[0].index("gui:=false")] = "gui:=true"
    commands[1].append(f'localization_guard:={guard}')
    (root / 'commands.json').write_text(json.dumps(commands, indent=2))
    return commands


def idle():
    if sp.check_output(['ros2', 'node', 'list', '--no-daemon', '--spin-time', '1'], text=True).strip():
        raise RuntimeError('ROS domain not empty')
    for p in psutil.process_iter(['name']):
        name = p.info['name'] or ''
        if name in ('rviz2', 'gzserver', 'controller_server', 'planner_server', 'srm_velocity_adapter',
                    'parameter_bridge', 'zlio_node', 'srm27_zlocalization_backend_node', 'cc1plus',
                    'colcon', 'gmake', 'make') or name.startswith(('ign gazebo', 'gz sim')):
            raise RuntimeError(f'existing instance/build: {p}')


@contextmanager
def stack(root, commands):
    procs = []
    try:
        for name, cmd in zip(('sim', 'nav'), commands):
            with (root / f'{name}.log').open('w') as f:
                procs.append(sp.Popen(cmd, stdout=f, stderr=sp.STDOUT, start_new_session=True))
            time.sleep(1)
        yield procs
    finally:
        for sig, wait in [(signal.SIGINT, 5), (signal.SIGTERM, 2), (signal.SIGKILL, .1)]:
            for p in reversed(procs):
                try:
                    os.killpg(p.pid, sig)
                except ProcessLookupError:
                    pass
                p.poll()
            time.sleep(wait)
        for p in procs:
            p.wait(timeout=5)


def monitor(procs, stream):
    if psutil.virtual_memory().available < 1200 * 2**20 or any(p.poll() is not None for p in procs):
        raise RuntimeError('low memory or launch exited')
    rows = {}
    for p in procs:
        for child in psutil.Process(p.pid).children(recursive=True):
            try:
                with child.oneshot():
                    t = child.cpu_times()
                    rows[child.pid] = [child.name(), t.user + t.system, child.memory_info().rss,
                                       child.num_threads()]
            except psutil.NoSuchProcess:
                continue
    print(json.dumps([time.monotonic(), rows]), file=stream, flush=True)


def route(root, scene, seed, args, procs, resources):
    out = root / (f'seed{seed}' if seed else 'smoke')
    out.mkdir()
    rng = random.Random(seed)
    x, y = (round(rng.uniform(3.8, 4.8), 3), round(rng.uniform(.35, 1.3), 3)) if seed else (3.6, .6)
    meta = dict(route_seed=seed, hz=args.hz, source=args.source, guard=args.guard, prior=False,
                baseline=args.baseline,
                gui=False, spin=False, composition=False, initial_pose=False, command='xy_only')
    (out / 'meta.json').write_text(json.dumps(meta))
    cmd = [sys.executable, HERE / 'stress_grid_navigation.py', scene, 'route', out,
           '--route-timeout', '14', '--settle', '.75', '--check-zlio', '--require-backend',
           '--forbid-contact-with', MAP.name, '--run-metadata', out / 'meta.json',
           '--goal', str(x), str(y), '--goal', '0', '0']
    snapshots = [scene.parent / 'rmul_slalom.pgm', scene.parent / 'rmul_slalom.yaml',
                 scene / 'world.sdf', root / 'commands.json', *sorted(root.glob('*.yaml')),
                 Path('install/srm27_robot_description/share/srm27_robot_description/config/'
                      'srm27_sentry_cos_geometry.yaml'), HERE / 'localization_guard_route.xml' if args.guard
                 else Path('src/bringup/srm27_nav_bringup/nav2_bt/navigate_to_pose_w_replanning_and_recovery.xml')]
    for path in snapshots:
        cmd.extend(['--snapshot', path])
    with (out / 'trace.log').open('w') as f:
        p = sp.Popen(cmd, stdout=f, stderr=sp.STDOUT)
        try:
            while p.poll() is None:
                monitor(procs, resources)
                time.sleep(.5)
        finally:
            if p.poll() is None:
                p.terminate()
                p.wait(timeout=5)
    result = json.loads((out / 'result.json').read_text())
    print(out.name, result.get('error'), result['checks'], result.get('rtf'), flush=True)
    return p.returncode == 0


def snapshot(root, args):
    for name in ['controller_server', 'planner_server', 'backend_node', 'velocity_smoother']:
        # DDS graph discovery can be incomplete even after the first successful action.
        for spin in ('2', '3', '5'):
            try:
                text = sp.check_output(['ros2', 'param', 'dump', NS + name, '--no-daemon',
                                        '--spin-time', spin], text=True, timeout=18,
                                       stderr=sp.PIPE)
                break
            except (sp.CalledProcessError, sp.TimeoutExpired) as exc:
                if spin == '5':
                    raise RuntimeError(f'参数读取失败：{name}: {exc.stderr or exc}') from exc
                print(f'等待 DDS 发现 {name}，重试读取参数…', flush=True)
        (root / f'{name}.yaml').write_text(text)
        params = yaml.safe_load(text)[NS + name]['ros__parameters']
        if name == 'controller_server':
            follow = params['FollowPath']
            if (params['controller_frequency'] != args.hz or follow['trajectory_source'] != args.source
                    or follow['replan_frequency'] != 10
                    or follow['diagnostics_period'] != (.5 if args.baseline else 0)
                    or follow['localization_guard']['enabled'] != args.guard):
                raise RuntimeError('controller settings mismatch')
        if name == 'planner_server' and args.source == 'topic':
            grid = params['GridBased']
            if (grid['plugin'] != 'srm27_minco_planner::MincoPlanner' or grid['opt_frequency'] != 10
                    or grid['diagnostics_period'] != (.5 if args.baseline else 0)):
                raise RuntimeError('planner settings mismatch')
        if name == 'velocity_smoother' and params['smoothing_frequency'] != 50:
            raise RuntimeError('smoother frequency changed')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--source', choices=['topic', 'internal'], required=True)
    parser.add_argument('--hz', type=int, choices=[50, 100], required=True)
    parser.add_argument('--guard', action='store_true', help='dedicated no-passage test tree')
    parser.add_argument('--baseline', action='store_true', help='one rollback smoke with stock params')
    args = parser.parse_args()
    if args.baseline and (args.guard or args.source != 'topic' or args.hz != 50):
        parser.error('baseline requires topic 50 Hz without guard')
    root = args.output.resolve()
    root.mkdir(parents=True)
    os.environ.update(ROS_DOMAIN_ID='86', ROS_LOCALHOST_ONLY='1', IGN_PARTITION='nav27_accept_86',
                      GZ_PARTITION='nav27_accept_86', ROS_LOG_DIR=str(root / 'logs'),
                      OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1')
    idle()
    with (root / 'preflight.json').open('w') as f:
        sp.run([sys.executable, HERE.parent / 'smoke/check_nav_baseline.py'], stdout=f, check=True)
    scene = prepare(root, args.hz, args.guard, args.baseline)
    commands = launch_commands(root, scene, args.source, args.guard)
    with stack(root, commands) as procs, (root / 'resources.jsonl').open('w') as resources:
        if not route(root, scene, 0, args, procs, resources):
            raise RuntimeError('smoke failed')
        snapshot(root, args)
        passed = [] if args.baseline else [route(root, scene, i, args, procs, resources)
                                           for i in range(1, 6)]
    idle()
    return int(not all(passed))


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))
    sys.exit(main())
