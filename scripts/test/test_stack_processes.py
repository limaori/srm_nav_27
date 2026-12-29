"""Exercise cleanup on recorded argv patterns and isolated dummy processes only."""
import os
from pathlib import Path
import signal
import subprocess
import sys
from unittest.mock import patch

import pytest

BRINGUP = Path(__file__).resolve().parents[1] / 'bringup'
sys.path.insert(0, str(BRINGUP))
import stack_processes as stack
sys.path.pop(0)


def proc(pid, *args, parent=1, start=100, cwd=stack.ROOT):
    return stack.Process(pid, parent, start, args, str(cwd))


def selected(kind, *items, ns='r1', previous=()):
    return {p for p, _ in stack.select({x.pid: x for x in items}, kind, ns, previous=previous)}


@pytest.mark.parametrize('node', [
    'srm27_zlocalization_backend_node', 'sensor_scan_generation_node',
    'ign_sim_pointcloud_tool_node', 'pointlio_mapping', 'cloud_avoidance.py',
    'passage_spin_guard.py', 'ul_referee_sim.py', 'component_container_isolated'])
def test_orphans_match_exact_namespace_and_workspace(node):
    argv = ('python3', 'lib/' + node) if node.endswith('.py') else (node,)
    assert selected('nav', proc(100, *argv, '__ns:=/r1'), proc(101, *argv, '__ns:=/r10'),
                    proc(102, *argv, '__ns:=/r1', cwd='/tmp'),
                    proc(103, 'bash', '-c', f'{node} -r __ns:=/r1')) == {100}


def test_launch_and_descendants_survive_parent_exit_but_not_pid_reuse():
    argv = ('/usr/bin/python3', '/opt/ros/humble/bin/ros2', 'launch', 'srm27_nav_bringup',
            'nav_srm_simulation_launch.py')
    child = proc(200, 'aux', parent=100)
    assert selected('nav', proc(100, *argv, 'namespace:=r1'), proc(101, *argv, 'namespace:=r10'),
                    child, proc(201, 'aux', parent=101)) == {100, 200}
    assert selected('nav', proc(200, 'aux'), previous={(200, 100)}) == {200}
    assert not selected('nav', proc(200, 'aux', start=102), previous={(200, 100)})
    ref = ('ros2', 'run', 'srm27_behavior', 'ul_referee_sim.py', '--ros-args', '-r')
    assert selected('referee', proc(300, *ref, '__ns:=/r1'), proc(301, *ref, '__ns:=/r10')) == {300}


def test_gazebo_titles_are_not_shell_text_and_inherit_launch_namespace():
    title = f'ign gazebo -s --headless-rendering {stack.ROOT}/maps/world.sdf'
    root = proc(40, 'ros2', 'launch', 'srm27_gazebo_simulator', 'srm_sim.launch.py', 'robot_name:=r1')
    worker = proc(42, title, parent=41)
    items = [root, proc(41, '/bin/sh', '-c', title, parent=40), worker, proc(99, 'bash', '-c', title)]
    assert selected('gzb', *items) == {40, 41, 42}
    assert not selected('gzb', *items, ns=stack.DEFAULT_NS)
    assert selected('gzb', worker, ns=stack.DEFAULT_NS) == {42}
    assert not selected('gzb', proc(43, 'ign gazebo -s /tmp/other.sdf'), ns=stack.DEFAULT_NS)
    assert selected('gzb', proc(44, 'parameter_bridge', '__ns:=/r1'),
                    proc(45, 'parameter_bridge', '__ns:=/r11')) == {44}
    assert selected('rviz', proc(46, 'rviz2', '__ns:=/r1'), proc(47, 'rviz2'),
                    proc(48, 'rviz2', '__ns:=/r1', cwd='/tmp')) == {46}


def test_signal_rechecks_start_ticks():
    with patch.object(stack.os, 'pidfd_open', return_value=7), patch.object(stack.os, 'close'), \
            patch.object(stack, 'stat', return_value=(1, 900)), patch.object(signal, 'pidfd_send_signal') as send:
        stack.send({(555, 899)}, signal.SIGINT)
        send.assert_not_called()
        stack.send({(555, 900)}, signal.SIGINT)
        send.assert_called_once_with(7, signal.SIGINT)


def test_cleanup_script_only_stops_own_namespace_and_is_idempotent(tmp_path):
    script = tmp_path / 'ul_referee_sim.py'
    script.write_text('import time\ntime.sleep(20)\n')
    env = dict(os.environ, ROBOT_NS='stack_test_' + str(os.getpid()), SRM27_WS_DIR=str(tmp_path),
               WAIT_SECONDS='1')
    def run(*args):
        return subprocess.run([BRINGUP / 'kill_nav.sh', *args], env=env, timeout=7,
                              capture_output=True, text=True).returncode
    children = [subprocess.Popen([sys.executable, str(script), '__ns:=/' + env['ROBOT_NS'] + suffix],
                                 cwd=tmp_path, stderr=subprocess.DEVNULL) for suffix in ('', '0')]
    try:
        assert run('--running') == 0
        assert run() == 0
        assert children[0].wait(timeout=1) != 0
        assert run('--running') == 1 and run() == 0
        assert children[1].poll() is None
        env['WAIT_SECONDS'] = 'bad'
        assert run() == 2
    finally:
        for child in children:
            if child.poll() is None:
                child.terminate()
            child.wait(timeout=2)


@pytest.mark.parametrize('script', ['start_sim_nav.sh', 'start_sim_slam.sh'])
def test_failed_cleanup_cancels_start_and_attempts_all_stages(tmp_path, script):
    for name in ('kill_nav.sh', 'kill_gzb.sh', 'kill_rviz.sh'):
        path = tmp_path / name
        path.write_text('#!/bin/sh\necho "$0" >> "$SCRIPT_DIR/visited"\nexit ' +
                        ('1' if name == 'kill_nav.sh' else '0') + '\n')
        path.chmod(0o700)
    source = (BRINGUP / script).read_text()
    start = source.index('prekill_leftovers() {')
    code = source[start:source.index('\n}', start)+2]
    assert '\nprekill_leftovers || exit 1\n' in source
    result = subprocess.run(['bash', '-c', 'log(){ echo "$@"; }\n' + code +
                             '\nprekill_leftovers || exit 1\necho unexpected'],
                            env=dict(os.environ, SCRIPT_DIR=str(tmp_path), ROBOT_NS='r1', PREKILL='1', DRY_RUN='0'),
                            capture_output=True, text=True)
    assert result.returncode == 1 and 'unexpected' not in result.stdout
    assert len((tmp_path / 'visited').read_text().splitlines()) == 3
