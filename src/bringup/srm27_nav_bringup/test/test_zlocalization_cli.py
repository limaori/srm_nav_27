"""运行两个入口的 dry-run，验证三开关八种组合；不启动或清理 ROS 进程。"""

import os
from pathlib import Path
import shlex
import subprocess

import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[4]


def run_cli(platform, *args, frontend_args=('--lio', '--lio-frontend', 'zlio'), **environment):
    env = {key: value for key, value in os.environ.items()
           if not key.startswith(('ZLOC_', 'START_', 'USE_', 'MAP_', 'LIO_'))}
    # Entrypoints source env_srm27.sh, whose example MAP is site-local.
    # Keep this switch test independent of local maps and automatic prior bundles.
    if not {'-m', '--map'}.intersection(args):
        args = ('-m', 'rmul_slalom_tunnel', *args)
    env.update(DRY_RUN='1', PREKILL='0', **environment)
    return subprocess.run(
        ['bash', str(ROOT / f'scripts/bringup/start_{platform}_nav.sh'),
         *frontend_args, '--no-rviz', *args],
        cwd=ROOT, env=env, text=True, capture_output=True, timeout=30)


def check_independent_feature_switches(platform, mask, tmp_path):
    bundle = tmp_path / 'prior bundle'
    bundle.mkdir()
    (bundle / 'keyframes.txt').write_text('test fixture\n')
    config = tmp_path / 'backend config.yaml'
    config.write_text('prior_map: {enabled: true}\nloop: {enabled: true}\nuwb: {enabled: true}\n')
    args = ['--zloc-backend', '--zloc-config', str(config)]
    for key, bit in (('prior', 1), ('loop', 2), ('uwb', 4)):
        if mask & bit:
            args.append(f'--zloc-{key}')
    if mask & 1:
        args.extend(['--zloc-map', str(bundle)])
    # 即使 shell 遗留同名环境变量，也不能改变省略开关的含义。
    result = run_cli(platform, *args, ZLOC_PRIOR='1', ZLOC_LOOP='1', ZLOC_UWB='1')
    assert result.returncode == 0, result.stdout + result.stderr
    for key, bit in (('prior', 1), ('loop', 2), ('uwb', 4)):
        assert f'zlocalization_{key}_enabled:={int(bool(mask & bit))}' in result.stdout
    assert 'zlocalization_backend_config:=' in result.stdout
    assert 'backend\\ config.yaml' in result.stdout


def check_map_path_and_dependencies(platform, tmp_path):
    result = run_cli(platform, '--zloc-backend', '--zloc-map', str(tmp_path / 'unused'))
    assert result.returncode == 0, result.stdout + result.stderr
    assert 'zlocalization_prior_enabled:=0' in result.stdout
    for flag in ('--zloc-prior', '--zloc-loop', '--zloc-uwb'):
        result = run_cli(platform, flag)
        assert result.returncode != 0
        assert '需要 --zloc-backend' in result.stderr
    # This tracked scene has no automatic prior bundle.
    extra = ('-m', 'rmul_slalom_tunnel') if platform == 'sim' else ()
    result = run_cli(platform, '--zloc-backend', '--zloc-prior', *extra)
    assert result.returncode != 0
    assert '--zloc-map' in result.stderr


class BackendCliTest(unittest.TestCase):
    def test_all_feature_combinations(self):
        for platform in ('real', 'sim'):
            for mask in range(8):
                with self.subTest(platform=platform, mask=mask), tempfile.TemporaryDirectory() as directory:
                    check_independent_feature_switches(platform, mask, Path(directory))

    def test_default_simulation_and_truth_baseline(self):
        for name in ('rmuc_2027', 'rmul_2027'):
            for switch in ((), ('--ground-truth',), ('--truth-odom',), ('--no-lio',)):
                with self.subTest(name=name, switch=switch):
                    result = run_cli('sim', '-m', name, '--no-gui', *switch, frontend_args=())
                    self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                    if switch:
                        self.assertIn('truth_odom:=True', result.stdout)
                        self.assertIn('use_zlocalization_backend:=False', result.stdout)
                    else:
                        self.assertIn('use_zlocalization_backend:=True', result.stdout)
                        self.assertIn('robot_model:=legacy', result.stdout)
                        self.assertIn('zlocalization_prior_enabled:=0', result.stdout)
                        self.assertNotIn('zlocalization_prior_map:=', result.stdout)
                        self.assertIn('gimbal_driver:=external', result.stdout)

        for conflict in ('--gicp', '--lio', '--zloc-backend'):
            result = run_cli('sim', '--ground-truth', conflict, frontend_args=())
            self.assertNotEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_ul_mixed_route_keeps_passage_available_and_world_yaw_rate(self):
        for route in ('bypass', 'passage'):
            with self.subTest(route=route):
                result = run_cli('sim', '-m', 'rmul_2027', '-w', 'rmul_2027', '--no-gui',
                                 '--robot-model', 'dongshao', '--dongshao-mode', 'normal',
                                 '--behavior', 'rmul_2027', '--ul-route', route, '--ul-sim-referee',
                                 OPEN_MODE='direct', GIMBAL_SPIN_WZ='')
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                self.assertEqual('block_passages:=True' in result.stdout, route == 'bypass')
                self.assertIn('ul_route:=' + route, result.stdout)
                self.assertIn('gimbal_world_rate:=true', result.stdout)
                self.assertIn('gimbal_spin_rate:=-2.6179938779914944', result.stdout)

    def test_simulation_pairs_world_map_and_odometry_origin(self):
        # Lab maps are local user data. Exercise the paired srm_empty case
        # with a temporary map and a world file, without installing a map.
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        lab = Path(directory.name) / 'lab'
        (lab / 'simulation').mkdir(parents=True)
        (lab / 'lab.yaml').write_text('image: lab.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n')
        (lab / 'lab.pgm').write_bytes(b'P5\n1 1\n255\n\xfe')
        (lab / 'simulation/world.sdf').write_text('<sdf version="1.8"><world name="srm_empty"/></sdf>')
        (lab / 'simulation/sim.yaml').write_text(
            'world: srm_empty\nworld_sdf: world.sdf\nnavigation_map: ../lab.yaml\n'
            'robot: {x: 0.175, y: 1.035, yaw: 0.0}\n'
            'map_to_odom: {x: 0.175, y: 1.035, yaw: 0.0}\n')
        for map_name, world, map_path, origin in (
            ('rmuc_2027', 'rmuc_2027', 'simulation/navigation.yaml', (3.825, 8.025)),
            ('rmul_2027', 'rmul_2027', 'simulation/navigation.yaml', (1.425, 7.225)),
            (str(lab), 'srm_empty', 'lab.yaml', (0.175, 1.035)),
        ):
            with self.subTest(map_name=map_name):
                result = run_cli('sim', '-m', map_name, '--no-gui', '--no-behavior',
                                 OPEN_MODE='direct', WORLD='', MAP='', SIM_CONFIG_FILE='',
                                 ALLOW_LIO_EMPTY_WORLD='0')
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                commands = [shlex.split(line[line.index('ros2 launch '):].removesuffix('; exec bash'))
                            for line in result.stdout.splitlines() if 'ros2 launch ' in line]
                gazebo = next(cmd for cmd in commands if cmd[3] == 'srm_sim.launch.py')
                nav = next(cmd for cmd in commands if cmd[3] == 'nav_srm_simulation_launch.py')
                gazebo_args = dict(arg.split(':=', 1) for arg in gazebo[4:])
                nav_args = dict(arg.split(':=', 1) for arg in nav[4:])
                scene = ROOT / 'maps' / map_name
                self.assertEqual(gazebo_args['world'], world)
                self.assertEqual(nav_args['world'], world)
                self.assertEqual(gazebo_args['config_file'], str(scene / 'simulation/sim.yaml'))
                self.assertEqual(nav_args['sim_config_file'], gazebo_args['config_file'])
                self.assertEqual(Path(nav_args['map']).resolve(), scene / map_path)
                self.assertEqual(nav_args['use_scene_odom_origin'], 'True')
                self.assertAlmostEqual(float(nav_args['map_to_odom_x']), origin[0])
                self.assertAlmostEqual(float(nav_args['map_to_odom_y']), origin[1])

    def test_map_path_and_dependencies(self):
        for platform in ('real', 'sim'):
            with self.subTest(platform=platform), tempfile.TemporaryDirectory() as directory:
                check_map_path_and_dependencies(platform, Path(directory))

    def test_backend_with_decision_and_no_prior_map(self):
        trajectory = '/tmp/trajectory output'
        for platform, entry, tree in (('real', 'real', 'rmul_2027'),
                                      ('sim', 'simulation', 'rmuc_2027')):
            with self.subTest(platform=platform):
                extra = ('--no-chassis', '--gimbal-joint-topic', 'test_angle') if platform == 'real' else ()
                result = run_cli(platform, '-m', tree, '--zloc-backend', '--zloc-loop',
                                 '--zloc-trajectory', trajectory, '--behavior', tree, *extra)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                commands = [shlex.split(line[line.index('ros2 launch '):].removesuffix('; exec bash'))
                            for line in result.stdout.splitlines() if 'ros2 launch ' in line]
                nav = next(cmd for cmd in commands if cmd[3] == f'nav_srm_{entry}_launch.py')
                behavior = next(cmd for cmd in commands if cmd[2] == 'srm27_behavior')
                self.assertFalse(any(arg.endswith(':=') for arg in nav), nav)
                self.assertIn('use_zlocalization_backend:=True', nav)
                self.assertIn('zlocalization_loop_enabled:=1', nav)
                self.assertIn(f'zlocalization_trajectory_directory:={trajectory}', nav)
                self.assertIn('decision_required:=true', nav)
                self.assertIn(f'target_tree:={tree}', behavior)
                if platform == 'real':
                    self.assertIn('gimbal_joint_topic:=test_angle', nav)


if __name__ == '__main__':
    unittest.main()
