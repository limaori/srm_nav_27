"""调试台回归：不启动 ROS 节点、不下发任务，文件写入仅使用临时目录。"""
import base64
import json
import math
import re
from types import SimpleNamespace
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import nav_debug_server as server
import nav_debug_clearance as clearance

try:
    import nav_debug_live as live
except ModuleNotFoundError as exc:
    if exc.name != 'rclpy':
        raise
    live = None


def gap_parameters(radius=0.35, costmap_radius=0.40, namespace='yastar'):
    grid = dict(robot_radius=costmap_radius, footprint_padding=0.0, footprint='[]', resolution=0.05)
    return {
        'local_costmap/local_costmap': dict(grid),
        'global_costmap/global_costmap': dict(grid),
        'controller_server': {
            'controller_plugins': ['FollowPath'],
            'FollowPath.plugin': 'srm27_minco_controller::MincoMpcController',
            'FollowPath.safety.robot_radius': radius,
            'FollowPath.safety.clearance_margin': 0.0146,
            'FollowPath.safety.use_center_space_costmap': False,
        },
        'planner_server': {
            'planner_plugins': ['GridBased'],
            'GridBased.plugin': 'srm27_minco_planner::MincoPlanner',
            'GridBased.yastar_plugin_name': namespace,
            'GridBased.safety.robot_radius': radius,
            'GridBased.safety.clearance_margin': 0.0146,
            'GridBased.safety.use_center_space_costmap': False,
            namespace + '.minimum_clearance': radius + 0.0146,
            namespace + '.occupancy_threshold': 252,
        },
    }


class GapClearanceTests(unittest.TestCase):
    def test_live_values_determine_width_in_both_namespaces(self):
        for namespace in ('', '/red_standard_robot1'):
            result = clearance.estimate_gap(gap_parameters(), namespace, 1)
            self.assertEqual(result['status'], 'ok')
            self.assertAlmostEqual(result['width_m'], 0.8)
            self.assertEqual(result['namespace'], namespace)
            self.assertEqual(len(result['components']), 5)
            # 尚未重启、仍运行旧参数时必须显示旧栈的 0.85。
            old = clearance.estimate_gap(gap_parameters(0.375, 0.425), namespace, 1)
            self.assertAlmostEqual(old['width_m'], 0.85)

    def test_all_hard_limits_and_grid_resolution(self):
        values = gap_parameters()
        values['controller_server']['FollowPath.safety.robot_radius'] = 0.50
        result = clearance.estimate_gap(values, '', 0)
        self.assertEqual(result['bottleneck'], '控制器硬净空')
        self.assertAlmostEqual(result['width_m'], 2 * (0.50 + 0.0146 + math.sqrt(2) * 0.025))
        values = gap_parameters()
        values['planner_server']['yastar.minimum_clearance'] = 0.55
        self.assertEqual(clearance.estimate_gap(values, '', 0)['bottleneck'], 'YAstar 搜索净空')
        values = gap_parameters()
        values['local_costmap/local_costmap']['footprint_padding'] = 0.02
        self.assertAlmostEqual(clearance.estimate_gap(values, '', 0)['width_m'], 0.84)
        values['controller_server']['FollowPath.safety.use_center_space_costmap'] = True
        self.assertGreater(clearance.estimate_gap(values, '', 0)['width_m'], 0.90)

    def test_direct_yastar_frontend(self):
        values = gap_parameters(namespace='GridBased')
        values['planner_server']['GridBased.plugin'] = 'srm27_nav_planner::YAstarGlobalPlanner'
        result = clearance.estimate_gap(values, '', 0)
        self.assertEqual(result['status'], 'ok')
        self.assertEqual(len(result['components']), 4)

    def test_incomplete_stale_unsupported_parameters_never_claim_width(self):
        cases = []
        for node, key, value in [
            ('local_costmap/local_costmap', 'robot_radius', None),
            ('global_costmap/global_costmap', 'footprint', '[[1,1],[-1,1],[0,-1]]'),
            ('global_costmap/global_costmap', 'resolution', float('nan')),
            ('controller_server', 'FollowPath.safety.robot_radius', True),
            ('controller_server', 'FollowPath.safety.clearance_margin', -1),
            ('planner_server', 'GridBased.plugin', 'other::Planner'),
            ('planner_server', 'yastar.occupancy_threshold', 250),
        ]:
            values = gap_parameters()
            values[node][key] = value
            cases.append(clearance.estimate_gap(values, '', 0))
        cases.extend([
            clearance.estimate_gap({}, '', 0),
            clearance.estimate_gap(gap_parameters(), '', 0, ['参数读取超时']),
            clearance.estimate_gap(gap_parameters(), '', 11),
        ])
        for result in cases:
            with self.subTest(reason=result.get('reason')):
                self.assertNotEqual(result['status'], 'ok')
                self.assertIsNone(result['width_m'])
                self.assertTrue(result['reason'])


class ReleaseLayoutTests(unittest.TestCase):
    def test_web_bundle_and_version(self):
        page = (server.STATIC / 'index.html').read_text(encoding='utf-8')
        self.assertIn(f'v{server.VERSION} 正式版', page)
        self.assertIn('id="dcMatchStart"', page)
        self.assertIn("rviz: true, gazebo_gui: false", (server.STATIC / 'decision.js').read_text(encoding='utf-8'))
        self.assertLess(page.index('playback_clock.js'), page.index('app.js'))
        for asset in re.findall(r'(?:src|href)="([^"]+)"', page):
            with self.subTest(asset=asset):
                # Static assets may carry a cache-busting query string.
                asset_path = asset.split('?', 1)[0].split('#', 1)[0]
                self.assertTrue((server.STATIC / asset_path).is_file())
        self.assertTrue((server.STATIC / 'example_gimbal_cloud_overlay.png').is_file())

    def test_workspace_paths(self):
        root = Path(__file__).resolve().parents[1]
        self.assertEqual(server.STATIC, root / 'nav_debug/web')
        self.assertEqual(server.COLLECTOR, root / 'nav_debug/nav_debug_live.py')
        self.assertTrue(server.COLLECTOR.is_file())
        self.assertEqual(server.RECORD_ROOT, root / '.nav_debug/recordings')
        self.assertEqual(server.MISSION_DIR, root / 'missions')
        if live:
            self.assertEqual(live.RECORD_DIR, server.RECORD_ROOT)


class LaunchModelTests(unittest.TestCase):
    def test_chassis_spin_is_constant_with_passage_override(self):
        import xml.etree.ElementTree as ET

        root = ET.parse(server.ROOT / 'src/decision/backend/srm27_behavior/decision_trees/dev_rm.xml').getroot()
        tree = root.find("BehaviorTree[@ID='test_chassis_spin']")
        self.assertIsNotNone(tree)
        self.assertIsNotNone(tree.find('KeepRunningUntilFailure/ReactiveSequence'))
        profile = tree.find(".//Fallback[@name='TestSpinProfile']")
        self.assertIsNotNone(profile)
        self.assertEqual([node.tag for node in profile], ['SubTree', 'PublishRotationCmd'])
        self.assertEqual(profile[0].get('ID'), 'Sub_DevPassageCoordinate')
        self.assertEqual(profile[1].get('spin_speed'), '-2.5')
        self.assertEqual(profile[1].get('spin_mode'), 'TEST_CONSTANT_SPIN')
        self.assertEqual(profile[1].get('topic_name'), 'rotation_cmd')
        self.assertNotIn('nav_action_', ET.tostring(tree, encoding='unicode'))
        passage = root.find("BehaviorTree[@ID='Sub_DevPassageCoordinate']")
        self.assertEqual(passage.find('.//PublishRotationCmd').get('spin_speed'), '0.0')
        self.assertEqual(passage.find('.//ControlPassage').get('inhibit_spin'), 'true')

    def test_all_decisions_use_continuous_routes_and_leave_scanning_to_simulator(self):
        import xml.etree.ElementTree as ET

        trees = server.ROOT / 'src/decision/backend/srm27_behavior/decision_trees'
        for path in trees.glob('*.xml'):
            root = ET.parse(path).getroot()
            for node in root.findall('.//BehaviorTree//*'):
                self.assertNotIn(node.tag, ('NavigateToPose', 'PublishGimbalVelocity', 'PublishGimbalAbsolute'))
                self.assertNotEqual(node.get('topic_name'), 'cmd_gimbal')
                if node.tag == 'NavigateThroughPoses':
                    self.assertEqual(node.get('action_name'), 'navigate_through_poses')

    def test_behavior_tree_ids_include_dev_tree_and_are_forwarded(self):
        trees = server.behavior_trees()
        self.assertIn('test_chassis_spin', trees)
        self.assertNotIn('Sub_DevPassageCoordinate', trees)
        self.assertNotIn('Sub_RmucDynamicAttackEngagement', trees)
        with patch.object(server, 'available_maps', return_value={'ULWZXT2'}), \
                patch.object(server, 'behavior_trees', return_value=trees):
            config = dict(mode='real', task='navigation', map='ULWZXT2',
                          behavior=True, behavior_tree='test_chassis_spin')
            command = server.build_command(config)
            self.assertEqual(command[command.index('--test-behavior') + 1], 'test_chassis_spin')
            self.assertNotIn('--behavior', command)
            formal = server.build_command(dict(config, behavior_tree='rmul_2027'))
            self.assertEqual(formal[formal.index('--behavior') + 1], 'rmul_2027')
            self.assertNotIn('--test-behavior', formal)
            with self.assertRaisesRegex(ValueError, '可用的决策行为树'):
                server.build_command(dict(config, behavior_tree='missing_tree'))

    def test_model_and_gui_for_all_entry_points(self):
        with patch.object(server, 'available_maps', return_value={'arena'}), \
                patch.object(server, 'available_worlds', return_value={'arena'}):
            for mode in ('sim', 'real'):
                for task in ('navigation', 'mapping'):
                    with self.subTest(mode=mode, task=task):
                        config = dict(mode=mode, task=task, map='arena')
                        command = server.build_command(config)
                        self.assertEqual(command[command.index('--robot-model') + 1], 'legacy')
                        self.assertEqual('--gui' in command, mode == 'sim')
                        self.assertEqual('--zloc-backend' in command, task == 'navigation')
                        self.assertNotIn('--zloc-prior', command)
                        if task == 'navigation':
                            self.assertEqual(command[command.index('--lio-frontend') + 1], 'zlio')
                        command = server.build_command(dict(config, robot_model='cos', gazebo_gui=False))
                        self.assertEqual(command[command.index('--robot-model') + 1], 'cos')
                        self.assertEqual('--no-gui' in command, mode == 'sim')
                        dong = server.build_command(dict(config, robot_model='dongshao',
                                                        dongshao_mode='passage'))
                        self.assertEqual(dong[dong.index('--robot-model') + 1], 'dongshao')
                        self.assertEqual(dong[dong.index('--dongshao-mode') + 1], 'passage')
                        with self.assertRaisesRegex(ValueError, '机器人模型'):
                            server.build_command(dict(config, robot_model='../other.yaml'))
            with self.assertRaisesRegex(ValueError, '洞哨姿态'):
                server.build_command(dict(mode='sim', task='mapping', world='arena',
                                          robot_model='dongshao', dongshao_mode='invalid'))

    def test_rmul_counter_rotation_is_simulation_only(self):
        config = dict(mode='sim', task='navigation', map='rmul_2027', world='rmul_2027',
                      robot_model='dongshao', dongshao_mode='normal', dynamic_obstacles=True,
                      behavior=True, behavior_tree='test_rmul_avoidance',
                      rviz=True, gazebo_gui=False, localization_mode='ground_truth',
                      backend_enabled=False)
        command = server.build_command(config)
        for flag in ('--dynamic-obstacles', '--no-gui', 'test_rmul_avoidance'):
            self.assertIn(flag, command)
        self.assertNotIn('--no-rviz', command)
        for arena in ('rmul_2027', 'rmuc_2027'):
            paired = dict(config, map=arena, world=arena)
            self.assertIn('test_rmul_avoidance', server.build_command(paired))
            self.assertTrue(server.supports_disturbance(dict(
                paired, backend_enabled=True, localization_mode='lio', backend_optimization='prior')))
        for changes in (dict(mode='real', dynamic_obstacles=False),
                        dict(robot_model='legacy'), dict(dongshao_mode='passage')):
            with self.assertRaises(ValueError):
                server.validate(dict(config, **changes))

    def test_random_disturbance_is_only_for_continuous_prior_sim_navigation(self):
        config = dict(mode='sim', task='navigation', map='rmul_2027', world='rmul_2027',
                      robot_model='dongshao', backend_optimization='prior',
                      disturb_localization_on_start=True)
        self.assertTrue(server.supports_disturbance(config))
        self.assertTrue(server.supports_disturbance(dict(config, backend_optimization='prior_loop')))
        for changes in (dict(mode='real', world=''), dict(task='mapping'),
                        dict(backend_enabled=False), dict(localization_mode='ground_truth'),
                        dict(backend_optimization='none'), dict(zloc_prior_initialization_only=True),
                        dict(localization_frontend='point_lio'), dict(localization_backend='small_gicp'),
                        dict(disturb_localization_on_start='false')):
            with self.subTest(changes=changes), self.assertRaisesRegex(ValueError, '定位扰动'):
                server.validate(dict(config, **changes))

    def test_disturbance_rejects_stale_requests_and_unmanaged_stacks(self):
        session = 'sim_0123456789abcdef'
        config = dict(mode='sim', task='navigation', backend_optimization='prior')
        current = dict(state='running', config=config, disturbance_session=session)
        with patch.object(server, 'status', return_value=current), patch.object(server.subprocess, 'run') as run:
            for request in ({}, {'session': 'old'}, {'session': session, 'dx': 1.}):
                with self.assertRaises(ValueError):
                    server.disturb_localization(request)
            for state, mode in [('stopped', 'sim'), ('stopping', 'sim'), ('running', 'real')]:
                current['state'], config['mode'] = state, mode
                with self.assertRaises(ValueError):
                    server.disturb_localization(dict(session=session))
            run.assert_not_called()
            config['mode'] = 'sim'
            run.return_value = SimpleNamespace(returncode=0, stdout='{"success":false,"message":"冷却中"}')
            with self.assertRaisesRegex(ValueError, '冷却中'):
                server.disturb_localization(dict(session=session))
            self.assertEqual(run.call_args.args[0][-1], session)

    def test_map_dynamic_obstacles_are_optional_and_simulation_only(self):
        config = dict(mode='sim', task='navigation', map='rmul_2027', world='rmul_2027',
                      robot_model='dongshao', dynamic_obstacles=True,
                      localization_mode='ground_truth', backend_enabled=False)
        self.assertIn('--dynamic-obstacles', server.build_command(config))
        self.assertNotIn('--avoidance-mode', server.build_command(config))
        self.assertNotIn('--avoidance-mode', server.build_command(dict(config, dynamic_obstacles=False)))
        self.assertNotIn('--dynamic-obstacles', server.build_command(
            dict(config, dynamic_obstacles=False)))
        self.assertIn('--dynamic-obstacles', server.build_command(
            dict(config, map='rmuc_2027', world='rmuc_2027')))
        for changes in (dict(mode='real'), dict(map='rmuc_2027'), dict(world='rmuc_2027'),
                        dict(dynamic_obstacles='true'), dict(world='')):
            with self.assertRaises(ValueError):
                server.validate(dict(config, **changes))

    def test_obstacle_profile_and_seed_are_scoped_validated_and_recorded(self):
        config = dict(mode='sim', task='navigation', robot_model='dongshao', dynamic_obstacles=True,
                      map='rmul_2027', world='rmul_2027', localization_mode='ground_truth',
                      backend_enabled=False)
        with patch.dict(server.os.environ, SRM27_OBSTACLE_SEED='4050'):
            default = server.start(config, dry_run=True)
            self.assertEqual(default['config']['obstacle_profile'], 'classic')
            self.assertEqual(default['config']['obstacle_seed'], 4050)
            self.assertIn('--obstacle-seed 4050', default['command'])
        with patch.dict(server.os.environ, SRM27_OBSTACLE_SEED='invalid'):
            with self.assertRaisesRegex(ValueError, 'SRM27_OBSTACLE_SEED'):
                server.validate(config)
            server.validate(dict(config, obstacle_seed=2**32 - 5))
        for arena in ('rmul_2027', 'rmuc_2027'):
            for profile in ('classic', 'patrol', 'wander', 'stop_go'):
                selected = dict(config, world=arena, map=arena, obstacle_profile=profile, obstacle_seed=0)
                command = server.build_command(selected)
                self.assertEqual(command[command.index('--obstacle-profile') + 1], profile)
                self.assertEqual(command[command.index('--obstacle-seed') + 1], '0')
                recorded = server.recording_config(selected)
                self.assertEqual(recorded['obstacle_profile'], profile)
                self.assertEqual(recorded['obstacle_seed'], 0)
        for value in ('', 'shuttle', 'patrol extra', None, ['wander'], True):
            with self.subTest(profile=value), self.assertRaises(ValueError):
                server.validate(dict(config, obstacle_profile=value))
        for value in (-1, 2**32 - 4, 1.2, '2700', None, True):
            with self.subTest(seed=value), self.assertRaises(ValueError):
                server.validate(dict(config, obstacle_seed=value))
        for value in (dict(obstacle_profile='patrol'), dict(obstacle_seed=42)):
            with self.assertRaises(ValueError):
                server.validate(dict(config, dynamic_obstacles=False, **value))

    def test_record_five_cars_without_ul_referee_and_ignore_stale_logs(self):
        config = dict(mode='sim', task='navigation', world='rmuc_2027', map='rmuc_2027',
                      behavior=True, behavior_tree='test_rmul_avoidance', dynamic_obstacles=True,
                      obstacle_profile='stop_go', obstacle_seed=0)
        with (patch.object(server, 'recording_status', return_value={'state': 'idle'}),
              patch.object(server, 'ensure_live_collector', return_value=True),
              patch.object(server, '_new_record_id', return_value='run'),
              patch.object(server, '_wait_record_status', return_value={'id': 'run', 'state': 'recording'}),
              patch.object(server, '_write_record_control') as write,
              patch.object(server, 'proc_started', 123.),
              patch.object(server, 'last_config', config),
              patch.object(server, '_running_locked', return_value=True) as running):
            server.record_start()
            record = write.call_args.args[0]
            self.assertEqual(record['obstacle_generation'], 123.)
            self.assertIn('随机启停 #0 · test_rmul_avoidance ·', record['title'])
            running.return_value = False
            server.record_start()
            self.assertIsNone(write.call_args.args[0]['obstacle_generation'])
            self.assertEqual(write.call_args.args[0]['launch'], {})

    def test_sim_mapping_frontend_defaults_and_selection_are_forwarded(self):
        with patch.object(server, 'available_worlds', return_value={'arena'}):
            base = dict(mode='sim', task='mapping', world='arena')
            default_command = server.build_command(base)
            self.assertEqual(default_command[default_command.index('--lio-frontend') + 1], 'point_lio')
            selected_command = server.build_command(dict(base, mapping_frontend='zlio'))
            self.assertEqual(selected_command[selected_command.index('--lio-frontend') + 1], 'zlio')
            with self.assertRaisesRegex(ValueError, '建图点云前端'):
                server.build_command(dict(base, mapping_frontend='invalid'))

    def test_gazebo_world_is_optional_and_forwarded(self):
        with patch.object(server, 'available_maps', return_value={'arena'}), \
                patch.object(server, 'available_worlds', return_value={'arena', 'other'}):
            config = dict(mode='sim', task='navigation', map='arena')
            self.assertNotIn('-w', server.build_command(config))
            command = server.build_command(dict(config, world='other'))
            self.assertEqual(command[command.index('-w') + 1], 'other')
            with self.assertRaisesRegex(ValueError, 'Gazebo 世界只适用于仿真'):
                server.build_command(dict(config, mode='real', world='other'))

    def test_explicit_gazebo_world_overrides_saved_mapping_world(self):
        with tempfile.TemporaryDirectory() as tmp:
            maps = Path(tmp)
            (maps / 'ULWZXT2').mkdir()
            (maps / 'ULWZXT2/nav_debug.json').write_text(
                '{"world":"rmul_2027"}', encoding='utf-8')
            with patch.object(server, 'MAP_ROOT', maps), \
                    patch.object(server, 'available_maps', return_value={'ULWZXT2'}), \
                    patch.object(server, 'available_worlds', return_value={'ULWZXT2', 'rmul_2027'}):
                command = server.build_command(dict(
                    mode='sim', task='navigation', map='ULWZXT2', world='ULWZXT2',
                    localization_mode='ground_truth', backend_enabled=False))
        self.assertEqual(command[command.index('-w') + 1], 'ULWZXT2')
        self.assertNotIn('--sim-config', command)

    def test_sim_mapping_without_gazebo_world_omits_world_override(self):
        with patch.object(server, 'available_worlds', return_value={'arena'}):
            command = server.build_command(dict(mode='sim', task='mapping', map='arena', world=''))
            self.assertNotIn('-w', command)

    def test_live_mapping_frontend_matches_selected_frontend(self):
        with tempfile.TemporaryDirectory() as tmp:
            with patch.object(server, 'ensure_live_collector'), \
                    patch.object(server, 'LIVE_JSON', Path(tmp) / 'missing.json'), \
                    patch.object(server, '_running_locked', return_value=True), \
                    patch.object(server, 'last_config', {
                        'mode': 'sim', 'task': 'mapping', 'mapping_frontend': 'zlio'
                    }):
                payload = server.live_snapshot()
        self.assertEqual(payload['launch']['mapping_frontend'], 'zlio')
        self.assertEqual(payload['launch']['localization_frontend'], 'zlio')

    def test_explicit_localization_modes(self):
        with patch.object(server, 'available_maps', return_value={'arena'}):
            config = dict(mode='sim', task='navigation', map='arena')
            for overrides in ({'localization_mode': 'ground_truth'}, {'backend_enabled': False},
                              {'localization_frontend': 'point_lio'}):
                self.assertNotIn('--zloc-backend', server.build_command(dict(config, **overrides)))

    def test_zloc_prior_rejects_mismatched_simulation_map(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            maps = root / 'maps'
            source = maps / '227_UL_sim'
            source.mkdir(parents=True)
            (source / '227_UL_sim.yaml').write_text('image: 227_UL_sim.pgm\n', encoding='utf-8')
            bundle = maps / 'pcd' / 'map_bundles' / 'renamed_prior'
            (bundle / 'clouds').mkdir(parents=True)
            (bundle / 'keyframes.txt').write_text('', encoding='utf-8')
            (bundle / 'sc_descriptors.bin').write_bytes(b'')
            (bundle / 'nav_debug.json').write_text(
                '{"source_map":"227_UL_sim"}', encoding='utf-8')
            config = dict(mode='sim', task='navigation', map='rmul_slalom',
                          localization_frontend='zlio', localization_mode='lio',
                          backend_enabled=True, localization_backend='zloc_backend',
                          backend_optimization='prior', zloc_prior_map=str(bundle))
            with patch.object(server, 'MAP_ROOT', maps), \
                    patch.object(server, 'available_maps', return_value={'rmul_slalom', '227_UL_sim'}), \
                    patch.object(server, 'validate_model_prior'):
                with self.assertRaisesRegex(ValueError, '二维地图与 Z-Localization 先验不匹配'):
                    server.build_command(config)

    def test_real_chassis_defaults(self):
        with patch.object(server, 'available_maps', return_value={'arena'}):
            config = dict(mode='real', task='navigation', map='arena')
            command = server.build_command(config)
            self.assertIn('--chassis', command)
            self.assertEqual(
                command[command.index('--rviz-config') + 1],
                str(server.ROOT / 'src/bringup/srm27_nav_bringup/rviz/nav2_default_view.rviz'))
            self.assertNotIn('--rviz-config', server.build_command(dict(config, rviz=False)))
            self.assertIn('--no-chassis', server.build_command(dict(config, start_chassis=False)))
            self.assertIn('--no-chassis', server.build_command(dict(config, task='mapping')))

    def test_default_rviz_orbit_view(self):
        config = (server.ROOT / 'src/bringup/srm27_nav_bringup/rviz/nav2_default_view.rviz')
        view = server.yaml.safe_load(config.read_text(encoding='utf-8'))['Visualization Manager']['Views']['Current']
        self.assertEqual(view['Class'], 'rviz_default_plugins/Orbit')
        self.assertEqual(view['Target Frame'], '<Fixed Frame>')
        self.assertAlmostEqual(view['Yaw'], math.pi / 2)
        self.assertAlmostEqual(view['Pitch'], 1.4)

    def test_launch_form_defaults(self):
        page = (server.STATIC / 'index.html').read_text(encoding='utf-8')
        for marker in ('name="navChassis" checked', 'name="startChassis">', 'value="dongshao" selected', 'value="lio" checked',
                       'value="zloc_backend" selected', 'name="backendEnabled" checked',
                       'name="gazeboGui" checked', 'name="world"', 'value="">无</option>'):
            self.assertIn(marker, page)


class TeleopTests(unittest.TestCase):
    def test_teleop_is_only_allowed_for_debug_sim_mapping(self):
        with patch.object(server, "last_config", {"mode": "sim", "task": "mapping"}), \
                patch.object(server, "proc", SimpleNamespace(pid=123)):
            with patch.object(server, "_group_alive", return_value=True):
                status = server.teleop_status()
        self.assertTrue(status["allowed"])
        self.assertEqual(status["namespace"], "red_standard_robot1")

        with patch.object(server, "last_config", {"mode": "sim", "task": "navigation"}), \
                patch.object(server, "proc", SimpleNamespace(pid=123)):
            with patch.object(server, "_group_alive", return_value=True):
                status = server.teleop_status()
        self.assertFalse(status["allowed"])

    def test_teleop_frame_allow_list(self):
        with self.assertRaisesRegex(ValueError, "body 或 world"):
            server.start_teleop("invalid")

    def test_speed_allow_list(self):
        for invalid in (True, False, -1, 0, 1.5, "2", None, 3):
            with self.assertRaises(ValueError):
                server.set_teleop_speed(invalid)
        with patch.object(server, "_write_teleop_key") as write:
            for speed, code in [(0.5, "7"), (1, "8"), (2, "9")]:
                server.set_teleop_speed(speed)
                write.assert_called_with(code, speed)
                with self.assertRaises(ValueError):
                    server.teleop_key(code)

    def test_teleop_key_allow_list(self):
        self.assertEqual(server.TELEOP_KEYS, frozenset("WASDQE123456 ."))
        with self.assertRaises(ValueError):
            server.teleop_key("x")
        with self.assertRaises(ValueError):
            server.teleop_key("ww")
        with self.assertRaises(ValueError):
            server.teleop_key("w")  # API requires explicit keydown/up protocol, never toggle.
        for key in "WASDQE123456 .":
            self.assertIn(key, server.TELEOP_KEYS)


class DecisionBenchTests(unittest.TestCase):
    def setUp(self):
        self.config = dict(mode="sim", task="navigation", map="rmul_2027", world="rmul_2027",
                           robot_model="dongshao", dongshao_mode="normal", behavior=True,
                           behavior_tree="rmul_2027", ul_route="passage", ul_sim_referee=True,
                           localization_mode="ground_truth", backend_enabled=False)

    def test_route_and_fixture_are_scoped_to_the_automatic_ul_tree(self):
        for route in ("bypass", "passage"):
            argv = server.build_command(dict(self.config, ul_route=route))
            self.assertIn("--ul-sim-referee", argv)
            self.assertIn("--behavior", argv)
            self.assertNotIn("--test-behavior", argv)
            self.assertEqual(argv[argv.index("--ul-route") + 1], route)
        for change in (dict(ul_route="unknown"), dict(ul_sim_referee=1), dict(mode="real"),
                       dict(world="rmuc_2027"), dict(behavior_tree="rmuc_2027"),
                       dict(behavior=False), dict(robot_model="legacy"), dict(dongshao_mode="passage")):
            with self.subTest(change=change), self.assertRaises(ValueError):
                server.build_command(dict(self.config, **change))

    def test_delay_first_match_requires_dongshao_ul_fixture_and_continuous_prior(self):
        config = dict(self.config, localization_mode="lio", backend_enabled=True,
                      backend_optimization="prior", delay_first_match=True)
        with patch.object(server, "resolve_zloc_map", return_value=Path("fixture")), \
                patch.object(server, "validate_model_prior"), patch.object(server, "_validate_zloc_map_pair"):
            for opt in ("prior", "prior_loop"):
                server.validate(dict(config, backend_optimization=opt))
            for changes in (dict(ul_sim_referee=False), dict(backend_optimization="none"),
                            dict(zloc_prior_initialization_only=True), dict(delay_first_match="false"),
                            dict(robot_model="legacy", ul_route="bypass"), dict(mode="real"),
                            dict(localization_frontend="point_lio"), dict(backend_enabled=False)):
                with self.subTest(changes=changes), self.assertRaises(ValueError):
                    server.validate(dict(config, **changes))

    def test_damage_is_session_local_and_requires_live_referee(self):
        current = {"config": self.config, "ul_session": "current"}
        request = {"session": "current", "amount": 1}
        state = dict(tree="rmul_2027", game_progress=4, status_valid=True, hp=120)
        snapshot = dict(active=True, end=4000, ul_session="current", snapshot_age_ms=10,
                        decision=[[3950, state]], simIdentity=[[3970, {"current_hp": 120}]])
        with tempfile.TemporaryDirectory() as directory, patch.object(server, "ul_control", Path(directory)), \
                patch.object(server, "status", return_value=current), \
                patch.object(server, "live_snapshot", return_value=snapshot):
            for bad in (0, -1, 401, True, 1.0, "80", None):
                with self.assertRaises(ValueError):
                    server.damage_ul(dict(request, amount=bad))
            for bad in (dict(session="old"), dict(extra=1)):
                with self.assertRaises(ValueError):
                    server.damage_ul(dict(request, **bad))
            for bad in (dict(active=False), dict(ul_session="old"), dict(end=9000),
                        dict(decision=[]), dict(simIdentity=[]), dict(snapshot_age_ms=5000)):
                with patch.dict(snapshot, bad), self.assertRaises(ValueError):
                    server.damage_ul(request)
            for bad in (dict(hp=0), dict(status_valid=False), dict(game_progress=5)):
                with patch.dict(state, bad), self.assertRaises(ValueError):
                    server.damage_ul(request)
            with patch.dict(self.config, mode="real"), self.assertRaises(ValueError):
                server.damage_ul(request)
            self.assertFalse(list(Path(directory).iterdir()))
            for amount in (1, 400):
                self.assertEqual(server.damage_ul(dict(request, amount=amount)), {"queued": amount})
            files = list(Path(directory).iterdir())
            self.assertEqual(len(files), 2)
            self.assertEqual(sorted(int(f.read_text()) for f in files if f.suffix == ".damage"), [1, 400])

    def test_manual_match_start_is_session_local_and_requires_pregame_referee(self):
        current = {"state": "running", "config": self.config, "ul_session": "current"}
        request = {"session": "current"}
        snapshot = {"active": True, "end": 4000, "ul_session": "current", "snapshot_age_ms": 10,
                    "simGameStatus": [[3970, {"game_progress": 1}]]}
        with tempfile.TemporaryDirectory() as directory, patch.object(server, "ul_control", Path(directory)), \
                patch.object(server, "status", return_value=current), \
                patch.object(server, "live_snapshot", return_value=snapshot):
            for bad in ({"session": "old"}, {"session": "current", "extra": 1}, {}):
                with self.assertRaises(ValueError):
                    server.start_ul_match(bad)
            for bad in (dict(active=False), dict(ul_session="old"), dict(snapshot_age_ms=5000),
                        dict(simGameStatus=[]),
                        dict(simGameStatus=[[3970, {"game_progress": 4}]])):
                with patch.dict(snapshot, bad), self.assertRaises(ValueError):
                    server.start_ul_match(request)
            self.assertFalse(list(Path(directory).iterdir()))
            self.assertEqual(server.start_ul_match(request), {"queued": True})
            self.assertEqual((Path(directory) / "start").read_text(encoding="ascii"), "current")
            self.assertEqual(server.start_ul_match(request), {"queued": True})
            (Path(directory) / "started").touch()
            with self.assertRaises(ValueError):
                server.start_ul_match(request)


class MappingSaveTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        self.maps = root / 'maps'
        self.session = root / 'mapping-01'
        self.session.mkdir()
        self.grid = root / 'live-map.json'
        self.req = dict(session=self.session.name, name='老哨兵_01', map=True, pcd=True)
        self.payload = dict(frame='map', version=2000, namespace='red_standard_robot1',
                            w=2, h=2, res=0.05, a=[-2, 1, 0],
                            values_b64=base64.b64encode(bytes([255, 0, 100, 50])).decode())
        server._atomic_write_json(self.grid, self.payload)
        mocks = patch.multiple(server, MAP_ROOT=self.maps, PCD_DIR=self.maps / 'pcd',
                              BUNDLE_DIR=self.maps / 'pcd/map_bundles', last_config=None,
                              LIVE_MAP=self.grid, mapping_dir=self.session, mapping_ended=3,
                              proc=None, proc_started=1)
        mocks.start()
        self.addCleanup(mocks.stop)
        ns = patch.dict(server.os.environ, ROBOT_NS='red_standard_robot1')
        ns.start()
        self.addCleanup(ns.stop)
        self.pcd = b'FIELDS x y z\nSIZE 4 4 4\nCOUNT 1 1 1\nPOINTS 1\nDATA binary\n' + bytes(12)

    def test_grid_then_cloud_and_no_overwrite(self):
        with patch.object(server, '_running_locked', return_value=True), patch.object(server, 'stop') as stop:
            result = server.save_mapping(dict(self.req, pcd=False))
            self.assertEqual(len(result['files']), 2)
            with self.assertRaisesRegex(ValueError, '已存在'):
                server.save_mapping(self.req)
            stop.assert_not_called()
        stem = self.maps / '老哨兵_01' / '老哨兵_01'
        self.assertEqual(stem.with_suffix('.pgm').read_bytes(), b'P5\n2 2\n255\n' + bytes([0, 205, 205, 254]))
        meta = server.yaml.safe_load(stem.with_suffix('.yaml').read_text())
        self.assertEqual(meta['image'], '老哨兵_01.pgm')
        self.assertEqual(meta['origin'], [-2, 1, 0])
        self.assertLess(1 - 254 / 255, meta['free_thresh'])
        self.assertLess(meta['free_thresh'], 1 - 205 / 255)
        self.assertLess(1 - 205 / 255, meta['occupied_thresh'])
        (self.session / 'scans.pcd').write_bytes(self.pcd)
        result = server.save_mapping(dict(self.req, map=False))
        self.assertFalse(result['warning'])
        self.assertEqual((self.maps / 'pcd/老哨兵_01.pcd').read_bytes(), self.pcd)
        with self.assertRaisesRegex(ValueError, '已存在'):
            server.save_mapping(dict(self.req, map=False))

    def test_invalid_request_or_grid_never_stops_mapping(self):
        with patch.object(server, '_running_locked', return_value=True), patch.object(server, 'stop') as stop:
            for change in [dict(name=''), dict(name='../a'), dict(name='pcd'), dict(name='/tmp'),
                           dict(session='previous'), dict(map=False, pcd=False)]:
                with self.assertRaises(ValueError):
                    server.save_mapping(dict(self.req, **change))
            for change in [dict(version=900), dict(version=4000), dict(namespace='other'),
                           dict(values_b64='/////w==')]:
                server._atomic_write_json(self.grid, dict(self.payload, **change))
                with self.assertRaises(ValueError):
                    server.save_mapping(self.req)
            stop.assert_not_called()

    def point_cloud(self):
        cloud = (b'FIELDS x y z intensity normal_x normal_y normal_z curvature\n'
                 b'SIZE 4 4 4 4 4 4 4 4\nPOINTS 1\nDATA binary\n' + bytes(32))
        (self.session / 'scans.pcd').write_bytes(cloud)
        return cloud

    def test_point_lio_save_builds_checked_sim_bundle(self):
        self.point_cloud()
        server._atomic_write_json(self.grid, dict(self.payload, map_from_odom=[0.15, -0.2, math.pi / 2]))
        calls = []
        def run(label, argv, env, log):
            calls.append(argv)
            self.assertEqual(env['SRM27_ROBOT_MODEL'], 'legacy')
            if '--out-bundle' not in argv:
                return
            tmp = argv[argv.index('--out-bundle') + 1]
            (tmp / 'clouds').mkdir(parents=True)
            (tmp / 'clouds/000000.pcd').write_bytes(self.pcd)
            (tmp / 'map.pcd').write_bytes(self.pcd)
            (tmp / 'keyframes.txt').write_text('# header\n0 1000 0 0 0 0 0 0 1\n')
            import struct
            (tmp / 'sc_descriptors.bin').write_bytes(
                struct.pack('<4sIIBBiiddd', b'YXCS', 1, 1, 0, 0, 30, 90, 80, .6, .346388))

        config = dict(mode='sim', robot_model='legacy', mapping_frontend='point_lio', world='rmul_slalom')
        with patch.object(server, 'last_config', config), patch.object(server, '_prior_step', side_effect=run):
            saved = server.save_mapping(dict(self.req, prior=True))
        self.assertIsNone(saved['warning'])
        self.assertEqual(saved['keyframes'], 1)
        self.assertEqual(len(calls), 3)
        self.assertEqual(calls[0][calls[0].index('--level-mount') + 1], 'on')
        self.assertGreater(float(calls[0][calls[0].index('--mount-rpy') + 1]), 0)
        self.assertIn('--no-search', calls[0])
        self.assertIn('--yaw=90.0', calls[0])
        self.assertIn('--simulation', calls[-1])
        name = self.req['name']
        self.assertEqual(server.point_lio_sources()[name]['world'], 'rmul_slalom')
        self.assertEqual(server._default_zloc_map(name), saved['bundle'])
        scene = self.maps / 'rmul_slalom/simulation/sim.yaml'
        scene.parent.mkdir(parents=True)
        scene.write_text('world: rmul_slalom')
        command = server.build_command(dict(mode='sim', task='navigation', map=name,
                                            backend_optimization='prior', zloc_prior_map=saved['bundle']))
        self.assertEqual(command[command.index('--sim-config') + 1], str(scene))
        self.assertIn('--zloc-map', command)
        self.assertEqual(command[command.index('-w') + 1], 'rmul_slalom')
        with self.assertRaisesRegex(ValueError, '已存在'):
            server.build_mapping_prior(dict(config, name=name))
        with self.assertRaisesRegex(ValueError, '不一致'):
            server.build_mapping_prior(dict(config, mode='real', name=name, output='另一份'))

    def test_failed_conversion_keeps_original_files_and_allows_retry(self):
        cloud = self.point_cloud()
        config = dict(mode='sim', mapping_frontend='point_lio', robot_model='legacy')
        with patch.object(server, 'last_config', config), patch.object(
                server, '_prior_step', side_effect=ValueError('对齐失败')):
            saved = server.save_mapping(dict(self.req, prior=True))
        self.assertIn('对齐失败', saved['warning'])
        self.assertEqual(len(saved['files']), 3)
        self.assertEqual((server.PCD_DIR / '老哨兵_01.pcd').read_bytes(), cloud)
        self.assertIn(self.req['name'], server.point_lio_sources())
        self.assertFalse(list(server.PCD_DIR.glob('.prior-*')))
        self.assertFalse(list(server.BUNDLE_DIR.iterdir()))
        with patch.object(server, '_prior_step') as step, self.assertRaisesRegex(ValueError, '先验包不完整'):
            server.build_mapping_prior(dict(config, name=self.req['name']))
        self.assertEqual(step.call_count, 3)
        self.assertFalse(list(server.BUNDLE_DIR.iterdir()))

    def test_zlio_mapping_can_save_a_prior_like_point_lio(self):
        (self.session / 'scans.pcd').write_bytes(self.pcd)
        config = dict(mode='sim', robot_model='legacy', mapping_frontend='zlio')
        with patch.object(server, 'last_config', config), patch.object(
                server, 'build_mapping_prior', return_value={'keyframes': 2}) as build:
            result = server.save_mapping(dict(self.req, prior=True))
        self.assertIsNone(result['warning'])
        self.assertEqual(result['keyframes'], 2)
        self.assertEqual(build.call_args.args[0]['mapping_frontend'], 'zlio')
        self.assertEqual(server.point_lio_sources()[self.req['name']]['mapping_frontend'], 'zlio')

    def test_prior_rejects_wrong_frontend_partial_save_and_bad_paths(self):
        with patch.object(server, 'last_config', dict(mode='sim', mapping_frontend='unsupported')), \
                patch.object(server, 'stop') as stop:
            with self.assertRaisesRegex(ValueError, '生成先验包'):
                server.save_mapping(dict(self.req, prior=True))
            stop.assert_not_called()
        req = dict(mode='sim', name=self.req['name'], robot_model='legacy')
        with patch.object(server, 'last_config', req), self.assertRaises(ValueError):
            server.save_mapping(dict(self.req, prior=True, map=False))
        (self.session / 'scans.pcd').write_bytes(self.pcd[:-1])
        result = server.save_mapping(self.req)
        self.assertIn('PCD 未保存', result['warning'])
        self.assertFalse(server.point_lio_sources())
        with patch.object(server, '_prior_step') as step:
            for changes in [{}, dict(name='../test'), dict(output='/tmp/x'), dict(output='..'),
                            dict(mode='unknown'), dict(robot_model='bad'), dict(dongshao_mode='bad')]:
                with self.assertRaises(ValueError):
                    server.build_mapping_prior(dict(req, **changes))
            with patch.object(server, '_running_locked', return_value=True), self.assertRaisesRegex(ValueError, '停止'):
                server.build_mapping_prior(req)
            step.assert_not_called()

    def test_historical_point_lio_uses_real_mount_and_checks_pgm(self):
        self.point_cloud()
        server.save_mapping(self.req)
        (self.maps / self.req["name"] / "nav_debug.json").unlink()  # 历史地图没有建图来源元数据
        req = dict(name=self.req['name'], robot_model='legacy', mode='real', output='实车先验')
        with patch.object(server, '_prior_step') as step, self.assertRaisesRegex(ValueError, '先验包不完整'):
            server.build_mapping_prior(req)
        first, last = step.call_args_list[0].args[1], step.call_args_list[-1].args[1]
        self.assertLess(float(first[first.index('--mount-rpy') + 1]), 0)
        self.assertNotIn('--no-search', first)
        self.assertNotIn('--simulation', last)
        self.assertEqual(last[last.index('--sensor-z') + 1], '0.2966')
        (self.maps / '老哨兵_01/老哨兵_01.yaml').write_text('image: ../../outside.pgm')
        self.assertFalse(server.point_lio_sources())
        with self.assertRaisesRegex(ValueError, 'PGM'):
            server.build_mapping_prior(req)

    def test_real_dongshao_prior_uses_imu_height_from_runtime_description(self):
        self.point_cloud()
        config = dict(mode='real', robot_model='dongshao', dongshao_mode='normal',
                      mapping_frontend='point_lio')
        with patch.object(server, 'last_config', config):
            server.save_mapping(self.req)

        req = dict(name=self.req['name'], mode='real', robot_model='dongshao',
                   dongshao_mode='normal', output='洞哨先验')
        imu_height = 0.15250358688442325
        calls = []

        def capture_generation(label, argv, env, log):
            if label == '生成 Z-Localization 先验包':
                calls.append(argv)
                raise ValueError('captured generation command')

        with patch.object(server, '_real_imu_mount_height', return_value=imu_height) as height, \
                patch.object(server, '_prior_step', side_effect=capture_generation), \
                self.assertRaisesRegex(ValueError, 'captured generation command'):
            server.build_mapping_prior(req)

        height.assert_called_once_with(req)
        self.assertEqual(calls[0][calls[0].index('--sensor-z') + 1], str(imu_height))

    def test_incomplete_cloud_preserves_grid_and_reports_partial_result(self):
        (self.session / 'scans.pcd').write_bytes(self.pcd[:-1])
        result = server.save_mapping(self.req)
        self.assertEqual(len(result['files']), 2)
        self.assertIn('不完整', result['warning'])
        self.assertFalse((self.maps / 'pcd/老哨兵_01.pcd').exists())


class SemanticMapApiTests(unittest.TestCase):
    def setUp(self):
        from PIL import Image

        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.maps = self.root / 'maps'
        self.map_dir = self.maps / 'arena'
        self.map_dir.mkdir(parents=True)
        self.map_yaml = self.map_dir / 'arena.yaml'
        self.map_yaml.write_text(server.yaml.safe_dump({
            'image': 'arena.pgm', 'resolution': 0.25,
            'origin': [3.0, -1.5, math.pi / 3], 'negate': 0,
        }), encoding='utf-8')
        Image.new('L', (32, 24), 254).save(self.map_dir / 'arena.pgm')
        self.map = {'frame_id': 'map', 'zones': [{
            'code': 'enemy_supply_zone', 'type': 'forbidden', 'max_spin': 0,
            'polygon': [self._world(3, 4), self._world(10, 4),
                        self._world(10, 12), self._world(3, 12)],
        }]}
        patcher = patch.object(server, 'MAP_ROOT', self.maps)
        patcher.start()
        self.addCleanup(patcher.stop)

    @staticmethod
    def _world(u, v):
        resolution, (ox, oy, yaw) = 0.25, (3.0, -1.5, math.pi / 3)
        return [ox + resolution * (math.cos(yaw) * u - math.sin(yaw) * v),
                oy + resolution * (math.sin(yaw) * u + math.cos(yaw) * v)]

    def test_round_trip_rotated_map_and_empty_clear(self):
        result = server.save_semantic_map({'map': 'arena', 'semantic': self.map})
        self.assertEqual(result['semantic'], self.map)
        with patch.object(server, 'passage_geometry_defaults', return_value={}):
            loaded = server.passage_map('arena')['semantic']
        self.assertEqual(loaded['zones'][0]['code'], 'enemy_supply_zone')
        with self.assertRaisesRegex(ValueError, '勾选允许覆盖'):
            server.save_semantic_map({'map': 'arena', 'semantic': {'zones': []}})
        cleared = server.save_semantic_map({
            'map': 'arena', 'overwrite': True, 'semantic': {'frame_id': 'map', 'zones': []}})
        self.assertEqual(cleared['semantic']['zones'], [])
        with patch.object(server, 'passage_geometry_defaults', return_value={}):
            self.assertEqual(server.passage_map('arena')['semantic']['zones'], [])

    def test_rejects_duplicate_code_and_outside_vertex_without_writing(self):
        duplicate = {'frame_id': 'map', 'zones': [self.map['zones'][0], self.map['zones'][0]]}
        with self.assertRaisesRegex(ValueError, '重复'):
            server.save_semantic_map({'map': 'arena', 'semantic': duplicate})
        outside = {'frame_id': 'map', 'zones': [{
            **self.map['zones'][0], 'polygon': [self._world(40, 4), self._world(10, 4),
                                                  self._world(10, 12)],
        }]}
        with self.assertRaisesRegex(ValueError, '地图外'):
            server.save_semantic_map({'map': 'arena', 'semantic': outside})
        self.assertFalse((self.map_dir / 'semantic_map.yaml').exists())

    def test_rejects_semantic_sidecar_symlink(self):
        target = self.root / 'outside.yaml'
        target.write_text(server.yaml.safe_dump({'frame_id': 'map', 'zones': []}), encoding='utf-8')
        (self.map_dir / 'semantic_map.yaml').symlink_to(target)
        with self.assertRaisesRegex(ValueError, '符号链接'):
            server.passage_map('arena')

    def test_rejects_non_map_frame_at_save_time(self):
        with self.assertRaisesRegex(ValueError, 'map 坐标系'):
            server.save_semantic_map({'map': 'arena', 'semantic': {
                'frame_id': 'odom', 'zones': [],
            }})


class WaypointTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        mocks = patch.multiple(server, MISSION_DIR=self.root, available_maps=lambda: {'trial_01'})
        mocks.start()
        self.addCleanup(mocks.stop)

    def test_save_and_list_without_overwrite(self):
        request = {'map': 'trial_01', 'points': [[1, 2, 0.25], [3, 4, -0.75]]}
        saved = server.save_waypoints(request)
        self.assertEqual(saved['file'], 'trial_01_waypoints.yaml')
        path = self.root / saved['file']
        original = path.read_bytes()
        request['points'].pop()
        self.assertEqual(server.save_waypoints(request)['file'], 'trial_01_waypoint1.yaml')
        self.assertEqual(original, path.read_bytes())
        document = server.yaml.safe_load(original)
        self.assertEqual(document['frame_id'], 'map')
        self.assertEqual(document['waypoints'][1], {'x': 3, 'y': 4, 'yaw': -0.75})
        self.assertEqual(sorted(m['count'] for m in server.waypoint_missions()), [1, 2])

    def test_pass_through_launcher_defaults_to_diagnostics_off(self):
        from unittest.mock import Mock
        saved = server.save_waypoints({'map': 'trial_01', 'points': [[1, 2, 0.25]]})
        for option, expected in [(None, '--no-backtrack-guard'),
                                 (True, '--backtrack-guard'),
                                 (False, '--no-backtrack-guard')]:
            request = {'file': saved['file'], 'pass_through': True}
            if option is not None:
                request['backtrack_guard'] = option
            with patch.object(server, 'waypoint_proc', None), \
                    patch.object(server, '_refresh_waypoint_locked'), \
                    patch.object(server, 'waypoint_status', return_value={}), \
                    patch.object(server, 'WAYPOINT_LOG', self.root / 'waypoints.log'), \
                    patch.object(server.subprocess, 'Popen', return_value=Mock()) as launch, \
                    patch.object(server, 'waypoint_started_at'), \
                    patch.object(server, 'waypoint_exit_code'), \
                    patch.object(server, 'waypoint_result'), \
                    patch.object(server, 'waypoint_file'), \
                    patch.object(server, 'waypoint_pass_through'), \
                    patch.object(server, 'waypoint_command'):
                server.start_waypoint_mission(request)
                self.assertIn(expected, launch.call_args.args[0])

    def test_waypoint_manager_deletes_only_named_mission_file(self):
        saved = server.save_waypoints({'map': 'trial_01', 'points': [[1, 2, 0.25]]})
        self.assertTrue((self.root / saved['file']).is_file())
        self.assertTrue(server.mission_default_pass_through(saved['file']))
        self.assertEqual(server.delete_waypoint({'file': saved['file']}),
                         {'file': saved['file'], 'deleted': True})
        self.assertFalse((self.root / saved['file']).exists())
        with self.assertRaises(ValueError):
            server.delete_waypoint({'file': '../outside.yaml'})
        with self.assertRaises(ValueError):
            server.delete_waypoint({'file': saved['file']})

    def test_invalid_inputs(self):
        for name, points in [('../trial_01', [[1, 2, 3]]), ('trial_01', []),
                             ('trial_01', [[0, float('nan'), 1]]), ('trial_01', [[1, 2]])]:
            with self.assertRaises(ValueError):
                server.save_waypoints({'map': name, 'points': points})
        self.assertFalse(list(self.root.iterdir()))

    def test_capture_projects_body_and_rejects_bad_localization(self):
        data = dict(pick_source=5, picks=[], active=True, end=2000, updated=int(time.time() * 1000),
                    odom=[[1970, 2, 1, 0, 'odom']], correction=[[0, 5, 1, math.pi / 2]],
                    tf_age_ms=10, loc=[[1950, 'NORMAL', 'true', None, None, 'false']])
        with patch.object(server, 'live_snapshot', return_value=data):
            self.assertEqual(server.waypoint_capture()['pose'], [4, 3, math.pi / 2])
            data['tf_age_ms'] = 3000
            self.assertIsNone(server.waypoint_capture()['pose'])
            data['tf_static'] = True
            self.assertIsNotNone(server.waypoint_capture()['pose'])
            data['loc'][0][5] = 'true'
            self.assertIsNone(server.waypoint_capture()['pose'])
            data['loc'][0][5] = 'false'
            data['odom'][0][0] = 0
            self.assertIsNone(server.waypoint_capture()['pose'])


@unittest.skipUnless(live, '先 source ROS 环境以检查采集器')
class CollectorTests(unittest.TestCase):
    def test_whole_route_status_tracks_goal_identity_and_ignores_older_actions(self):
        from unittest.mock import Mock
        collector = object.__new__(live.LiveCollector)
        collector.prev_nav = None
        collector.add_sample = Mock()
        collector.add_event = Mock()

        def status(t, number, state=2):
            info = SimpleNamespace(stamp=SimpleNamespace(sec=t, nanosec=0),
                                   goal_id=SimpleNamespace(uuid=[number] * 16))
            return SimpleNamespace(goal_info=info, status=state)

        def send(*items, action='navigate_through_poses'):
            collector.handle_nav('nav', SimpleNamespace(status_list=items), action)

        send()
        send(status(4, 1))
        send(status(4, 1))
        send(status(5, 2), status(4, 1, 5))
        send(status(3, 3, 4), action='navigate_to_pose')
        send(status(5, 2, 4))
        self.assertEqual(collector.add_event.call_count, 3)
        self.assertEqual([c.args for c in collector.add_sample.call_args_list], [
            ('nav', [state, 'navigate_through_poses', uid * 16])
            for state, uid in [(2, '01'), (2, '02'), (4, '02')]])

    def test_long_recording_preserves_routes_and_passage_with_bounded_local_display_data(self):
        node = object.__new__(live.LiveCollector)
        rec = node.recorder = live.Recording('long', 'long', 0.)
        node.last_costmap_record, node.last_costmap_sig, node.costmap_msgs = {}, {}, {}
        node.throttle = lambda *_: False
        node.grid_payload = lambda msg: msg
        node.grid_signature = lambda msg: msg['seq']
        rec.now_ms = lambda: ms
        # 300 s, 400 × 400 局部代价图、50 Hz 预测和局部轨迹。
        with patch.object(live.time, 'monotonic', side_effect=lambda: ms / 1000):
            for ms in range(0, 300000, 20):
                for key in ('local', 'prediction'):
                    rec.add_path(key, [[1., 2.]] * 31, 'map')
                if ms % 1000 == 0:
                    node.handle_costmap('costmap', dict(w=400, h=400, seq=ms))
        for ms in (300000, 300020):
            rec.add_path('plan', [[3., 4.]], 'map')
            rec.add_sample('passage', [dict(phase=3)])
        self.assertFalse(rec.truncated)
        self.assertLess(rec.grid_bytes, live.MAX_RECORD_GRID_BYTES)
        self.assertLess(rec.path_points, live.MAX_RECORD_PATH_POINTS)
        self.assertGreaterEqual(rec.grid_samples['costmap'][-1][0], 294000)
        self.assertEqual([r[0] for r in rec.paths['local'][:2]], [0, 20])
        self.assertEqual(rec.paths['prediction'][-1][0] - rec.paths['prediction'][-2][0], 100)
        self.assertEqual(len(rec.paths['plan']), 2)
        self.assertEqual(len(rec.samples['passage']), 2)

    def test_avoidance_live_record_and_expiry(self):
        node = object.__new__(live.LiveCollector)
        node.samples, node.events, node.topic_counts = {}, [], {}
        node.recorder = live.Recording('test', 'test', 0.)
        node.selected_prefix = '/robot/'
        node.touch = node.now_ms = node.recorder.now_ms = lambda: 50
        key, types, category, _ = live.ROUTES['avoidance/status']
        self.assertEqual(types, {'std_msgs/msg/String'})
        status = dict(mode='predictive', reason='yield', output=1.8, proposed=.9, ttc=None)
        for data in (status, [], dict(mode='bad'), dict(reason='clear')):
            node.on_message(key, category, '/robot/avoidance/status', '/robot/',
                            SimpleNamespace(data=json.dumps(data)))
        self.assertEqual(list(node.samples[key]), [[50, status]])
        self.assertEqual(node.recorder.samples[key], [[50, status]])
        for age in (600, 601):
            rec = live.Recording('test', 'test', 0.)
            rec.seed(node.samples, {}, None, cursor_ms=50+age)
            self.assertEqual(key in rec.samples, age <= 600)

    def test_passage_events_use_executor_frames_and_do_not_reseed_stale_state(self):
        node = object.__new__(live.LiveCollector)
        node.samples, node.events, node.topic_counts = {}, [], {}
        node.recorder = live.Recording('test', 'test', 0.)
        node.selected_prefix = '/robot/'
        node.touch = node.now_ms = node.recorder.now_ms = lambda: ms
        msg = SimpleNamespace(phase=0, lane_index=0, direction=-1, target_yaw=math.nan,
                              distance_to_entry=.4, committed=True, under_beam=True,
                              lower_gimbal_requested=True, chassis_ready=False, blocked_lane=0)
        key, types, category, _ = live.ROUTES['passage/state']
        self.assertIn('srm27_minco_interfaces/msg/PassageState', types)
        for ms, phase in enumerate([0, 1, 2, 3, 3, 4, 5, 0]):
            msg.phase = phase
            node.on_message(key, category, '/robot/passage/state', '/robot/', msg)
            node.on_message('decision', 'decision', '/robot/decision/status', '/robot/',
                            SimpleNamespace(data='{"passage_phase": 1}'))
        recorded = node.recorder.samples['passage']
        self.assertEqual(len(recorded), 8)
        self.assertEqual(recorded[3][1]['lane_index'], 0)
        self.assertIsNone(recorded[3][1]['target_yaw'])
        self.assertEqual([e[2] for e in node.recorder.events if e[1] == '过洞阶段'],
                         ['预瞄', '对齐', '穿越', '退回', '受阻', '空闲'])
        for at, _, label, _ in node.recorder.events:
            self.assertEqual(live.PASSAGE_PHASES[recorded[at][1]['phase']], label)
        for age in (600, 601):
            rec = live.Recording('test', 'test', 0.)
            rec.seed(node.samples, {}, None, cursor_ms=ms + age)
            self.assertEqual('passage' in rec.samples, age <= 600)

    def test_gimbal_joint_feedback_and_rotation_are_collected(self):
        from unittest.mock import Mock
        collector = object.__new__(live.LiveCollector)
        collector.throttle = Mock(return_value=True)
        collector.add_sample = Mock()
        collector.handle_joint_state(SimpleNamespace(
            name=['other', 'gimbal_yaw_joint'], position=[0., .7], velocity=[0., 1.5]))
        self.assertEqual(collector.add_sample.call_args_list[0].args, ('joint', [.7]))
        self.assertEqual(collector.add_sample.call_args_list[1].args, ('gimbalRate', [1.5]))
        collector.add_sample.reset_mock()
        for names, positions, velocities in [(['other'], [1.], [1.]),
                                              (['gimbal_yaw_joint'], [], []),
                                              (['gimbal_yaw_joint'], [math.nan], [math.inf])]:
            collector.handle_joint_state(SimpleNamespace(
                name=names, position=positions, velocity=velocities))
        collector.add_sample.assert_not_called()
        self.assertEqual(live.ROUTES['rotation_cmd'][0], 'rotation')
        self.assertEqual(live.ROUTES['cmd_gimbal_vel'][0], 'gimbalCommand')

    def test_gap_timeout_clears_previous_width_without_blocking(self):
        from concurrent.futures import Future
        from unittest.mock import Mock
        collector = object.__new__(live.LiveCollector)
        collector.selected_prefix = collector.gap_namespace = ''
        collector.gap_started, collector.gap_received = 100, 98
        collector.gap_values = gap_parameters()
        collector.gap_errors = collector.gap_pending_errors = []
        future = Future()
        client = Mock()
        client.service_is_ready.return_value = False
        collector.gap_pending = {'planner_server': future}
        collector.gap_clients = {'planner_server': client}
        collector.create_client = Mock(return_value=client)
        with patch.object(live.time, 'monotonic', return_value=100.5):
            collector.poll_gap_parameters()
            self.assertAlmostEqual(collector.gap_snapshot()['width_m'], 0.8)
            collector.create_client.assert_not_called()
        with patch.object(live.time, 'monotonic', return_value=103):
            collector.poll_gap_parameters()
            self.assertIsNone(collector.gap_snapshot()['width_m'])
            self.assertIn('参数读取超时', collector.gap_snapshot()['errors'][0])
        self.assertTrue(future.cancelled())
        client.remove_pending_request.assert_called_once_with(future)

    def test_gap_parameters_are_batched_read_only_and_namespace_scoped(self):
        from concurrent.futures import Future
        from rclpy.parameter import Parameter
        from unittest.mock import Mock
        collector = object.__new__(live.LiveCollector)
        collector.selected_prefix = '/red_standard_robot1'
        collector.gap_clients = {}
        collector.gap_pending = collector.gap_values = None
        collector.gap_started = collector.gap_received = None
        collector.gap_namespace = None
        collector.gap_errors = collector.gap_pending_errors = []
        parameters = gap_parameters()
        clients = []

        def create_client(service, name):
            self.assertIs(service, live.GetParameters)
            self.assertTrue(name.startswith('/red_standard_robot1/'))
            node = name[len('/red_standard_robot1/'):-len('/get_parameters')]

            def read(request):
                future = Future()
                response = SimpleNamespace(values=[
                    Parameter(key, value=parameters[node].get(key)).get_parameter_value()
                    for key in request.names])
                future.set_result(response)
                return future

            client = Mock()
            client.service_is_ready.return_value = True
            client.call_async.side_effect = read
            clients.append(client)
            return client

        collector.create_client = create_client
        collector.destroy_client = Mock()
        with patch.object(live.time, 'monotonic', return_value=100):
            collector.poll_gap_parameters()
        self.assertIsNone(collector.gap_snapshot()['width_m'])
        with patch.object(live.time, 'monotonic', return_value=101):
            collector.poll_gap_parameters()
            self.assertAlmostEqual(collector.gap_snapshot()['width_m'], 0.8)
        with patch.object(live.time, 'monotonic', return_value=112):
            self.assertEqual(collector.gap_snapshot()['status'], 'stale')
        self.assertTrue(all(c.call_async.call_count == 1 for c in clients))
        collector.selected_prefix = ''
        self.assertIsNone(collector.gap_snapshot()['width_m'])
        collector.reset_gap_parameters('')
        self.assertEqual(collector.destroy_client.call_count, 4)
        self.assertIsNone(collector.gap_snapshot()['width_m'])

    def test_recording_keeps_launch_settings_without_paths_or_session(self):
        launch = server.recording_config(dict(mode='sim', rviz=True, gazebo_gui=False,
            robot_model='dongshao', zloc_prior_map='/tmp/pcd', ul_session='old'))
        expected = dict(mode='sim', rviz=True, gazebo_gui=False, robot_model='dongshao')
        self.assertEqual(launch, expected)
        with tempfile.TemporaryDirectory() as tmp, patch.object(live, 'RECORD_PENDING', Path(tmp)):
            rec = live.Recording('profile', 'test', time.time())
            rec.launch = launch
            rec.add_sample('processes', [[[150, 1, 'foo', None, 2, 1, None, None]], None, 1])
            rec.finish('sim', {}, {})
            data = json.loads((Path(tmp) / 'profile.json').read_text())
            self.assertEqual(data['launch'], expected)
            self.assertEqual(data['processes'][0][1][0][2], 'foo')

    def test_host_usage(self):
        ticks, first = live.host_usage(None)
        self.assertIsNone(first[0])
        _, sample = live.host_usage((ticks[0] - 100, ticks[1] - 50))
        for value in sample[:2]:
            self.assertTrue(0 <= value <= 100)
        self.assertTrue(0 < sample[2] <= sample[3])
        self.assertEqual(len(sample), 5)
        self.assertTrue(sample[4] is None or -40 <= sample[4] <= 150)

    def test_cpu_temperature_ignores_other_devices_and_handles_missing_readings(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            def put(path, value):
                file = root / 'class' / path
                file.parent.mkdir(parents=True, exist_ok=True)
                file.write_text(str(value))
            self.assertIsNone(live.cpu_temperature(root))
            for i, driver in enumerate(['nvme', 'iwlwifi_1', 'acpitz']):
                put(f'hwmon/hwmon{i}/name', driver)
                put(f'hwmon/hwmon{i}/temp1_input', 99000)
            put('thermal/thermal_zone0/type', 'acpitz')
            put('thermal/thermal_zone0/temp', 82000)
            self.assertIsNone(live.cpu_temperature(root))
            chip = 'hwmon/hwmon7/'
            put(chip+'name', 'coretemp\n')
            put(chip+'temp10_label', 'Core 8')
            put(chip+'temp10_input', 89000)
            self.assertEqual(live.cpu_temperature(root), 89)
            put('thermal/thermal_zone3/type', 'x86_pkg_temp')
            put('thermal/thermal_zone3/temp', 67500)
            self.assertEqual(live.cpu_temperature(root), 67.5)
            for i, temp in enumerate([69000, 71250, 'error', 999999], 1):
                put(chip+f'temp{i}_label', f'Package id {i-1}')
                put(chip+f'temp{i}_input', temp)
            self.assertEqual(live.cpu_temperature(root), 71.25)
            put(chip+'name', 'k10temp')
            put(chip+'temp1_label', 'Tdie')
            put(chip+'temp2_label', 'Tctl')
            self.assertEqual(live.cpu_temperature(root), 69.)

    def test_simulation_rate_requires_fresh_continuous_truth(self):
        truth = [[t, 0, 0, 0, 'odom', [], 0, 30. + .0004*t] for t in range(0, 4100, 100)]
        self.assertAlmostEqual(live.simulation_rate(truth, 4200), .4)
        self.assertIsNone(live.simulation_rate(truth, 4900))
        self.assertIsNone(live.simulation_rate(truth[-4:], 4000))
        self.assertIsNone(live.simulation_rate(truth[:10]+truth[-3:], 4000))
        self.assertIsNone(live.simulation_rate([r[:-1] for r in truth], 4000))
        truth[-1][-1] = 0.
        self.assertIsNone(live.simulation_rate(truth, 4000))
        self.assertIsNone(live.simulation_rate([], 4000))

    def test_cached_live_rows_match_uncached_json_and_record_at_new_origin(self):
        node = object.__new__(live.LiveCollector)
        node.samples, node.recorder = {}, None
        node.now_ms = lambda: 900
        key = 'test"嵌套'
        node.add_sample(key, [{'a': [0., None, '换行\n']}, 6])
        payload = {'updated': 1000, 'active': True, 'events': [], **node.samples}
        first = live.encode_live(payload, node.samples)
        self.assertEqual(json.loads(first), payload)
        self.assertEqual(live.encode_live(payload, node.samples), first)
        rec = live.Recording('cache', 'sim', 0.)
        rec.seed(node.samples, {}, None)
        self.assertEqual(rec.samples[key][0][0], 0)
        self.assertEqual(node.samples[key][0][0], 900)
        node.add_sample(key, [2], limit=1)
        self.assertEqual(json.loads(live.encode_live(payload, node.samples))[key], [[900, 2]])

    def test_http_window_matches_full_snapshot_and_cannot_cross_launch(self):
        import os
        samples = {'truth': [live.LiveRow([32, 1., 2.])],
                   'decision': [live.LiveRow([32, {'s': '速度,\n"测试"'}])]}
        payload = dict(active=True, launch_generation=14, updated=100000, host=[40], **samples)
        raw = live.encode_live(payload, samples, frame=True)
        with tempfile.TemporaryDirectory() as directory, patch.object(server, 'ensure_live_collector'), \
                patch.object(server, 'LIVE_JSON', Path(directory) / 'live.json'), \
                patch.object(server, '_running_locked', return_value=True), \
                patch.object(server, 'last_config', dict(mode='sim', task='navigation')), \
                patch.object(server, 'proc_started', 14), patch.object(server.time, 'time', return_value=101):
            for content in (raw, json.dumps(payload, indent=2)):
                server.LIVE_JSON.write_text(content)
                for modified in (100, 90):
                    os.utime(server.LIVE_JSON, (modified, modified))
                    fast = json.loads(server.live_snapshot(encoded=True))
                    self.assertEqual(fast, server.live_snapshot())
                    self.assertEqual(fast['decision'], samples['decision'])
                    self.assertEqual(fast['host'], [40] if modified == 100 else None)
                    self.assertNotIn('_window_crc32', fast)
                with patch.object(server, 'proc_started', 15):
                    self.assertNotIn('truth', json.loads(server.live_snapshot(encoded=True)))
            server.LIVE_JSON.write_text(raw.replace('速度', '损坏'))
            bad = json.loads(server.live_snapshot(encoded=True))
            self.assertFalse(bad['active'])
            self.assertIn('校验失败', bad['error'])
            self.assertNotIn('decision', bad)

    def test_serialized_odometry_has_independent_pose_and_velocity_clocks(self):
        from nav_msgs.msg import Odometry
        from rclpy.serialization import serialize_message
        node = object.__new__(live.LiveCollector)
        node.selected_prefix, node.topic_counts = '', {}
        node.topic_types = {'/odometry': 'nav_msgs/msg/Odometry'}
        node.last_emit, node.samples, node.recorder = {}, {}, None
        node.touch = node.now_ms = lambda: 10
        msg = Odometry(child_frame_id='base_link')
        msg.header.stamp.sec = 4
        msg.pose.pose.position.x = 1.25
        msg.twist.twist.linear.y = -.25
        raw = serialize_message(msg)
        with patch.object(live, 'deserialize_message', wraps=live.deserialize_message) as decode:
            for t in (1., 1.01, 1.08, 1.11):
                with patch.object(live.time, 'monotonic', return_value=t):
                    node.on_message('truth', 'odometry', '/odometry', '', raw)
            self.assertEqual(decode.call_count, 3)
        self.assertEqual(node.topic_counts['/odometry'], 4)
        self.assertEqual([r[1] for r in node.samples['truth']], [1.25, 1.25])
        self.assertEqual(node.samples['truth'][-1][-1], 4.)
        self.assertEqual([r[2] for r in node.samples['truthVel']], [-.25, -.25])

    def test_inactive_heartbeat_skips_history_and_keeps_host_and_picks(self):
        node = object.__new__(live.LiveCollector)
        node.samples = {'odom': [[1200, 1.5]]}
        node.paths = {'plan': [1000, [], 'map']}
        node.origin, node.last_data, node.last_write, node.dirty = None, 0., 0., False
        node.snapshot = lambda: dict(active=False, host=[40], picks=[1], **node.samples, **node.paths)
        with tempfile.TemporaryDirectory() as directory, patch.object(live, 'LIVE_JSON', Path(directory) / 'live.json'):
            node.flush()
            self.assertEqual(json.loads(live.LIVE_JSON.read_text()), dict(active=False, host=[40], picks=[1]))
            self.assertTrue(node.samples and node.paths)

    def test_temperature_recording_and_idle_host(self):
        node = object.__new__(live.LiveCollector)
        node.origin = None
        node.samples, node.cpu_ticks = {}, None
        node.process_sampler = live.ProcessSampler()
        node.recorder = live.Recording('test', 'sim', 0.)
        node.current_mode = lambda: 'sim'
        node.now_ms = lambda: 2000
        with patch.object(live, 'cpu_temperature', return_value=66.5):
            node.sample_host()
            self.assertEqual(node.usage[4:], [66.5, None])
            self.assertFalse(node.samples)
            self.assertFalse(node.recorder.samples)
            node.origin, node.last_data = time.monotonic()-2, time.monotonic()
            node.samples['truth'] = [[t, 0, 0, 0, 'odom', [], 0, .0005*t] for t in range(0, 2100, 100)]
            node.sample_host()
            self.assertEqual(node.samples['resources'][-1][5:], [66.5, .5])
            self.assertEqual(node.recorder.samples['resources'][-1][5:], [66.5, .5])
            self.assertEqual(node.samples['processes'][-1][1:], node.recorder.samples['processes'][-1][1:])
            self.assertTrue(node.samples['processes'][-1][1])
            node.current_mode = lambda: 'real'
            node.sample_host()
            self.assertIsNone(node.usage[5])

    def test_costmap_motion_and_picks(self):
        import array
        from geometry_msgs.msg import PointStamped, PoseStamped
        from nav_msgs.msg import OccupancyGrid
        collector = object.__new__(live.LiveCollector)
        collector.picks, collector.pick_seq = [], 0
        for msg in (PointStamped(), PoseStamped()):
            msg.header.frame_id = '/map'
            collector.capture_pick(msg)
        self.assertEqual(collector.picks, [[1, 'map', 0, 0, None], [2, 'map', 0, 0, 0]])
        grid = OccupancyGrid()
        grid.info.width = grid.info.height = 2
        grid.info.resolution = 0.05
        grid.data = [0, 1, 50, -1]
        first = collector.grid_signature(collector.grid_payload(grid))
        grid.info.origin.position.x = 1.0
        self.assertNotEqual(first, collector.grid_signature(collector.grid_payload(grid)))
        self.assertNotIn('values_b64', collector.grid_geometry(grid))
        grid.info.width = 256
        grid.info.height = 1
        grid.data = array.array('b', range(-128, 128))
        payload = collector.grid_payload(grid)
        self.assertEqual(base64.b64decode(payload['values_b64']), bytes(range(128, 256)) + bytes(range(128)))

    def test_map_snapshot_carries_only_fresh_slam_transform(self):
        from nav_msgs.msg import OccupancyGrid
        collector = object.__new__(live.LiveCollector)
        collector.selected_prefix = '/red_standard_robot1'
        collector.last_map_sig = ('map', 1, 1, 0.05)
        collector.record_hook = lambda *args: None
        collector.transforms = {('map', 'odom'): (1, 2, 0, 0, 0, 0, 1)}
        grid = OccupancyGrid()
        grid.info.width = grid.info.height = 1
        grid.info.resolution = 0.05
        grid.data = [100]
        for static, age in [(False, 0), (False, 3), (True, 0)]:
            collector.tf_static, collector.tf_received = static, time.monotonic() - age
            with patch.object(live, 'write_json_atomic') as write:
                collector.handle_map(grid, 42)
            payload = write.call_args.args[1]
            expected = [1, 2, 0] if not static and not age else None
            self.assertEqual(payload.get('map_from_odom'), expected)

    def test_mode_not_inferred_from_wheel_feedback(self):
        collector = object.__new__(live.LiveCollector)
        collector.selected_prefix = ''
        collector.topic_counts = {'/chassis_speed': 1}
        self.assertEqual(collector.current_mode(), 'real')
        collector.topic_counts['/chassis_odometry_gt'] = 1
        self.assertEqual(collector.current_mode(), 'sim')

    def test_untrusted_then_normal_retained_within_throttle_period(self):
        collector = object.__new__(live.LiveCollector)
        collector.prev_loc = 'NORMAL'
        calls = []
        collector.throttle = lambda *args: False
        collector.add_sample = lambda key, values: calls.append((key, values[0]))
        collector.add_event = lambda title, status, level: calls.append(('event', status))
        for state in ('NORMAL', 'LOST', 'NORMAL'):
            collector.handle_loc(SimpleNamespace(data='status=' + state))
        self.assertEqual(calls, [('loc', 'LOST'), ('event', 'LOST'), ('loc', 'NORMAL'), ('event', 'NORMAL')])


@unittest.skipIf(live is None, 'requires ROS message imports')
class ObstacleReplayTests(unittest.TestCase):
    def test_contact_between_truth_samples_and_merged_episode(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            for i in range(1, 6):
                rows = [f'{1 + step / 50:.2f},{i},2,{int(i == 2 and step in {1, 4, 17})}'
                        for step in range(21)]
                (root / f'random_obstacle_legacy_{i}.csv').write_text(
                    't,x,y,ego_contact\n' + '\n'.join(rows) + '\n')
            truth = [[i * 70, 0, 0, 0, 'map', [], 0, 1 + i / 20] for i in range(9)]
            frames, events = live.obstacle_replay(root, truth, 0.)
            self.assertEqual([e[0] for e in events], [0, 490])
            self.assertEqual(frames[0][1][1], [2, 2., 2., True])
            self.assertEqual(len(frames[2][1]), 5)
            with self.assertRaises(ValueError):
                live.obstacle_replay(root, truth, time.time() + 30.)
            with self.assertRaises(ValueError):
                live.obstacle_replay(root, truth[::-1], 0.)
            with self.assertRaises(ValueError):
                live.obstacle_replay(root, truth + [[700, 0, 0, 0, 'map', [], 0, 10.]], 0.)

    def test_delayed_flush_and_unfinished_tail_are_not_zero_contact(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            files = [root / f'random_obstacle_legacy_{i}.csv' for i in range(1, 6)]
            for path in files:
                path.write_text('t,x,y,ego_contact\n1,1,2,0\n1.05,1,2,0\n1.10,1,2,')
            truth = [[i * 50, 0, 0, 0, 'map', [], 0, 1 + i / 20] for i in range(10)]
            frames, events = live.obstacle_replay(root, truth, 0.)
            self.assertEqual(events[-1][1], '动态车回放截断')
            self.assertEqual(frames[-1][1], [])

            def flush(_):
                for i, path in enumerate(files):
                    with path.open('a') as stream:
                        stream.write(f'{int(i == 1)}\n1.45,1,2,0\n')

            with patch.object(live.time, 'sleep', side_effect=flush) as wait:
                frames, events = live.obstacle_replay(root, truth, 0., flush_timeout=.75)
            self.assertEqual(wait.call_count, 1)
            self.assertEqual([(e[0], e[1]) for e in events], [(100, '动态车接触')])
            self.assertEqual(len(frames[-1][1]), 5)
            files[0].write_text('t,x,y,ego_contact\n1,1,2,0\n1.1,1,2,X\n')
            with self.assertRaises(ValueError):
                live.obstacle_replay(root, truth, 0.)


class CleanupTests(unittest.TestCase):
    def test_zombie_group_does_not_block_restart_but_live_descendant_does(self):
        import os
        import subprocess
        import sys
        child = subprocess.Popen([sys.executable, '-c', 'pass'], start_new_session=True)
        try:
            os.waitid(os.P_PID, child.pid, os.WEXITED | os.WNOWAIT)
            self.assertFalse(server._group_alive(child.pid))
        finally:
            child.wait()
        with patch.object(server.os, 'killpg'), patch.object(server.os, 'getpgid',
                side_effect=lambda pid: 200 if pid in (200, 201) else 0), patch.object(
                server, 'read_stat', side_effect=lambda pid: None if pid == 201 else (_ for _ in ()).throw(ProcessLookupError())), \
                patch.object(server.os, 'scandir') as scan:
            scan.return_value.__enter__.return_value = [SimpleNamespace(name='201')]
            self.assertTrue(server._group_alive(200))


    def test_cleanup_reports_errors_after_all_scripts(self):
        with tempfile.TemporaryDirectory() as tmp, patch.multiple(
                server, proc=None, basic_proc=None, mapping_dir=None, last_config=None,
                last_result='', LOG=Path(tmp) / 'log'), patch.object(server, 'stop_teleop'), patch.object(
                server, 'stop_waypoint_mission'), patch.object(server.subprocess, 'run') as run:
            run.side_effect = [SimpleNamespace(returncode=1),
                               server.subprocess.TimeoutExpired('test', 30), FileNotFoundError('missing')]
            with self.assertRaisesRegex(ValueError, 'kill_nav.*退出码.*kill_gzb.*超时.*kill_rviz'):
                server.cleanup()
            self.assertEqual(server.status()['state'], 'error')
            run.side_effect = None
            run.return_value = SimpleNamespace(returncode=0)
            self.assertEqual(server.cleanup()['state'], 'stopped')


if __name__ == '__main__':
    unittest.main()
