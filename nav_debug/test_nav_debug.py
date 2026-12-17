"""调试台回归：不启动 ROS 节点、不下发任务，文件写入仅使用临时目录。"""
import math
import re
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import nav_debug_server as server

try:
    import nav_debug_live as live
except ModuleNotFoundError as exc:
    if exc.name != 'rclpy':
        raise
    live = None


class ReleaseLayoutTests(unittest.TestCase):
    def test_web_bundle_and_version(self):
        page = (server.STATIC / 'index.html').read_text(encoding='utf-8')
        self.assertIn(f'v{server.VERSION} 正式版', page)
        for asset in re.findall(r'(?:src|href)="([^"]+)"', page):
            with self.subTest(asset=asset):
                self.assertTrue((server.STATIC / asset).is_file())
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

    def test_explicit_localization_modes(self):
        with patch.object(server, 'available_maps', return_value={'arena'}):
            config = dict(mode='sim', task='navigation', map='arena')
            for overrides in ({'localization_mode': 'ground_truth'}, {'backend_enabled': False},
                              {'localization_frontend': 'point_lio'}):
                self.assertNotIn('--zloc-backend', server.build_command(dict(config, **overrides)))

    def test_launch_form_defaults(self):
        page = (server.STATIC / 'index.html').read_text(encoding='utf-8')
        for marker in ('value="legacy" selected', 'value="lio" checked',
                       'value="zloc_backend" selected', 'name="backendEnabled" checked',
                       'name="gazeboGui" checked'):
            self.assertIn(marker, page)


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
    def test_host_usage(self):
        ticks, first = live.host_usage(None)
        self.assertIsNone(first[0])
        _, sample = live.host_usage((ticks[0] - 100, ticks[1] - 50))
        for value in sample[:2]:
            self.assertTrue(0 <= value <= 100)
        self.assertTrue(0 < sample[2] <= sample[3])

    def test_costmap_motion_and_picks(self):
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

    def test_mode_not_inferred_from_wheel_feedback(self):
        collector = object.__new__(live.LiveCollector)
        collector.selected_prefix = ''
        collector.topic_counts = {'/chassis_speed': 1}
        self.assertEqual(collector.current_mode(), 'real')
        collector.topic_counts['/chassis_odometry_gt'] = 1
        self.assertEqual(collector.current_mode(), 'sim')


if __name__ == '__main__':
    unittest.main()
