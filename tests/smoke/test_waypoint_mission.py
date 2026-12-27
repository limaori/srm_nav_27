#!/usr/bin/env python3
"""Waypoint progress regression tests without starting navigation or a ROS node."""
import contextlib
import copy
import importlib.util
import io
from pathlib import Path as FilePath
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

ROOT = FilePath(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location(
    'waypoint_mission', ROOT / 'scripts/manual/waypoint_mission.py')
mission = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mission)


def pose(x, stamp=100):
    value = mission.PoseStamped()
    value.header.frame_id = 'map'
    value.header.stamp.sec = stamp
    value.pose.position.x = x
    value.pose.orientation.w = 1.0
    return value


class WaypointMissionTest(unittest.TestCase):
    def make_task(self):
        task = SimpleNamespace(
            args=mission.parse_args(['--pass-through']),
            waypoints=[pose(2.0), pose(3.2), pose(4.4)], index=0,
            robot_xy=Mock(return_value=(2.0, 0.0)), publish_markers=Mock(),
            get_logger=Mock(return_value=Mock()), target_pub=Mock(),
            mission_running=True, active_mode='through', state=mission.RUNNING,
            through_start_index=0, progress_received=False, retry_through_request=False,
            progress_generation_ns=0, goal_started_at=0.0,
            now_sec=Mock(return_value=1.0), recoveries=0,
            attempts=1, leg_min_distance=float('inf'), last_backtrack_log=float('-inf'),
            through_client=Mock(), on_feedback=Mock(),
            get_clock=Mock(return_value=SimpleNamespace(
                now=Mock(return_value=SimpleNamespace(nanoseconds=100_000_000_000)))),
        )
        task.through_request_poses = copy.deepcopy(task.waypoints)
        task.through_request_stamp = copy.deepcopy(task.waypoints[0].header.stamp)
        return task

    def progress(self, task, start, stamp=None):
        message = mission.Path()
        message.header = copy.deepcopy(task.through_request_poses[0].header)
        if stamp is not None:
            message.header.stamp.sec = stamp
        message.poses = copy.deepcopy(task.through_request_poses[start:])
        mission.WaypointMission.on_waypoint_progress(task, message)
        return message

    def test_default_radius_matches_behavior_trees(self):
        from xml.etree import ElementTree
        self.assertEqual(
            mission.parse_args(['--pass-through']).passed_radius, mission.PASS_THROUGH_RADIUS)
        self.assertFalse(mission.parse_args(['--pass-through']).backtrack_guard)
        paths = list((ROOT / 'src/bringup/srm27_nav_bringup/nav2_bt').glob(
            'navigate_through_poses_*.xml'))
        self.assertEqual(len(paths), 4)
        for path in paths:
            if path.name == 'navigate_through_poses_w_smoothing.xml':
                root = ElementTree.parse(path)
                self.assertIsNone(root.find('.//RemovePassedGoalsByRoute'), str(path))
                self.assertIsNone(root.find('.//AllIntermediateGoalsReached'), str(path))
                self.assertEqual(
                    root.find('.//ComputePathThroughPoses').get('goals'), '{goals}')
                continue
            node = ElementTree.parse(path).find('.//RemovePassedGoalsByRoute')
            self.assertIsNotNone(node, str(path))
            self.assertEqual(float(node.get('radius')), mission.PASS_THROUGH_RADIUS)

    def test_authoritative_progress_is_monotonic_and_continuous(self):
        task = self.make_task()
        for start in (0, 1, 2, 0, 1):
            previous = task.index
            self.progress(task, start)
            self.assertEqual(task.index, max(previous, start))
            self.assertEqual(task.state, mission.RUNNING)
        self.assertTrue(task.progress_received)
        self.assertEqual(task.publish_markers.call_count, 2)
        task.target_pub.publish.assert_called_with(task.waypoints[2])

    def test_old_request_and_invalid_suffix_are_ignored(self):
        task = self.make_task()
        self.progress(task, 2, stamp=99)
        invalid = mission.Path()
        invalid.header.stamp = copy.deepcopy(task.through_request_stamp)
        for poses in ([], [pose(12.0)], task.through_request_poses[:2]):
            invalid.poses = poses
            mission.WaypointMission.on_waypoint_progress(task, invalid)
        self.assertFalse(task.progress_received)
        self.assertEqual(task.index, 0)
        task.publish_markers.assert_not_called()

    def test_progress_can_arrive_before_retry(self):
        task = self.make_task()
        task.state = mission.PAUSE
        self.progress(task, 2)
        self.assertEqual(task.index, 2)
        self.assertEqual(task.state, mission.PAUSE)

    def test_retry_request_offset_is_respected(self):
        task = self.make_task()
        task.index = 1
        task.through_start_index = 1
        task.through_request_poses = task.through_request_poses[1:]
        self.progress(task, 1)
        self.assertEqual(task.index, 2)

    def test_tf_proximity_cannot_advance_script(self):
        task = self.make_task()
        task.result_future = None
        mission.WaypointMission.tick(task)
        task.robot_xy.assert_not_called()
        self.assertEqual(task.index, 0)

    def test_diagnostic_never_cancels_or_pauses(self):
        task = self.make_task()
        task.cancel_current = Mock()
        for distance in (4.0, 3.0, 6.0, float('nan'), float('inf'), 0.0):
            mission.WaypointMission.check_backtrack(task, distance)
        task.cancel_current.assert_not_called()
        self.assertEqual(task.state, mission.RUNNING)
        self.assertEqual(task.index, 0)
        task.get_logger.return_value.warn.assert_called_once()

    def test_success_with_delayed_progress_does_not_replay_points(self):
        task = self.make_task()
        task.result_future = Mock()
        task.result_future.result.return_value = SimpleNamespace(
            status=mission.GoalStatus.STATUS_SUCCEEDED)
        task.on_waypoint_failed = Mock()
        task.finish_mission = Mock()
        mission.WaypointMission.tick(task)
        task.on_waypoint_failed.assert_not_called()
        task.finish_mission.assert_called_once()
        self.assertEqual(task.index, 3)

    def test_failure_without_authoritative_progress_stops(self):
        task = self.make_task()
        mission.WaypointMission.on_waypoint_failed(task, 'ABORTED')
        self.assertEqual(task.state, mission.IDLE)
        self.assertFalse(task.mission_running)
        task.through_client.send_goal_async.assert_not_called()

    def test_retry_dispatches_only_authoritative_remaining_suffix(self):
        task = self.make_task()
        self.progress(task, 1)
        mission.WaypointMission.on_waypoint_failed(task, 'ABORTED')
        self.assertEqual(task.state, mission.PAUSE)
        task.send_through_poses = Mock()
        task.send_to_pose = Mock()
        mission.WaypointMission.send_current(task)
        task.send_through_poses.assert_called_once_with(task.waypoints[1:], True, '')
        task.send_to_pose.assert_not_called()

    def test_retry_keeps_navigation_request_identity(self):
        task = self.make_task()
        self.progress(task, 1)
        identity = copy.deepcopy(task.through_request_stamp)
        mission.WaypointMission.on_waypoint_failed(task, 'ABORTED')
        self.assertTrue(task.retry_through_request)
        mission.WaypointMission.send_through_poses(task, task.waypoints[1:])
        self.assertEqual(task.through_request_stamp, identity)
        self.assertTrue(task.progress_received)
        self.assertEqual(task.through_start_index, 1)

    def test_timeout_cancel_cannot_retry_with_invalid_progress(self):
        task = self.make_task()
        self.progress(task, 1)
        task.goal_handle = Mock()
        task.goal_future = None
        mission.WaypointMission.cancel_current(task, 'timeout')
        mission.WaypointMission.on_waypoint_failed(task, 'TIMEOUT')
        self.assertFalse(task.mission_running)
        self.assertFalse(task.retry_through_request)

    def test_cancel_invalidates_request_token(self):
        task = self.make_task()
        task.goal_handle = Mock()
        task.goal_future = None
        mission.WaypointMission.cancel_current(task, 'stop')
        self.assertIsNone(task.through_request_stamp)
        self.progress(task, 2)
        self.assertEqual(task.index, 0)

    def test_dispatch_has_unique_identity_and_copied_poses(self):
        task = self.make_task()
        original = copy.deepcopy(task.waypoints)
        mission.WaypointMission.send_through_poses(task, task.waypoints)
        first_stamp = copy.deepcopy(task.through_request_stamp)
        first_goal = task.through_client.send_goal_async.call_args.args[0]
        self.assertEqual(task.waypoints, original)
        self.assertEqual(first_goal.poses, task.through_request_poses)
        self.assertIsNot(first_goal.poses[0], task.through_request_poses[0])
        mission.WaypointMission.send_through_poses(task, task.waypoints)
        self.assertNotEqual(task.through_request_stamp, first_stamp)
        self.assertEqual(task.state, mission.SEND)
        task.target_pub.publish.assert_called_with(task.waypoints[-1])

    def test_legacy_radius_is_ignored_but_skip_is_rejected(self):
        self.assertNotEqual(
            mission.parse_args(['--pass-through', '--passed-radius', 'nan']).passed_radius,
            mission.parse_args(['--pass-through', '--passed-radius', 'nan']).passed_radius)
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(mission.main(['--pass-through', '--on-failure', 'skip']), 2)


if __name__ == '__main__':
    unittest.main()
