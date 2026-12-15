#!/usr/bin/env python3
"""Small deterministic fixtures; intentionally independent from ROS and Gazebo."""
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import numpy as np

from blind_edge_replay import evidence
from fault_recovery_acceptance import fresh_plan, offset_pose, planar, valid_jump
from navigation_report import benchmark, error_metrics, fault_score, manifest, telemetry
from slalom_report import measurements, resource_samples


def control(t, phase, epoch):
    return dict(event='controller', sim=t, values={
        'localization_gate': phase, 'execution_epoch': str(epoch),
        'planning_result': 'success' if phase == 'running' else 'localization_hold',
        'total_control_time_ms': '11.0', 'map_age': '0.0'})


def fault():
    return [control(.9, 'running', 8),
            dict(event='localization_state', sim=1., status='LOST'),
            control(1.01, 'untrusted', 9),
            dict(event='command', sim=1.05, topic='cmd_vel_sim', velocity=[0, 0, 1]),
            dict(event='truth', sim=1.1, speed=.01),
            dict(event='localization_state', sim=1.15, status='NORMAL', pose_trusted='true',
                 tf_frozen='false', tf_published='true', stamp_ns='1149000000'),
            dict(event='truth', sim=1.22, speed=0),
            dict(event='truth', sim=1.4, speed=0),
            control(1.5, 'await_new_path', 9), dict(event='truth', sim=1.55, speed=0),
            control(1.6, 'running', 9),
            dict(event='truth', sim=1.7, speed=.4)]


class OfflineReport(unittest.TestCase):
    def test_odom_jump_is_an_offset_not_an_absolute_pose(self):
        for mode, dx, degrees in [('position', 1., 0.), ('yaw', 0., 55.), ('yaw75', 0., 75.)]:
            with self.subTest(mode=mode):
                half = math.radians(170) / 2
                pose = SimpleNamespace(position=SimpleNamespace(x=2., y=-1., z=.1),
                                       orientation=SimpleNamespace(x=0., y=0., z=math.sin(half),
                                                                   w=math.cos(half)))
                offset_pose(pose, mode)
                x, y, yaw = planar(pose)
                self.assertEqual((x, y, pose.position.z), (2. + dx, -1., .1))
                self.assertAlmostEqual(math.remainder(math.degrees(yaw) - 170, 360), degrees)

    def test_jump_requires_measured_offset_and_restoration(self):
        jump = dict(mode='yaw', raw=[1., 2., math.radians(170)], modified=[1., 2., math.radians(-135)],
                    frames=4, first_ns=1, restored_ns=200_000_001)
        self.assertTrue(valid_jump(jump))
        for change in (dict(frames=0), dict(restored_ns=100), dict(mode='yaw75'), dict(modified=jump['raw'])):
            self.assertFalse(valid_jump(dict(jump, **change)))

    def test_fault_order_and_missing_samples(self):
        events = fault()
        score = fault_score(events, 1., True)
        self.assertTrue(score['sequence_ok'])
        self.assertAlmostEqual(score['resume_s'], .7)
        self.assertFalse(fault_score(events, 1., False)['sequence_ok'])
        self.assertFalse(fault_score(events[:-1], 1., True)['sequence_ok'])
        self.assertTrue(fault_score(events[:7], 1., False)['sequence_ok'])
        self.assertIsNone(fault_score(events[:7], 1., False)['resume_s'])
        for key in ('command', 'controller', 'truth'):
            subset = [e for e in events if e['event'] != key]
            self.assertFalse(fault_score(subset, 1., True)['sequence_ok'])

    def test_recovery_requires_fresh_matching_plan_and_accepted_trajectory(self):
        old = dict(event='request', sim=.9, epoch=3, version=41)
        accepted = control(1.6, 'running', 9)
        accepted['values']['external_validation_result'] = 'accepted'
        window = [dict(event='plan', sim=1.5), dict(old, sim=1.52, version=42),
                  dict(old, event='trajectory', sim=1.56, version=42), accepted]
        self.assertTrue(fresh_plan(window, [old, *window], 1.))
        for i in range(len(window)):
            self.assertFalse(fresh_plan(window[:i] + window[i+1:], [old, *window], 1.))
        window[2]['version'] = 41
        self.assertFalse(fresh_plan(window, [old, *window], 1.))
        window[1]['version'] = 41
        self.assertFalse(fresh_plan(window, [old, *window], 1.))

    def test_reject_old_results_cancellation_and_escape_motion(self):
        events = fault()
        events[-2] = control(1.6, 'running', 8)
        self.assertFalse(fault_score(events, 1., True)['sequence_ok'])
        for extra in [dict(event='status', action='navigate_to_pose', state=5, sim=1.52),
                      dict(event='command', sim=1.52, topic='cmd_vel_sim', velocity=[.1, 0, 0])]:
            events = fault()
            events.insert(-2, extra)
            self.assertFalse(fault_score(events, 1., True)['sequence_ok'])

    def test_interpolate_without_fitting_or_bridging_missing_data(self):
        truth = {t/10: np.array([t/10, 0.]) for t in range(15)}
        poses = {t/10+.05: np.array([t/10+.08, .04]) for t in range(14)}
        result = error_metrics(truth, poses)
        self.assertAlmostEqual(result['rmse_m'], .05)
        self.assertAlmostEqual(result['relative_1s_m']['maximum'], 0)
        del truth[.6], truth[.7], truth[.8]
        self.assertLess(error_metrics(truth, poses)['coverage'], 1)

    def test_map_refresh_does_not_reset_source_age(self):
        events = [dict(event='truth', stamp=1., sim=1., x=0., y=0.),
                  dict(event='map_pose', stamp=1., sim=1., xy=[0., 0.]),
                  dict(event='cloud', sim=1., t=1., name='raw', points=200),
                  control(1.01, 'running', 1),
                  dict(event='cloud', sim=1.4, t=1.4, name='raw', points=0),
                  control(1.5, 'running', 1)]
        result = telemetry(events, 100, True)
        self.assertEqual(result['errors'], ['missing_backend'])
        self.assertEqual(result['samples']['age/raw_s']['maximum'], .5)
        self.assertEqual(result['sampled_control_overruns'], 2)
        self.assertFalse(telemetry(events, 50)['errors'])
        self.assertTrue(telemetry([], 50)['errors'])

    def test_mid_session_clock_and_early_cloud(self):
        events = [dict(event='status', sim=0., wall=.1),
                  dict(event='truth', stamp=71., sim=71., wall=.2, x=0., y=0.),
                  dict(event='cloud', sim=71., t=71.01, name='raw', points=1),
                  dict(control(71.02, 'running', 1), wall=.22)]
        report = telemetry(events, 50)
        self.assertAlmostEqual(report['rtf'], 1.)
        self.assertAlmostEqual(report['samples']['age/raw_s']['maximum'], .01)

    def test_period_excludes_inter_goal_wait_and_measures_first_acceptance(self):
        def diagnostic(t):
            return dict(event='controller', stamp=t, wall=t, sim=t, values=dict(
                goal_epoch='1', planning_result='external_trajectory', esdf_reused='false',
                external_validation_result='accepted', missed_deadline_count='0',
                rejected_stale_result_count='0'))
        events = [dict(event='goal_sent', wall=0.),
                  dict(event='request', wall=.01, epoch=1, version=5),
                  dict(event='trajectory', wall=.02, epoch=1, version=5),
                  diagnostic(.03), diagnostic(.05), dict(event='goal_sent', wall=2.),
                  diagnostic(2.01)]
        sample, counts = measurements(events, [], 0.)
        self.assertEqual(len(sample['period_ms']), 1)
        self.assertAlmostEqual(sample['period_ms'][0], 20.)
        self.assertAlmostEqual(sample['first_accept_wall_ms'][0], 20.)
        self.assertEqual(counts['unmatched_requests'], 0)

    def test_cpu_comparison_requires_same_processes_and_route_window(self):
        rows = [(t, {pid: ['controller_server', cpu, 2**20, 3]})
                for t, pid, cpu in [(0, 1, 10.), (.5, 1, 11.), (1, 1, 11.25), (1.5, 2, 1.)]]
        sample, = resource_samples(rows, .2, 2.)
        self.assertEqual(sample['cores'], .5)
        self.assertEqual(sample['rss_mib'], 1.)

    def test_no_data_is_not_a_drop(self):
        scan = np.zeros((12, 10))
        scan[:, 4:] = -.05
        self.assertEqual(evidence(scan, .02)[0], 'drop')
        self.assertEqual(evidence(scan, .4)[0], 'stale')
        scan[:, 3] = np.nan
        self.assertEqual(evidence(scan, .02)[0], 'unknown')

    def test_hashes_and_incomplete_pairs(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            scene = root / 'sim.yaml'
            scene.write_text('a: 1')
            (root / 'goals.json').write_text('{}')
            meta = root / 'meta.json'
            meta.write_text(json.dumps({'seed': 5}))
            args = SimpleNamespace(scene=root, snapshot=[], run_metadata=meta)
            old = manifest(args)
            scene.write_text('a: 2')
            self.assertNotEqual(old['sha256'], manifest(args)['sha256'])
            self.assertEqual(old['run']['seed'], 5)
            bad = root / 'bad.csv'
            bad.write_text('seed,hz,index,stage,ok,ms\n1,50,0,plan,1,1\n')
            with self.assertRaisesRegex(ValueError, 'incomplete'):
                benchmark(bad)


if __name__ == '__main__':
    unittest.main()
