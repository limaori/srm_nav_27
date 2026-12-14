#!/usr/bin/env python3
"""Small deterministic fixtures; intentionally independent from ROS and Gazebo."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import numpy as np

from blind_edge_replay import evidence
from navigation_report import benchmark, error_metrics, fault_score, manifest, telemetry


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
