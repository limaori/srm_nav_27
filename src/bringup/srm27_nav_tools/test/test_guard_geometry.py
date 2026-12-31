# Copyright 2026 SRM
# SPDX-License-Identifier: Apache-2.0
"""Check the compiled collision kernels against the source-only implementation."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import cloud_motion
from cloud_motion import FloorMap
import predictive_guard as guard


@unittest.skipIf(guard.geometry is None, 'build srm27_nav_tools to test the native module')
class GeometryTests(unittest.TestCase):
    def test_fast_reversal_cost_with_irregular_times_and_stale_tracks(self):
        rng = np.random.default_rng(2708)
        for n in (1, 8, 16, 32):
            samples = rng.uniform(-2., 2., (60, n, 4))[:, :, ::2]
            times = np.sort(rng.uniform(.0, 1.0, n))
            for age in (-.03, .07, .25, .6, 1.):
                cars = [cloud_motion.Track(
                    j, 1. - age, np.array([.2, .3]), np.array([v, .0]),
                    hits=7, cruise=2.75, axis=np.array([.8, -.6]))
                        for j, v in enumerate((0., 3., -2.5))]
                args = (samples, cars, [tr.centre for tr in cars], 1., times)
                native = cloud_motion.turn_risk(*args)
                with patch.object(cloud_motion, 'geometry', None):
                    expected = cloud_motion.turn_risk(*args)
                np.testing.assert_allclose(native, expected, atol=1.e-12)
        with self.assertRaises(ValueError):
            guard.geometry.turn_risk(samples, times, np.ones(1), np.ones(2), 2., .1, .8, .2)

    def test_queued_command_and_brake_trajectory(self):
        rng = np.random.default_rng(2705)
        for delay, reaction in ((0., .04), (.05, .10), (.083, .19), (.40, .4)):
            for speed in (0., .2, 2.8, 4.):
                velocity = speed * rng.uniform(-1., 1., 2)
                previous = rng.uniform(-3., 3., 2)
                targets = rng.uniform(-3., 3., (60, 4))[:, ::2]
                targets[0] = 0.
                args = (targets, velocity, delay, 4.949, reaction, previous, 10.)
                for split in (False, True):
                    actual = guard.travel(*args, split_power=split)
                    with patch.object(guard, 'geometry', None):
                        expected = guard.travel(*args, split_power=split)
                    for native, reference in zip(actual, expected):
                        np.testing.assert_allclose(native, reference, rtol=1.e-12, atol=1.e-12)

    def test_braking_against_each_target_until_end_of_horizon(self):
        rng = np.random.default_rng(2706)
        improvements = 0
        for m in (1, 3, 16):
            for j in range(24):
                n = 17 + j % 12
                velocity = rng.uniform(-1., 1., 2)
                _, stop, _ = guard.travel(guard._RINGS * 2.4, velocity, .05, 4.949)
                centres = rng.uniform(-3., 3., (m, 2))
                velocities = rng.uniform(-2., 2., (m, 2))
                centres[0] = [1.14, .1]
                velocities[0] = [-1.4, 0.]
                future = centres + guard.TIMES[:n, None, None]*velocities
                blind = rng.random(m) < .4
                args = (stop[:, :n], future, rng.uniform(.8, .9, (n, m)),
                        centres, blind, rng.random(m), .433)
                actual = guard.safer_stops(*args)
                with patch.object(guard, 'geometry', None):
                    expected = guard.safer_stops(*args)
                np.testing.assert_array_equal(actual, expected)
                self.assertFalse(actual[guard._STOP])
                improvements += actual.sum()
        self.assertGreater(improvements, 0)

    def compare_sweep(self, *args):
        actual = guard.sweep_paths(*args)
        with patch.object(guard, 'geometry', None):
            expected = guard.sweep_paths(*args)
        for native, reference in zip(actual, expected):
            np.testing.assert_allclose(native, reference, rtol=1.e-12, atol=1.e-12)
        return actual

    def test_curves_and_occlusion(self):
        rng = np.random.default_rng(2701)
        for m in (1, 3, 16):
            for k in range(8):
                velocity = rng.uniform(-2., 2., 2)
                paths, stop, times = guard.travel(guard._RINGS * 2.8, velocity, .05, 4.949)
                ref = paths[0, :12] + rng.normal(0., .05, (12, 2)) if k % 2 else None
                centres = rng.normal(size=(m, 4))[:, ::2]
                future = centres + guard.TIMES[:, None, None] * rng.normal(size=(m, 2))
                radii = rng.uniform(.7, 1.3, (31, m))
                blind = rng.random(m) < (k // 2) / 3.
                end = int(np.ceil(times.max() / guard.STEP))
                self.compare_sweep(paths, stop, times, ref, future, radii, centres,
                                   blind, rng.random(m), max(16, end), end, .433)

    def test_exposure_includes_the_stationary_tail_without_vetoing_a_valid_brake(self):
        # A vehicle reaches the stopped chassis only after the brake has
        # finished. Preserve the braking decision and score this separately.
        paths = np.zeros((1, len(guard.TIMES), 2))
        centres = np.array([[1.5, 0.]])
        future = centres + guard.TIMES[:, None, None] * np.array([[-2., 0.]])
        radii = np.full((len(guard.TIMES), 1), .75)
        _, _, brake, exposure, _, _ = self.compare_sweep(
            paths, paths, np.array([.15]), None, future, radii, centres,
            np.zeros(1, bool), np.ones(1), 16, 3, .433)
        self.assertGreater(brake[0], 0.)
        self.assertAlmostEqual(exposure[0], -.75)

    def test_tangency_initial_overlap_and_stationary(self):
        paths = np.zeros((2, 31, 2))
        paths[0, 1:, 0] = 2.
        centres = np.array([[1., .25], [0., 0.], [0., 2.]])
        future = np.broadcast_to(centres, (31, 3, 2))
        *_, closest, ttc = self.compare_sweep(
            paths, paths, np.array([.25, .10]), None, future, np.full((31, 3), .25),
            centres, np.zeros(3, bool), np.ones(3), 16, 5, .433)
        np.testing.assert_allclose(closest, [0., -.25, 1.75])
        np.testing.assert_allclose(ttc, [.025, 0., np.inf])

    def test_wall_sweep_rotated_origin_and_grid_edges(self):
        rng = np.random.default_rng(2702)
        cells = np.zeros((40, 60))
        cells[20:30, 20] = 1
        field = FloorMap(cells, .05, [-1., -1.])
        for angle in (0., .8, -1.4):
            field.set_transform(.05, -.15, angle)
            pos = np.array([.29, .1])
            paths = rng.uniform(-.09, .09, size=(60, 17, 4)).cumsum(axis=1)[:, :, ::2]
            paths[0] = 0.
            paths[1] = -2.
            actual = guard.wall_clearance(field, pos, paths)
            with patch.object(guard, 'geometry', None):
                expected = guard.wall_clearance(field, pos, paths)
            np.testing.assert_array_equal(actual, expected)
            self.assertEqual(actual[1], 0.)

    def test_sparse_dilation_and_order(self):
        rng = np.random.default_rng(4083)
        for cells in (np.empty((0, 2), int),
                      np.array([[6, 6], [3, 3], [3, 3], [141, 141], [138, 139]]),
                      rng.integers(3, 142, size=(1500, 4))[:, ::2],
                      rng.integers(3, 142, size=(7000, 2))):
            actual = cloud_motion.components(cells)
            with patch.object(cloud_motion, 'geometry', None):
                expected = cloud_motion.components(cells)
            np.testing.assert_array_equal(actual, expected)
        with self.assertRaises(ValueError):
            cloud_motion.components(np.array([[0, 72]]))

    def test_scan_centres(self):
        grid = FloorMap(np.zeros((256, 256)), .05, [-6.4, -6.4])
        rng = np.random.default_rng(971)
        for count in (1, 2, 6):
            noise = rng.uniform(-5., 5., (135, 3))
            noise[:, 2] = .2
            arc = np.linspace(-1.0, 1.0, 24)
            x = np.vstack([np.column_stack((2. - .274*np.cos(arc),
                                             j + .274*np.sin(arc),
                                             np.full_like(arc, .2))) for j in range(count)])
            xyz = np.vstack((noise, x)).astype(np.float32)
            actual = cloud_motion.detect(xyz, np.zeros(2), grid)
            with patch.object(cloud_motion, 'geometry', None):
                expected = cloud_motion.detect(xyz, np.zeros(2), grid)
            self.assertTrue(actual)
            np.testing.assert_array_equal(actual, expected)

    def test_partial_arcs_scattered_across_scan(self):
        grid = FloorMap(np.zeros((320, 320)), .05, [-8., -8.])
        rng = np.random.default_rng(9712)
        for dtype in (np.float32, np.float64):
            for count in (4, 19, 80, 250):
                for _ in range(6):
                    robot = rng.uniform(-.6, .6, 2)
                    grid.set_transform(*robot, rng.uniform(-np.pi, np.pi))
                    angles = np.arange(6)*np.pi/3. + rng.uniform(-.3, .3)
                    origins = rng.uniform(1., 4.8, (6, 1))*np.stack((np.cos(angles), np.sin(angles)), 1)
                    arcs = angles[:, None] + rng.uniform(-1.1, 1.1, (6, count))
                    xy = robot + origins[:, None] - .274*np.stack((np.cos(arcs), np.sin(arcs)), 2)
                    xy += rng.normal(0., .008, xy.shape)
                    scan = np.empty((6*count, 6), dtype=dtype)[:, ::2]
                    scan[:, :2] = rng.permutation(xy.reshape(-1, 2))
                    scan[:, 2] = .15
                    actual = cloud_motion.detect(scan, robot, grid)
                    with patch.object(cloud_motion, 'geometry', None):
                        expected = cloud_motion.detect(scan, robot, grid)
                    self.assertTrue(actual)
                    self.assertEqual(actual[0].dtype, dtype)
                    np.testing.assert_allclose(actual, expected, rtol=1.e-12, atol=1.e-12)

    def test_inconsistent_dimensions(self):
        for labels in ([1], [0, 1], [1, 3], [1, -1]):
            with self.assertRaises(ValueError):
                guard.geometry.centres(np.zeros((2, 2)), np.array(labels), np.zeros(2))
        for points, eye in ((np.empty((1, 3)), np.zeros(2)), (np.empty((1, 2)), np.zeros(1))):
            with self.assertRaises(ValueError):
                guard.geometry.centres(points, np.ones(1, int), eye)
        with self.assertRaises(ValueError):
            guard.geometry.travel(np.zeros((2, 2)), np.zeros(2), np.zeros(2),
                                  .05, 4.949, 10., 31, guard.TIMES)
        with self.assertRaises(ValueError):
            guard.geometry.safer_stops(np.zeros((2, 3, 2)), np.zeros((3, 1, 2)),
                                       np.ones((3, 1)), np.zeros((1, 2)), np.zeros(1),
                                       guard._STOP, .025)
        with self.assertRaises(ValueError):
            guard.geometry.walls(np.zeros((3, 4)), np.eye(2), np.zeros(2),
                                 np.zeros(2), np.zeros((1, 3, 1)), .05)
        with self.assertRaises(ValueError):
            guard.geometry.sweep(np.zeros((1, 31, 2)), np.zeros((1, 0, 2)), np.zeros((1, 31, 2)),
                                 np.ones(1), np.zeros((31, 2, 2)), np.ones((31, 1)),
                                 np.zeros((2, 2)), np.zeros(2), .74, 16, .05)


if __name__ == '__main__':
    if guard.geometry is None:
        raise ImportError('native geometry module was not found')
    unittest.main()
