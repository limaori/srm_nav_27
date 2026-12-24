#!/usr/bin/env python3
# Copyright 2026 SRM. Licensed under the Apache License, Version 2.0.
"""Decision yaw conversion without starting ROS nodes."""

import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from srm_gimbal_command import GimbalYawCommand


class GimbalCommandTests(unittest.TestCase):
    def setUp(self):
        self.command = GimbalYawCommand()

    def test_no_request_preserves_configured_spin(self):
        self.assertIsNone(self.command.rate(1., None, None))

    def test_velocity_conversion_and_limits(self):
        self.assertTrue(self.command.update(1., 2, 0., 1.5, -1.57, 1.57))
        self.assertEqual(self.command.rate(1.1, 0., 1.), 1.5)
        self.assertEqual(self.command.rate(1.1, 4.70, 1.), 1.5)
        self.assertEqual(self.command.rate(1.1, 1.6, 1.), 0.)
        self.assertTrue(self.command.update(1., 2, 0., -1.5, -1.57, 1.57))
        self.assertEqual(self.command.rate(1.1, -1.6, 1.), 0.)
        self.assertEqual(self.command.rate(1.1, 1.6, 1.), -1.5)

    def test_absolute_angle_uses_shortest_path_and_rate_limit(self):
        self.command.update(1., 1, -1.57, 0., 0., 0.)
        self.assertEqual(self.command.rate(1.1, 0., 1.), -2.)
        self.assertEqual(self.command.rate(1.1, -1.57, 1.), 0.)
        self.command.update(1., 1, -math.pi + .1, 0., 0., 0.)
        self.assertAlmostEqual(self.command.rate(1.1, math.pi - .1, 1.), .4)

    def test_stale_command_feedback_and_clock_jump_stop(self):
        self.command.update(1., 2, 0., 1.5, -2., 2.)
        self.assertEqual(self.command.rate(1.4, 0., 1.4), 0.)
        self.assertEqual(self.command.rate(1.1, 0., .7), 0.)
        self.assertEqual(self.command.rate(.9, 0., .9), 0.)
        self.assertEqual(self.command.rate(1.1, None, None), 0.)
        self.assertEqual(self.command.rate(1.1, math.nan, 1.), 0.)

    def test_invalid_command_revokes_previous_command(self):
        self.command.update(1., 2, 0., 1., -2., 2.)
        for mode, target, rate, lower, upper in [
                (0, 0., 1., -2., 2.), (1, math.nan, 0., 0., 0.),
                (2, 0., math.inf, -2., 2.), (2, 0., 1., 0., 0.)]:
            self.assertFalse(self.command.update(1., mode, target, rate, lower, upper))
            self.assertEqual(self.command.rate(1.1, 0., 1.), 0.)

    def test_stop_message_needs_no_feedback_or_bounds(self):
        self.assertTrue(self.command.update(1., 2, 0., 0., 0., 0.))
        self.assertEqual(self.command.rate(1.1, None, None), 0.)


if __name__ == '__main__':
    unittest.main()
