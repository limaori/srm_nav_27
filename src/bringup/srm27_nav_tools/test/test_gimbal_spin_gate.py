#!/usr/bin/env python3
# Copyright 2026 SRM. Licensed under the Apache License, Version 2.0.
"""Simulated lower controller, without a running ROS graph."""
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from gimbal_spin_gate import GimbalSpinGate


class GimbalSpinGateTests(unittest.TestCase):
    def setUp(self):
        self.now = 5.
        self.gate = GimbalSpinGate.__new__(GimbalSpinGate)
        gate = self.gate
        gate._now = lambda: self.now
        gate.get_logger = Mock()
        gate._publish = Mock()
        gate.spinning = True
        gate.scan_initialized, gate.defense_until, gate.last_tick = False, 0., None
        gate.spin_rate = -1.
        gate.tf_buffer = None
        gate.messages, gate.min_messages = 100, 10
        gate.first_stamp, gate.settle_sec = 0., 2.
        gate.last_recv, gate.odom_timeout = self.now, 1.

    def check_rate(self, expected):
        self.gate._on_timer()
        self.gate._publish.assert_called_with(expected)

    def test_independent_scan_and_disable(self):
        for rate in (-1., 1.5, 0.):
            self.gate.spin_rate = rate
            self.check_rate(rate)

    def test_full_yaw_keeps_direction_across_multiple_revolutions(self):
        self.gate.spin_rate = -math.radians(150)
        for _ in range(72):
            self.now += .1
            self.gate._on_odometry(None)
            self.check_rate(-math.radians(150))
        angle = sum(call.args[0] * .1 for call in self.gate._publish.call_args_list)
        self.assertAlmostEqual(angle, -3 * math.tau)

    def test_tf_required(self):
        self.gate.tf_buffer = Mock()
        for ok in (False, True, False):
            self.gate.tf_buffer.can_transform.return_value = ok
            self.check_rate(-1. if ok else 0.)

    def test_timeout_and_clock_reset_require_reinitialization(self):
        for jump in (1.01, -.1):
            self.check_rate(-1.)
            self.now += jump
            self.check_rate(0.)
            self.gate._on_odometry(None)
            self.assertEqual(self.gate.messages, 1)
            for _ in range(10):
                self.now += .15
                self.gate._on_odometry(None)
            self.check_rate(0.)
            self.now += .6
            self.gate._on_odometry(None)
            self.check_rate(-1.)

    def test_message_count(self):
        self.gate.messages = self.gate.min_messages - 1
        self.check_rate(0.)
        self.gate._on_odometry(None)
        self.check_rate(-1.)

    def test_defense_only_preserves_an_initialized_scan(self):
        gate = self.gate
        gate._on_defense(Mock(data=True))
        gate.messages = 0
        self.check_rate(0.)
        gate.messages = 100
        self.check_rate(-1.)
        self.now += 1.1
        self.check_rate(-1.)
        gate.spin_rate = 0.
        self.check_rate(0.)
        gate.spin_rate = -1.
        gate.defense_until = 0.
        self.check_rate(0.)
        gate._on_defense(Mock(data=True))
        self.check_rate(0.)

    def test_defense_cannot_bypass_clock_reset(self):
        self.check_rate(-1.)
        self.gate._on_defense(Mock(data=True))
        self.now -= .1
        self.check_rate(0.)


if __name__ == '__main__':
    unittest.main()
