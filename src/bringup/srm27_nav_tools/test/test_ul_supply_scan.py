#!/usr/bin/env python3
# Copyright 2026 SRM. Licensed under the Apache License, Version 2.0.
"""Exercise the simulated supply scan without a ROS graph or a running clock."""
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from gimbal_spin_gate import GimbalSpinGate
from nav_msgs.msg import Odometry
from srm_gimbal_command import GimbalYawCommand


class SupplyScanTests(unittest.TestCase):
    def setUp(self):
        self.now = 5.
        self.gate = GimbalSpinGate.__new__(GimbalSpinGate)
        gate = self.gate
        gate._now = lambda: self.now
        gate.get_logger = Mock()
        gate._publish = Mock()
        gate.spinning = True
        gate.spin_rate = 0.
        gate.decision = GimbalYawCommand()
        gate.joint_yaw, gate.joint_feedback_at = 0., self.now
        gate.supply_scan_stamp = gate.bypass_heading = gate.tf_buffer = None
        gate.messages, gate.min_messages = 100, 10
        gate.first_stamp, gate.settle_sec = 0., 2.
        gate.last_recv, gate.odom_timeout = self.now, 1.

    def status(self, **overrides):
        state = dict(tree='rmul_2027', route='passage', spin_mode='SUPPLY_HOLD',
                     motion_permit=True, rfid_supply=True, passage_phase=0,
                     passage_committed=False, passage_under_beam=False)
        self.gate._on_ul_status(SimpleNamespace(data=json.dumps({**state, **overrides})))

    def check_rate(self, expected):
        self.gate._on_timer()
        self.gate._publish.assert_called_with(expected)

    def test_scan_only_during_a_fresh_stationary_hold(self):
        self.check_rate(0.)
        self.status()
        self.check_rate(1.15)
        self.now += .25
        self.check_rate(0.)
        self.status()
        self.now -= .1
        self.check_rate(0.)

    def test_each_gate_revokes_immediately(self):
        for field, value in dict(tree='rmuc_2027', route='bypass', spin_mode='MOVING_SLOW',
                                 motion_permit=False, rfid_supply=False, passage_phase=1,
                                 passage_committed=True, passage_under_beam=True).items():
            with self.subTest(field=field):
                self.status()
                self.check_rate(1.15)
                self.status(**{field: value})
                self.check_rate(0.)
        for data in ('{', 'null', '{}'):
            self.status()
            self.gate._on_ul_status(SimpleNamespace(data=data))
            self.check_rate(0.)

    def test_odometry_and_tf_interlocks(self):
        self.status()
        self.gate.last_recv = 1.
        self.check_rate(0.)
        self.gate.last_recv = self.now
        self.gate.tf_buffer = Mock()
        self.gate.tf_buffer.can_transform.return_value = False
        self.check_rate(0.)

    def test_explicit_command_including_stop_takes_priority(self):
        self.status()
        for speed in (-.5, 0.):
            self.gate.decision.update(self.now, 2, 0., speed, -1., 1.)
            self.check_rate(speed)

    def test_bypass_view_uses_fresh_gimbal_pose_in_odom(self):
        msg = Odometry()
        msg.header.frame_id, msg.child_frame_id = 'odom', 'gimbal_yaw'
        msg.header.stamp.sec = 5
        q = msg.pose.pose.orientation
        q.w = 1.
        self.gate._on_ul_pose(msg)
        self.check_rate(-1.9)
        self.now += .25
        self.check_rate(0.)
        self.now = 5.
        q.z, q.w = math.sin(math.radians(89.)), math.cos(math.radians(89.))
        self.gate._on_ul_pose(msg)
        self.gate._on_timer()
        self.assertAlmostEqual(self.gate._publish.call_args.args[0], 2. * math.radians(44.))
        msg.child_frame_id = 'base_link'
        self.gate._on_ul_pose(msg)
        self.check_rate(0.)
        msg.child_frame_id = 'gimbal_yaw'
        q.z = math.nan
        self.gate._on_ul_pose(msg)
        self.check_rate(0.)
        q.z, q.w = 0., 1.
        self.gate._on_ul_pose(msg)
        self.gate.decision.update(self.now, 2, 0., 0., -1., 1.)
        self.check_rate(0.)

    def test_bypass_view_interpolates_and_wraps_at_central_bend(self):
        msg = Odometry()
        msg.header.frame_id, msg.child_frame_id = 'odom', 'gimbal_yaw'
        msg.header.stamp.sec = 5
        q = msg.pose.pose.orientation
        # Represent -180 degrees as +180. The target crosses the wrap boundary.
        q.z, q.w = 1., 0.
        for x, degrees in ((0., 42.), (1.825, -.5), (2.65, -43.), (5., -43.)):
            with self.subTest(x=x):
                msg.pose.pose.position.x = x
                self.gate._on_ul_pose(msg)
                self.gate._on_timer()
                self.assertAlmostEqual(self.gate._publish.call_args.args[0], 2. * math.radians(degrees))
        msg.pose.pose.position.x = math.inf
        self.gate._on_ul_pose(msg)
        self.check_rate(0.)


if __name__ == '__main__':
    unittest.main()
