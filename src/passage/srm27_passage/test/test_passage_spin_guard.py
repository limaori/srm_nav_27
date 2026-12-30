#!/usr/bin/env python3
# Copyright 2026 SRM
# SPDX-License-Identifier: Apache-2.0

import math
from pathlib import Path
import sys
import time

from geometry_msgs.msg import Point32, PolygonStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from srm27_minco_interfaces.msg import PassageState
from std_msgs.msg import Bool, String
from tf2_ros import TransformBroadcaster

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from passage_spin_guard import PassageSpinGuard  # noqa: E402


def _spin_until(executor, predicate, timeout=1.5):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.02)
        if predicate():
            return True
    return False


def test_spin_guard_gates_on_localization_passage_state_and_occupied_region():
    rclpy.init()
    guard = PassageSpinGuard()
    source = Node("passage_spin_guard_test")
    executor = SingleThreadedExecutor()
    executor.add_node(guard)
    executor.add_node(source)
    try:
        upstream = source.create_publisher(Twist, "rotation_cmd", 1)
        defense = source.create_publisher(Bool, "decision/defense_spin", 1)
        odometry = source.create_publisher(Odometry, "lidar_odometry", 1)
        state_pub = source.create_publisher(PassageState, "passage/state", 1)
        occupied = source.create_publisher(PolygonStamped, "passage/occupied_region", 1)
        localization_state = source.create_publisher(
            String, "backend_node/localization_state",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        tf_pub = TransformBroadcaster(source)

        received = []
        source.create_subscription(
            Twist, "passage/rotation_cmd", lambda msg: received.append(msg.angular.z), 10)

        def publish_spin(wz):
            msg = Twist()
            msg.angular.z = wz
            upstream.publish(msg)

        def publish_pose(x, y):
            tf = TransformStamped()
            tf.header.stamp = source.get_clock().now().to_msg()
            tf.header.frame_id = "map"
            tf.child_frame_id = "base_link"
            tf.transform.translation.x = x
            tf.transform.translation.y = y
            tf.transform.rotation.w = 1.0
            tf_pub.sendTransform(tf)

        # 1. 定位未就绪时抑制自转
        assert _spin_until(executor, lambda: all(p.get_subscription_count() for p in (
            upstream, defense, odometry, state_pub, occupied, localization_state)))
        defense.publish(Bool(data=True))
        publish_spin(8.0)
        assert _spin_until(executor, lambda: guard.upstream and guard.defense_until > time.monotonic())
        assert _spin_until(executor, lambda: len(received) > 0 and received[-1] == 0.0)
        defense.publish(Bool(data=False))

        odom = Odometry()
        odom.header.stamp = source.get_clock().now().to_msg()
        odom.header.frame_id = "odom"
        odometry.publish(odom)
        loc = String()
        loc.data = "status=NORMAL"
        localization_state.publish(loc)

        # 2. 正常开阔区透传上游自转
        received.clear()
        publish_spin(2.5)
        assert _spin_until(executor, lambda: any(math.isclose(v, 2.5, abs_tol=1e-3) for v in received))

        # 3. 预告/穿洞期间由 passage/state 立即抑制上游小陀螺，且不再订阅旧 rotation_override 话题
        assert all("rotation_override" not in sub.topic_name for sub in guard.subscriptions)
        pstate = PassageState()
        pstate.stamp = source.get_clock().now().to_msg()
        pstate.phase = PassageState.PHASE_PREVIEW
        pstate.under_beam = False
        state_pub.publish(pstate)
        received.clear()
        publish_spin(2.5)
        assert _spin_until(executor, lambda: len(received) > 0 and all(v == 0.0 for v in received[-3:]))

        # 4. 离开通道进入 IDLE 且不在梁下后，立刻恢复上游自转
        pstate.stamp = source.get_clock().now().to_msg()
        pstate.phase = PassageState.PHASE_IDLE
        pstate.under_beam = False
        state_pub.publish(pstate)
        received.clear()
        publish_spin(7.0)
        assert _spin_until(executor, lambda: any(math.isclose(v, 7.0, abs_tol=1e-3) for v in received))

        # 失信时必须同时有防御授权与指定自转请求。常规驻守也用 8，不能单独放行。
        localization_state.publish(String(data="status=LOST;pose_trusted=false"))
        assert _spin_until(executor, lambda: guard.backend_state[1] is False and received[-1] == 0.)
        publish_spin(8.)
        assert _spin_until(executor, lambda: guard.upstream[1] == 8.)
        received.clear()
        assert _spin_until(executor, lambda: len(received) >= 2)
        assert not any(received)
        defense.publish(Bool(data=True))
        assert _spin_until(executor, lambda: received[-1] == 8.)
        publish_spin(5.)
        assert _spin_until(executor, lambda: received[-1] == 0.)
        publish_spin(8.)
        defense.publish(Bool(data=True))
        assert _spin_until(executor, lambda: received[-1] == 8.)
        timer = source.create_timer(.03, lambda: publish_spin(8.))
        assert _spin_until(executor, lambda: time.monotonic() > guard.defense_until and received[-1] == 0.)
        assert time.monotonic() - guard.upstream[0] < .1
        lease = source.create_timer(.04, lambda: defense.publish(Bool(data=True)))
        assert _spin_until(executor, lambda: received[-1] == 8.)
        state_pub.publish(PassageState(phase=PassageState.PHASE_PREVIEW))
        assert _spin_until(executor, lambda: received[-1] == 0.)
        state_pub.publish(PassageState())
        assert _spin_until(executor, lambda: received[-1] == 8.)

        # 控制器离线兜底：若车仍处于 occupied_region 梁下，防御也必须禁转。
        publish_pose(2.0, 1.0)
        region = PolygonStamped()
        region.header.stamp = source.get_clock().now().to_msg()
        region.header.frame_id = "map"
        for x, y in ((1.0, 0.5), (3.0, 0.5), (3.0, 1.5), (1.0, 1.5)):
            pt = Point32()
            pt.x = float(x)
            pt.y = float(y)
            region.polygon.points.append(pt)
        occupied.publish(region)
        assert _spin_until(executor, lambda: guard.occupied_region is not None and received[-1] == 0.)
        received.clear()
        assert _spin_until(executor, lambda: len(received) >= 4)
        assert not any(received)
        lease.cancel()
        timer.cancel()
    finally:
        executor.shutdown()
        source.destroy_node()
        guard.destroy_node()
        rclpy.try_shutdown()
