# Copyright 2026 SRM
# SPDX-License-Identifier: Apache-2.0

import math
import time
import unittest

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import Point32, PolygonStamped, TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from passage_rotation import PassageRotation


class TestPassageRotation(unittest.TestCase):
    def test_action_lifecycle_and_rotation_arbitration(self):
        rclpy.init(args=["--ros-args", "-r", "__ns:=/passage_test", "-p", "require_map_to_odom:=true"])
        source = rclpy.create_node("source")
        rotation = PassageRotation()
        executor = SingleThreadedExecutor()
        executor.add_node(source)
        executor.add_node(rotation)
        self.addCleanup(rclpy.try_shutdown)
        self.addCleanup(source.destroy_node)
        self.addCleanup(rotation.destroy_node)
        self.addCleanup(executor.shutdown)
        incoming = source.create_publisher(Twist, "rotation_cmd", 1)
        lease = source.create_publisher(TwistStamped, "passage/rotation_override", 1)
        odometry = source.create_publisher(Odometry, "lidar_odometry", 1)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        follow = source.create_publisher(GoalStatusArray, "follow_path/_action/status", qos)
        backup = source.create_publisher(GoalStatusArray, "backup/_action/status", qos)
        localization = source.create_publisher(String, "backend_node/localization_state", qos)
        occupancy = source.create_publisher(PolygonStamped, "passage/occupied_region", 1)
        tf = TransformBroadcaster(source)
        selected = []
        source.create_subscription(Twist, "passage/rotation_cmd",
                                   lambda msg: selected.append(msg.angular.z), 10)
        original = Twist()
        original.angular.z = 6.0

        def wait(predicate, last=2.0):
            cutoff = time.monotonic() + last
            while not predicate() and time.monotonic() < cutoff:
                executor.spin_once(timeout_sec=0.01)
            self.assertTrue(predicate())

        def status(publisher, state, number):
            msg = GoalStatus()
            msg.status = state
            msg.goal_info.goal_id.uuid = [number] * 16
            msg.goal_info.stamp = source.get_clock().now().to_msg()
            publisher.publish(GoalStatusArray(status_list=[msg]))

        def override(active=True):
            msg = TwistStamped()
            msg.header.stamp = source.get_clock().now().to_msg()
            msg.header.frame_id = "base_link" if active else ""
            msg.twist.angular.z = -0.4
            lease.publish(msg)

        wait(lambda: all(p.get_subscription_count() for p in (incoming, lease, follow, backup, odometry)))
        incoming.publish(original)
        wait(lambda: selected and rotation.upstream is not None)
        self.assertEqual(selected[-1], 0.0)
        odom = Odometry()
        odom.header.frame_id = "odom"
        odom.header.stamp = source.get_clock().now().to_msg()
        odometry.publish(odom)
        wait(lambda: rotation.odometry_ready)
        incoming.publish(original)
        checkpoint = len(selected)
        wait(lambda: len(selected) > checkpoint)
        self.assertEqual(selected[-1], 0.0)
        map_transform = TransformStamped()
        map_transform.header.frame_id = "map"
        map_transform.child_frame_id = "odom"
        map_transform.header.stamp = source.get_clock().now().to_msg()
        map_transform.transform.rotation.w = 1.0
        tf.sendTransform(map_transform)
        incoming.publish(original)
        wait(lambda: selected[-1] == 6.0)
        status(follow, GoalStatus.STATUS_EXECUTING, 1)
        wait(lambda: rotation.follow_goal is not None)
        override()
        wait(lambda: selected[-1] == -0.4)
        incoming.publish(original)
        override(active=False)
        wait(lambda: selected[-1] == 6.0)
        override()
        wait(lambda: selected[-1] == -0.4)
        status(follow, GoalStatus.STATUS_EXECUTING, 2)
        wait(lambda: selected[-1] == 6.0 and rotation.follow_goal.goal_id.uuid[0] == 2)
        override()
        wait(lambda: selected[-1] == -0.4)
        status(follow, GoalStatus.STATUS_CANCELING, 2)
        wait(lambda: selected[-1] == 6.0 and rotation.follow_goal is None)
        status(backup, GoalStatus.STATUS_EXECUTING, 3)
        status(follow, GoalStatus.STATUS_EXECUTING, 4)
        wait(lambda: rotation.recovering and rotation.follow_goal is not None)
        checkpoint = len(selected)
        incoming.publish(original)
        override()
        wait(lambda: selected[-1] == 0.0)
        self.assertNotIn(-0.4, selected[checkpoint:])
        status(backup, GoalStatus.STATUS_SUCCEEDED, 3)
        wait(lambda: not rotation.recovering)
        override()
        wait(lambda: selected[-1] == -0.4)
        wait(lambda: selected[-1] == 0.0)

        def pose(x, yaw, y=0.0):
            msg = TransformStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = source.get_clock().now().to_msg()
            msg.child_frame_id = "base_link"
            msg.transform.translation.x = x
            msg.transform.translation.y = y
            msg.transform.rotation.z = math.sin(yaw / 2)
            msg.transform.rotation.w = math.cos(yaw / 2)
            tf.sendTransform(msg)

        wait(lambda: occupancy.get_subscription_count() > 0)
        region = PolygonStamped()
        region.header.frame_id = "map"
        region.header.stamp = source.get_clock().now().to_msg()
        region.polygon.points = [Point32(x=float(x), y=float(y))
                                 for x, y in [(0, -1), (1, -1), (1, 1), (0, 1)]]
        pose(0.5, 0.1)
        occupancy.publish(region)
        status(backup, GoalStatus.STATUS_EXECUTING, 5)
        status(follow, GoalStatus.STATUS_CANCELING, 4)
        wait(lambda: rotation.recovering and rotation.follow_goal is None)
        incoming.publish(original)
        pose(0.5, 0.1)
        wait(lambda: abs(selected[-1] + 0.3) < 1e-6)
        incoming.publish(original)
        pose(-0.05, 0.1)
        wait(lambda: selected[-1] == 6.0)


        # 将长窄占用区转为 45 度，位于 AABB 内的旁路位置不应被锁住。
        angle = math.pi / 4
        c, s = math.cos(angle), math.sin(angle)
        region.header.stamp = source.get_clock().now().to_msg()
        region.polygon.points = [
            Point32(x=c * x - s * y, y=s * x + c * y)
            for x, y in [(0, -0.25), (2, -0.25), (2, 0.25), (0, 0.25)]
        ]
        pose(c, angle + 0.05, s)
        occupancy.publish(region)
        wait(lambda: abs(selected[-1] + 0.15) < 1e-6)
        incoming.publish(original)
        pose(c - 0.40, angle + 0.05, s + 0.40)
        wait(lambda: selected[-1] == 6.0)
        wait(lambda: localization.get_subscription_count() > 0)
        localization.publish(String(data="status=SUSPECT;pose_trusted=false"))
        wait(lambda: selected[-1] == 0.0)
        incoming.publish(original)
        localization.publish(String(data="status=NORMAL;pose_trusted=true"))
        wait(lambda: selected[-1] == 6.0)


if __name__ == "__main__":
    unittest.main()
