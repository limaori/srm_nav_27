#!/usr/bin/env python3
# Copyright 2026 SRM
# SPDX-License-Identifier: Apache-2.0

"""在导航、窄段脱困和决策自转之间仲裁底盘航向。"""

import math
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PolygonStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


class PassageRotation(Node):
    def __init__(self):
        super().__init__("passage_rotation")
        upstream = self.declare_parameter("upstream_topic", "rotation_cmd").value
        self.require_map_to_odom = self.declare_parameter("require_map_to_odom", False).value
        self.output = self.create_publisher(Twist, "passage/rotation_cmd", 1)
        self.upstream = None
        self.override = None
        self.follow_goal = None
        self.occupied_region = None
        self.recovering = False
        self.odometry_ready = False
        self.backend_state = None
        self.pose_buffer = Buffer(node=self)
        self.pose_listener = TransformListener(self.pose_buffer, self)
        self.create_subscription(Odometry, "lidar_odometry", self.on_odometry, 1)
        self.create_subscription(Twist, upstream, self.on_upstream, 1)
        self.create_subscription(TwistStamped, "passage/rotation_override", self.on_override, 1)
        self.create_subscription(PolygonStamped, "passage/occupied_region", self.on_occupied, 1)
        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            String, "backend_node/localization_state", self.on_localization_state, status_qos)
        self.create_subscription(
            GoalStatusArray, "follow_path/_action/status", self.on_follow_path, status_qos)
        self.create_subscription(GoalStatusArray, "backup/_action/status", self.on_backup, status_qos)
        self.create_timer(0.04, self.publish_selected, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_odometry(self, msg):
        # 首次 LIO 定位前自转会让地图锚点朝向偏离出生朝向。
        if msg.header.frame_id and (msg.header.stamp.sec or msg.header.stamp.nanosec):
            self.odometry_ready = True

    def on_localization_state(self, msg):
        fields = dict(field.split("=", 1) for field in msg.data.split(";") if "=" in field)
        self.backend_state = (time.monotonic(), fields.get("status") == "NORMAL")
        self.publish_selected()

    def on_follow_path(self, msg):
        executing = (status.goal_info for status in msg.status_list
                     if status.status == GoalStatus.STATUS_EXECUTING)
        newest = max(executing, key=lambda goal: Time.from_msg(goal.stamp).nanoseconds, default=None)
        if newest != self.follow_goal:
            self.follow_goal = newest
            self.override = None
            self.publish_selected()

    def on_backup(self, msg):
        self.recovering = any(s.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                                           GoalStatus.STATUS_CANCELING) for s in msg.status_list)
        if self.recovering:
            self.override = None
            self.publish_selected()

    def on_upstream(self, msg):
        self.upstream = (time.monotonic(), msg.angular.z) if math.isfinite(msg.angular.z) else None
        self.publish_selected()

    def on_override(self, msg):
        if self.recovering or self.follow_goal is None:
            return
        stamp = Time.from_msg(msg.header.stamp)
        if stamp < Time.from_msg(self.follow_goal.stamp):
            return
        if msg.header.frame_id and math.isfinite(msg.twist.angular.z):
            self.override = (time.monotonic(), stamp, msg.twist.angular.z)
        else:
            self.override = None
        self.publish_selected()

    def on_occupied(self, msg):
        points = msg.polygon.points
        age = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e9
        if msg.header.frame_id and len(points) == 4 and -0.05 <= age <= 0.25:
            origin, along, _, across = points
            dx, dy = along.x - origin.x, along.y - origin.y
            length = math.hypot(dx, dy)
            if not math.isfinite(length) or length <= 1e-6:
                return
            nx, ny = dx / length, dy / length
            width = nx * (across.y - origin.y) - ny * (across.x - origin.x)
            if not all(map(math.isfinite, (width, origin.x, origin.y))) or width <= 0:
                return
            self.occupied_region = (
                msg.header.frame_id, origin.x, origin.y, nx, ny, length, width)

    def occupied_rotation(self):
        if self.occupied_region is None:
            return None
        frame, x0, y0, nx, ny, length, width = self.occupied_region
        try:
            pose = self.pose_buffer.lookup_transform(frame, "base_link", Time())
        except TransformException:
            return 0.0
        age = (self.get_clock().now() - Time.from_msg(pose.header.stamp)).nanoseconds / 1e9
        if age < -0.05 or age > 0.25:
            return 0.0
        p = pose.transform.translation
        dx, dy = p.x - x0, p.y - y0
        along, lateral = nx * dx + ny * dy, -ny * dx + nx * dy
        if not (0 <= along <= length and 0 <= lateral <= width):
            self.occupied_region = None
            return None
        # 车身未离开窄段时，取消或 BackUp 只改变平移的控制者。
        q = pose.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        error = math.remainder(yaw - math.atan2(ny, nx), math.pi)
        # 控制器不在线时只修正小幅偏航。大角度需要重新验证旋转扫掠体。
        return -3.0 * error if abs(error) <= 0.12 else 0.0

    def publish_selected(self):
        now = time.monotonic()
        command = Twist()
        # 后端失去可信位姿时，不能因为估计位置跳出通道区域而放行小陀螺。
        if self.backend_state is not None:
            receipt, trusted = self.backend_state
            if not trusted or now - receipt > 0.35:
                self.output.publish(command)
                return
        # 先验配准完成前，底盘和云台都保持静止。
        if not self.odometry_ready or (
                self.require_map_to_odom and not self.pose_buffer.can_transform("map", "odom", Time())):
            self.output.publish(command)
            return
        if self.follow_goal is not None and not self.recovering and self.override is not None:
            receipt, stamp, wz = self.override
            age = (self.get_clock().now() - stamp).nanoseconds / 1e9
            if now - receipt <= 0.25 and -0.05 <= age <= 0.25:
                command.angular.z = wz
                self.output.publish(command)
                return
        occupied = self.occupied_rotation()
        if occupied is not None:
            command.angular.z = occupied
        elif self.upstream is not None and now - self.upstream[0] <= 0.25:
            command.angular.z = self.upstream[1]
        self.output.publish(command)


def main():
    rclpy.init()
    node = PassageRotation()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except rclpy_implementation.RCLError:
        # 关停信号可能先于等待集更新，只有仍在运行时才上报错误。
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
