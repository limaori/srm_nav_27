#!/usr/bin/env python3
# Copyright 2026 SRM
# SPDX-License-Identifier: Apache-2.0

"""轻量自转安全门控：在定位就绪前、过洞期间及梁下硬保护区内抑制小陀螺自转。

上位机不再计算或转发过洞 wz，底盘航向闭环与云台压低完全由下位机
（实车 STM32 / 仿真 SrmVelocitySystem）通过 passage/heading_request 执行。
"""

import math
import time

from geometry_msgs.msg import PolygonStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from srm27_minco_interfaces.msg import PassageState
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener


class PassageSpinGuard(Node):
    def __init__(self):
        super().__init__("passage_spin_guard")
        upstream = self.declare_parameter("upstream_topic", "rotation_cmd").value
        self.require_map_to_odom = self.declare_parameter("require_map_to_odom", False).value
        self.output = self.create_publisher(Twist, "passage/rotation_cmd", 1)
        self.upstream = None
        self.passage_state = None
        self.occupied_region = None
        self.odometry_ready = False
        self.backend_state = None
        self.defense_until = 0.0
        self.pose_buffer = Buffer(node=self)
        self.pose_listener = TransformListener(self.pose_buffer, self)
        self.create_subscription(Odometry, "lidar_odometry", self.on_odometry, 1)
        self.create_subscription(Twist, upstream, self.on_upstream, 1)
        self.create_subscription(Bool, "decision/defense_spin", self.on_defense, 1)
        self.create_subscription(PassageState, "passage/state", self.on_passage_state, 1)
        self.create_subscription(PolygonStamped, "passage/occupied_region", self.on_occupied, 1)
        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            String, "backend_node/localization_state", self.on_localization_state, status_qos)
        self.create_timer(0.04, self.publish_selected, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_odometry(self, msg):
        # 首次 LIO 定位前自转会让地图锚点朝向偏离出生朝向。
        if msg.header.frame_id and (msg.header.stamp.sec or msg.header.stamp.nanosec):
            self.odometry_ready = True

    def on_localization_state(self, msg):
        fields = dict(field.split("=", 1) for field in msg.data.split(";") if "=" in field)
        self.backend_state = (time.monotonic(), fields.get("status") == "NORMAL")
        self.publish_selected()

    def on_upstream(self, msg):
        self.upstream = (time.monotonic(), msg.angular.z) if math.isfinite(msg.angular.z) else None
        self.publish_selected()

    def on_defense(self, msg):
        self.defense_until = time.monotonic() + 0.20 if msg.data else 0.0
        self.publish_selected()

    def on_passage_state(self, msg):
        inhibit = (msg.phase != PassageState.PHASE_IDLE or msg.under_beam or
                   msg.committed or msg.lower_gimbal_requested)
        self.passage_state = (time.monotonic(), inhibit)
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

    def inside_occupied_region(self):
        if self.occupied_region is None:
            return False
        frame, x0, y0, nx, ny, length, width = self.occupied_region
        try:
            pose = self.pose_buffer.lookup_transform(frame, "base_link", Time())
        except TransformException:
            return True
        age = (self.get_clock().now() - Time.from_msg(pose.header.stamp)).nanoseconds / 1e9
        if age < -0.05 or age > 0.25:
            return True
        p = pose.transform.translation
        dx, dy = p.x - x0, p.y - y0
        along, lateral = nx * dx + ny * dy, -ny * dx + nx * dy
        if not (0 <= along <= length and 0 <= lateral <= width):
            self.occupied_region = None
            return False
        return True

    def publish_selected(self):
        now = time.monotonic()
        command = Twist()
        # 只有决策明确授权的防御转速可在失信时通过。梁下、过洞及首次初始化仍优先。
        defense = (now < self.defense_until and self.upstream is not None and
                   self.upstream[1] == 8.0)
        if self.backend_state is not None and not defense:
            receipt, trusted = self.backend_state
            if not trusted or now - receipt > 0.35:
                self.output.publish(command)
                return
        # 先验配准完成前，底盘保持静止。
        if not self.odometry_ready or (
                self.require_map_to_odom and not self.pose_buffer.can_transform("map", "odom", Time())):
            self.output.publish(command)
            return
        # 过洞预告/对齐/穿行/退洞期间或车体仍处于梁下占用区时，禁止上游小陀螺抢权。
        if self.passage_state is not None:
            receipt, inhibit = self.passage_state
            if inhibit and (defense or now - receipt <= 0.35):
                self.output.publish(command)
                return
        if self.inside_occupied_region():
            self.output.publish(command)
            return
        if self.upstream is not None and now - self.upstream[0] <= 0.25:
            command.angular.z = self.upstream[1]
        self.output.publish(command)


def main():
    rclpy.init()
    node = PassageSpinGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except rclpy_implementation.RCLError:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
