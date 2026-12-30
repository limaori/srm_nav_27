#!/usr/bin/env python3
# Copyright 2026 SRM
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""仿真下位机在 LIO 初始化后独立驱动云台。

为什么需要它
============
LIO 把"雷达 + IMU 所在的那块刚体"当作自己的机体系，而这两者都装在云台上。
所以在 LIO 模式下云台**可以**转 —— 前提是：

  1. 云台系就是 LIO 的机体系：本工程已经是这样（`loam_interface` 的
     `base_frame: gimbal_yaw`，把 LIO 位姿当作云台位姿）；
  2. 车体位姿靠 TF 换算：`sensor_scan_generation` 每帧实时查
     `front_mid360 -> base_link`（这条链会随云台关节变化），再发 `odom -> base_link`；
  3. **LIO 初始化期间云台必须静止**：LIO 初始化要求传感器静止若干秒来估
     gravity/bias，2 rad/s 的自转会让它一开始就发散 —— 实测现象是
     "RViz 里车直接飞出去，Gazebo 里车原地不动"。

本节点负责第 3 条：
  * LIO 还没开始时，持续发 0（把云台锁住，不会自由漂）；
  * 收到足够多的 LIO 里程计、稳定运行 `settle_sec` 并满足 TF 检查后，才允许扫头。
  * 按启动时指定的带符号角速度连续转动，常态洞哨的对地补偿和过洞接管由仿真插件完成。
  * 里程计中断时通常回 0。已完成初始化且 UL 防御心跳有效时，维持原扫头速度。

命令怎么到 Gazebo
=================
`/<ns>/cmd_gimbal_vel` (std_msgs/Float64, rad/s) --ros_gz_bridge--> gz
`<model>/gimbal_cmd_vel` --> `SrmVelocitySystem` --> 云台关节。
对应 SDF 里 `gimbal_driver=external`，速度插件统一执行门控后的关节命令。

与真值里程计模式的关系
======================
真值模式（`--ground-truth`）不需要本节点：云台转速由 SDF 里的 `gimbal_spin_rate`
直接交给 SrmVelocitySystem，起来就匀速转。本节点只在 LIO 模式下启动。
"""

import signal
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64


class GimbalSpinGate(Node):
    """等 LIO 稳定之后再让云台转。"""

    def __init__(self):
        super().__init__("gimbal_spin_gate")

        self.declare_parameter("spin_rate", -2.6179938779914944)  # 大 yaw 顺时针 150°/s
        self.declare_parameter("odometry_topic", "lidar_odometry")
        self.declare_parameter("command_topic", "cmd_gimbal_vel")
        self.declare_parameter("settle_sec", 2.0)
        self.declare_parameter("min_messages", 10)
        self.declare_parameter("odom_timeout", 1.0)
        self.declare_parameter("publish_hz", 10.0)
        self.declare_parameter("require_map_to_odom", False)
        self.tf_buffer = None
        if self.get_parameter("require_map_to_odom").value:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)

        self.spin_rate = float(self.get_parameter("spin_rate").value)
        odom_topic = str(self.get_parameter("odometry_topic").value)
        command_topic = str(self.get_parameter("command_topic").value)
        self.settle_sec = float(self.get_parameter("settle_sec").value)
        self.min_messages = int(self.get_parameter("min_messages").value)
        self.odom_timeout = float(self.get_parameter("odom_timeout").value)
        publish_hz = float(self.get_parameter("publish_hz").value)
        if not (publish_hz > 0.0):
            publish_hz = 10.0

        self.messages = 0
        self.first_stamp = None
        self.last_recv = None
        self.spinning = False
        self.defense_until = 0.
        self.scan_initialized = False
        self.last_tick = None
        self.create_subscription(Bool, "decision/defense_spin", self._on_defense, 1)
        self.publisher = self.create_publisher(Float64, command_topic, 10)
        self.subscription = self.create_subscription(
            Odometry, odom_topic, self._on_odometry, qos_profile_sensor_data
        )
        self.timer = self.create_timer(1.0 / publish_hz, self._on_timer)

        self.get_logger().info(
            f"仿真云台门控等待 {odom_topic} 至少 {self.min_messages} 帧"
            f"且稳定 {self.settle_sec:.1f} s，随后通过 {command_topic} 匀速扫头（{self.spin_rate:.3f} rad/s）"
        )

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_defense(self, msg):
        self.defense_until = time.monotonic() + .20 if msg.data else 0.

    def _on_odometry(self, msg: Odometry):
        del msg
        now = self._now()
        if self.last_recv is None or not 0.0 <= now - self.last_recv <= self.odom_timeout:
            self.messages = 0
            self.first_stamp = now
        self.messages += 1
        self.last_recv = now

    def _should_spin(self):
        now = self._now()
        if self.last_recv is None or not 0.0 <= now - self.last_recv <= self.odom_timeout:
            self.messages = 0
            self.first_stamp = None
            self.last_recv = None
            return False
        if (self.messages < self.min_messages or self.first_stamp is None
                or now - self.first_stamp < self.settle_sec):
            return False
        return self.tf_buffer is None or self.tf_buffer.can_transform("map", "odom", Time())

    def _publish(self, rate):
        msg = Float64()
        msg.data = float(rate)
        self.publisher.publish(msg)

    def _on_timer(self):
        now = self._now()
        if self.last_tick is not None and now < self.last_tick:
            self.scan_initialized = False
            self.defense_until = 0.
        self.last_tick = now
        ready = self._should_spin()
        self.scan_initialized = ready or (self.scan_initialized and time.monotonic() < self.defense_until)
        want = self.scan_initialized and self.spin_rate != 0.0
        if want != self.spinning:
            self.spinning = want
            if want:
                self.get_logger().info(
                    f"LIO 已稳定（{self.messages} 帧里程计），云台开始以 "
                    f"{self.spin_rate:.3f} rad/s 匀速旋转"
                )
            else:
                self.get_logger().warn("定位尚未就绪或里程计中断，暂停扫头")
        self._publish(self.spin_rate if self.spinning else 0.0)


def main(args=None):
    # ROS 上下文保持有效，直到退出路径发出最后一条归零命令。
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = GimbalSpinGate()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # 退出前显式归零，插件仍有命令超时清零兜底。
        try:
            node._publish(0.0)
        except Exception:  # noqa: BLE001 - 退出路径上尽力而为
            pass
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
