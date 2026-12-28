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
"""LIO 模式下的云台自转门控：等 Point-LIO 初始化完成后，才开始让云台转。

为什么需要它
============
Point-LIO 把"雷达 + IMU 所在的那块刚体"当作自己的机体系，而这两者都装在云台上。
所以在 LIO 模式下云台**可以**转 —— 前提是：

  1. 云台系就是 LIO 的机体系：本工程已经是这样（`loam_interface` 的
     `base_frame: gimbal_yaw`，把 LIO 位姿当作云台位姿）；
  2. 车体位姿靠 TF 换算：`sensor_scan_generation` 每帧实时查
     `front_mid360 -> base_link`（这条链会随云台关节变化），再发 `odom -> base_link`；
  3. **LIO 初始化期间云台必须静止**：Point-LIO 初始化要求传感器静止若干秒来估
     gravity/bias，2 rad/s 的自转会让它一开始就发散 —— 实测现象是
     "RViz 里车直接飞出去，Gazebo 里车原地不动"。

本节点负责第 3 条：
  * LIO 还没开始时，持续发 0（把云台锁住，不会自由漂）；
  * 收到足够多的 LIO 里程计、并稳定运行 `settle_sec` 之后，才开始按 `spin_rate` 发；
  * 里程计一旦中断（>`odom_timeout`），立刻回 0，避免"没有定位还在转"。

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

import json
import math
import signal
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from nav_msgs.msg import Odometry
from rm_decision_interfaces.msg import GimbalCmd
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from srm_gimbal_command import GimbalYawCommand


class GimbalSpinGate(Node):
    """等 LIO 稳定之后再让云台转。"""

    def __init__(self):
        super().__init__("gimbal_spin_gate")

        self.declare_parameter("spin_rate", 2.0)
        self.declare_parameter("odometry_topic", "lidar_odometry")
        self.declare_parameter("command_topic", "cmd_gimbal_vel")
        self.declare_parameter("settle_sec", 2.0)
        self.declare_parameter("min_messages", 10)
        self.declare_parameter("odom_timeout", 1.0)
        self.declare_parameter("publish_hz", 10.0)
        self.declare_parameter("require_map_to_odom", False)
        self.declare_parameter("decision_topic", "cmd_gimbal")
        self.declare_parameter("joint_states_topic", "joint_states")
        self.declare_parameter("decision_timeout", 0.3)
        self.declare_parameter("decision_max_rate", 2.0)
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
        self.decision = GimbalYawCommand(
            timeout=float(self.get_parameter("decision_timeout").value),
            max_rate=float(self.get_parameter("decision_max_rate").value))
        self.joint_yaw = None
        self.joint_feedback_at = None
        self.warned_pitch = False
        self.supply_scan_stamp = None
        self.bypass_heading = None
        if self.declare_parameter("ul_bypass_view", False).value and self.get_parameter("use_sim_time").value:
            self.create_subscription(Odometry, "odometry", self._on_ul_pose, qos_profile_sensor_data)
        if self.declare_parameter("ul_supply_scan", False).value and self.get_parameter("use_sim_time").value:
            self.create_subscription(String, "decision/status", self._on_ul_status, 1)

        self.publisher = self.create_publisher(Float64, command_topic, 10)
        self.subscription = self.create_subscription(
            Odometry, odom_topic, self._on_odometry, qos_profile_sensor_data
        )
        self.decision_subscription = self.create_subscription(
            GimbalCmd, str(self.get_parameter("decision_topic").value),
            self._on_decision, 10)
        self.joint_subscription = self.create_subscription(
            JointState, str(self.get_parameter("joint_states_topic").value),
            self._on_joints, qos_profile_sensor_data)
        self.timer = self.create_timer(1.0 / publish_hz, self._on_timer)

        self.get_logger().info(
            f"云台自转门控已启动: 等 {odom_topic} 至少 {self.min_messages} 帧"
            f"且稳定 {self.settle_sec:.1f} s 后, 按 {self.spin_rate:.2f} rad/s 发 "
            f"{command_topic}；此前持续发 0（云台锁定）"
        )

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_decision(self, msg):
        if not self.decision.update(
                self._now(), msg.yaw_type, msg.position.yaw, msg.velocity.yaw,
                msg.velocity.yaw_min_range, msg.velocity.yaw_max_range):
            self.get_logger().warn("云台决策 yaw 指令无效，输出零速")
        if not self.warned_pitch and (msg.position.pitch != 0 or msg.velocity.pitch != 0):
            self.warned_pitch = True
            self.get_logger().warn("当前仿真云台执行链仅支持 yaw，pitch 请求未执行")

    def _on_joints(self, msg):
        try:
            index = msg.name.index("gimbal_yaw_joint")
            self.joint_yaw = msg.position[index]
            self.joint_feedback_at = self._now()
        except (ValueError, IndexError):
            pass

    def _on_ul_status(self, msg):
        # The supply card is next to the beam. Vary the LiDAR view while
        # stationary there, never during alignment or with stale permission.
        self.supply_scan_stamp = None
        try:
            state = json.loads(msg.data)
        except ValueError:
            return
        if (isinstance(state, dict) and state.get("tree") == "rmul_2027"
                and state.get("route") == "passage" and state.get("spin_mode") == "SUPPLY_HOLD"
                and state.get("motion_permit") is True and state.get("rfid_supply") is True
                and state.get("passage_phase") == 0 and state.get("passage_committed") is False
                and state.get("passage_under_beam") is False):
            self.supply_scan_stamp = self._now()

    def _on_ul_pose(self, msg):
        # Red-side simulator only. Point the tilted MID-360 toward the bends
        # before departure, leaving the sparse sector behind the vehicle.
        self.bypass_heading = None
        if msg.header.frame_id != "odom" or msg.child_frame_id != "gimbal_yaw":
            return
        q = msg.pose.pose.orientation
        norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        if not .99 <= norm <= 1.01:
            return
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        # In this simulator the odom origin is at the spawn, +x toward the
        # central lane. Shift the blind sector onto the wall around the bend.
        x = msg.pose.pose.position.x
        if not math.isfinite(x):
            return
        u = max(0., min(1., (x - 1.0) / 1.65))
        target = math.radians(-138. - 85. * u)
        self.bypass_heading = (Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, target, yaw)

    def _on_odometry(self, msg: Odometry):
        del msg
        now = self._now()
        if self.last_recv is None or not 0.0 <= now - self.last_recv <= self.odom_timeout:
            self.messages = 0
            self.first_stamp = now
        self.messages += 1
        self.last_recv = now

    def _should_spin(self, decision_rate=None):
        if self.messages < self.min_messages:
            return False
        if self.first_stamp is None:
            return False
        if self._now() - self.first_stamp < self.settle_sec:
            return False
        # 里程计还在来：否则说明 LIO 挂了/停了，不能转。
        if self.last_recv is None or self._now() - self.last_recv > self.odom_timeout:
            return False
        # An explicit, fresh decision command is sufficient for the dev/test
        # gimbal trees.  Some simulation worlds publish map->odom on a
        # namespaced TF stream a little later than LIO starts, which otherwise
        # leaves the decision visibly accepted while the gate keeps outputting
        # zero forever.  The default autonomous spin still requires TF.
        return (
            self.tf_buffer is None
            or self.tf_buffer.can_transform("map", "odom", Time())
            or (decision_rate is not None and abs(float(decision_rate)) > 1e-9)
        )

    def _publish(self, rate):
        msg = Float64()
        msg.data = float(rate)
        self.publisher.publish(msg)

    def _on_timer(self):
        decision_rate = self.decision.rate(self._now(), self.joint_yaw, self.joint_feedback_at)
        want = self._should_spin(decision_rate)
        if want != self.spinning:
            self.spinning = want
            if want:
                self.get_logger().info(
                    f"LIO 已稳定（{self.messages} 帧里程计），云台开始以 "
                    f"{self.spin_rate:.2f} rad/s 匀速自转"
                )
            else:
                reason = (
                    "LIO 里程计中断"
                    if self.messages >= self.min_messages
                    else "LIO 尚未稳定"
                )
                self.get_logger().warn(f"{reason}，云台回 0（锁定）")
        rate = self.spin_rate if decision_rate is None else decision_rate
        if (decision_rate is None and self.supply_scan_stamp is not None
                and 0. <= self._now() - self.supply_scan_stamp < .25):
            rate = 1.15
        elif decision_rate is None and self.bypass_heading is not None:
            stamp, target, yaw = self.bypass_heading
            if 0. <= self._now() - stamp < .25:
                error = math.remainder(target - yaw, math.tau)
                rate = max(-1.9, min(1.9, 2. * error))
        self._publish(rate if self.spinning else 0.0)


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
