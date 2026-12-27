#!/usr/bin/env python3

# Copyright 2026 SRM
#
# 仿真/实车通用的键盘速度控制器（WASD 全向平移 + QE 匀速自转）。
#
# 为什么不直接 teleop_twist_keyboard 发 cmd_vel_sim:
#   仿真链路里 cmd_vel_sim 是 srm_cmd_mux **独占发布** 的话题，mux 以 200 Hz
#   持续发布合成结果；外部再往 cmd_vel_sim 发会被它的零速覆盖。而且 mux 会
#   **丢弃导航输入的 angular.z** —— 自转必须走独立的自转链路。
#
# 正确的两路入口（都是 geometry_msgs/msg/Twist）:
#   平移  -> <ns>/cmd_vel_nav        只用 linear.x / linear.y（车体系）
#   自转  -> <ns>/rotation_cmd       只用 angular.z
#          rotation_cmd -> cmd_mux -> cmd_vel_sim
#
# 超时（必须持续发布，否则会被看门狗清零）:
#   cmd_mux 对平移和自转输入分别检查超时。
#   本脚本默认 20 Hz 连续发布。
#
# 按键:
#   w / s      前进 / 后退（+x / -x），再按一次取消该分量
#   a / d      左移 / 右移（+y / -y），再按一次取消该分量
#               w+a 这类组合会自动归一化到 --speed，所以斜向也是 1 m/s
#   q / e      逆时针 / 顺时针匀速自转，再按一次停止
#   空格       全部停止（平移 + 自转）
#   h          打印帮助      Ctrl-C 退出（退出前会补发零速）
#
# 用法:
#   ./scripts/manual/teleop_wasd.py                                  # 默认 1 m/s、1 rad/s
#   ./scripts/manual/teleop_wasd.py --speed 0.5 --yaw-rate 0.5
#   ./scripts/manual/teleop_wasd.py --namespace ""                   # 不带命名空间
#   ./scripts/manual/teleop_wasd.py --duration 10                    # 10 秒后自动停并退出

import argparse
import math
import os
import select
import sys
import time
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy

HELP = """
---------------- SRM27 键盘控制 ----------------
  w / s   前进 / 后退        再按一次取消该分量
  a / d   左移 / 右移        再按一次取消该分量
  q / e   逆时针 / 顺时针自转  再按一次停止
  空格    全部停止
  h       打印本帮助
  Ctrl-C  退出（自动补发零速）
  平移速度固定 {speed} m/s（组合方向自动归一化），自转固定 {yaw} rad/s
  远程控制安全看门狗：{heartbeat_timeout:.1f} s 无心跳则自动归零
------------------------------------------------
"""

# 持续发速度，避免触发 cmd_mux 输入超时。
DEFAULT_RATE = 20.0


class TeleopWASD(Node):
    def __init__(self, namespace, speed, yaw_rate, rate, heartbeat_timeout=0.0, sim_frame="body"):
        super().__init__("srm_teleop_wasd")
        self.speed = float(speed)
        self.yaw_rate = float(yaw_rate)
        self.heartbeat_timeout = max(0.0, float(heartbeat_timeout))
        self.forward = 0.0   # +1 前进 / -1 后退 / 0 停
        self.left = 0.0      # +1 左移 / -1 右移 / 0 停
        self.yaw = 0.0       # +1 逆时针 / -1 顺时针 / 0 停
        self.remote_keys = set()

        qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        prefix = f"/{namespace.strip('/')}" if namespace.strip("/") else ""
        self.world_frame = sim_frame == "world"
        self.heading = None
        self.heading_time = 0.0
        if self.world_frame:
            # 只改变仿真遥控的速度参考系，不参与建图或 TF 发布。
            self.create_subscription(
                Odometry, f"{prefix}/chassis_odometry_gt", self.on_heading,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
            )
        self.nav_pub = self.create_publisher(Twist, f"{prefix}/cmd_vel_nav", qos)
        self.rotation_pub = self.create_publisher(Twist, f"{prefix}/rotation_cmd", qos)
        self.timer = self.create_timer(1.0 / float(rate), self.publish)
        self.get_logger().info(
            f"平移 -> {prefix}/cmd_vel_nav (linear.x/y)  "
            f"自转 -> {prefix}/rotation_cmd (angular.z)  @ {rate} Hz"
        )

    def on_heading(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        if math.isfinite(yaw) and 0.99 < q.x**2 + q.y**2 + q.z**2 + q.w**2 < 1.01:
            self.heading = yaw
            self.heading_time = time.monotonic()

    def ready(self):
        return (self.nav_pub.get_subscription_count() > 0
                and self.rotation_pub.get_subscription_count() > 0
                and (not self.world_frame or self.heading is not None))

    def command(self):
        """当前指令: (vx, vy, wz)。斜向按模长归一化到 speed。"""
        vx = self.forward * self.speed
        vy = self.left * self.speed
        norm = math.hypot(vx, vy)
        if norm > self.speed and norm > 0.0:
            scale = self.speed / norm
            vx *= scale
            vy *= scale
        if self.world_frame:
            if self.heading is None or time.monotonic() - self.heading_time > 0.3:
                self.remote_keys.clear()
                self.forward = self.left = self.yaw = 0.0
                return 0.0, 0.0, 0.0
            c, s = math.cos(self.heading), math.sin(self.heading)
            vx, vy = c * vx + s * vy, -s * vx + c * vy
        wz = self.yaw * self.yaw_rate
        return vx, vy, wz

    def publish(self):
        vx, vy, wz = self.command()
        nav = Twist()
        nav.linear.x = vx
        nav.linear.y = vy
        self.nav_pub.publish(nav)
        rot = Twist()
        rot.angular.z = wz
        self.rotation_pub.publish(rot)

    def publish_zero(self):
        self.remote_keys.clear()
        self.forward = self.left = self.yaw = 0.0
        self.publish()
        self.publish()

    def status(self):
        vx, vy, wz = self.command()
        return f"vx={vx:+.2f} vy={vy:+.2f} wz={wz:+.2f}  (m/s, rad/s)"

    def handle_key(self, key):
        # Remote browser controls use uppercase as explicit key-down states and
        # digits as per-key release events; terminal lowercase keys remain toggles.
        remote_down = {"W": "w", "S": "s", "A": "a", "D": "d", "Q": "q", "E": "e"}
        remote_up = {"1": "w", "2": "s", "3": "a", "4": "d", "5": "q", "6": "e"}
        if self.heartbeat_timeout > 0 and key in ("7", "8", "9"):
            self.speed = {"7": 0.5, "8": 1.0, "9": 2.0}[key]
        elif key in remote_down or key in remote_up:
            if key in remote_down:
                self.remote_keys.add(remote_down[key])
            else:
                self.remote_keys.discard(remote_up[key])
            self.forward = float("w" in self.remote_keys) - float("s" in self.remote_keys)
            self.left = float("a" in self.remote_keys) - float("d" in self.remote_keys)
            self.yaw = float("q" in self.remote_keys) - float("e" in self.remote_keys)
        elif key == "w":
            self.forward = 0.0 if self.forward > 0 else 1.0
        elif key == "s":
            self.forward = 0.0 if self.forward < 0 else -1.0
        elif key == "a":
            self.left = 0.0 if self.left > 0 else 1.0
        elif key == "d":
            self.left = 0.0 if self.left < 0 else -1.0
        elif key == "q":
            self.yaw = 0.0 if self.yaw > 0 else 1.0
        elif key == "e":
            self.yaw = 0.0 if self.yaw < 0 else -1.0
        elif key == " ":
            self.remote_keys.clear()
            self.forward = self.left = self.yaw = 0.0
        elif key == "h":
            print(HELP.format(speed=self.speed, yaw=self.yaw_rate, heartbeat_timeout=self.heartbeat_timeout), flush=True)
            return
        else:
            return
        print(f"\r{self.status():48s}", end="", flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="WASD 全向平移 + QE 匀速自转的键盘控制器",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=HELP.format(speed=1.0, yaw=1.0, heartbeat_timeout=1.0),
    )
    parser.add_argument(
        "--namespace", default=os.environ.get("ROBOT_NS", "red_standard_robot1"),
        help="机器人命名空间，默认 red_standard_robot1；传空字符串表示根命名空间",
    )
    parser.add_argument("--speed", type=float, default=1.0, help="平移速度 m/s，默认 1.0")
    parser.add_argument("--yaw-rate", type=float, default=1.0, help="自转速度 rad/s，默认 1.0")
    parser.add_argument("--rate", type=float, default=DEFAULT_RATE, help="发布频率 Hz，默认 20")
    parser.add_argument("--duration", type=float, default=0.0, help="运行多少秒后自动停并退出（0=不限）")
    parser.add_argument(
        "--heartbeat-timeout", type=float, default=0.0,
        help="无输入心跳多少秒后自动归零（0=关闭；远程调试台建议 1.0）",
    )
    parser.add_argument("--sim-frame", choices=("body", "world"), default="body",
                        help="仿真遥控平移参考系：跟随车头或固定场地（需要 Gazebo 真值航向）")
    args = parser.parse_args(argv)

    rclpy.init()
    node = TeleopWASD(args.namespace, args.speed, args.yaw_rate, args.rate, args.heartbeat_timeout, args.sim_frame)

    stdin_fd = sys.stdin.fileno()
    is_tty = sys.stdin.isatty()
    saved_attrs = None
    if is_tty:
        saved_attrs = termios.tcgetattr(stdin_fd)
        tty.setcbreak(stdin_fd)  # 逐键读取，不需要回车，保留 Ctrl-C

    print(HELP.format(
        speed=node.speed, yaw=node.yaw_rate,
        heartbeat_timeout=max(0.0, args.heartbeat_timeout),
    ), end="")
    print("当前指令: " + node.status(), flush=True)

    start = node.get_clock().now()
    last_input_at = time.monotonic()
    watchdog_stopped = False
    rc = 0
    ready_fd = os.environ.pop("SRM_TELEOP_READY_FD", None)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            if ready_fd is not None and node.ready():
                os.write(int(ready_fd), b"1")
                os.close(int(ready_fd))
                ready_fd = None
            ready, _, _ = select.select([sys.stdin], [], [], 0.02)
            if ready:
                remote = args.heartbeat_timeout > 0.0
                # 启动 ROS 期间管道可能已积累多次按下/松开，只下发最新状态。
                data = os.read(stdin_fd, 4096 if remote else 1)
                if not data:  # EOF: 管道/重定向输入结束
                    break
                last_input_at = time.monotonic()
                keys = data.decode(errors="ignore").replace(".", "")
                if keys:
                    watchdog_stopped = False
                    for key in keys:
                        node.handle_key(key if remote else key.lower())
                    if remote:
                        node.publish()  # 按下/松开立即生效，不等下一次 20 Hz 定时发布。
            if args.heartbeat_timeout > 0.0 and (
                time.monotonic() - last_input_at >= args.heartbeat_timeout
                and not watchdog_stopped and (node.remote_keys or node.forward or node.left or node.yaw)
            ):
                node.publish_zero()
                watchdog_stopped = True
                print("\n[安全] 键盘控制心跳超时，已自动归零。", flush=True)
            if args.duration > 0.0:
                elapsed = (node.get_clock().now() - start).nanoseconds / 1e9
                if elapsed >= args.duration:
                    print("\n[提示] 到达 --duration，自动停止。")
                    break
    except KeyboardInterrupt:
        pass
    finally:
        if is_tty and saved_attrs is not None:
            termios.tcsetattr(stdin_fd, termios.TCSADRAIN, saved_attrs)
        try:
            node.publish_zero()
        except Exception:  # noqa: BLE001 - 退出路径尽力而为
            pass
        print("\n已停止（补发零速）。")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return rc


if __name__ == "__main__":
    sys.exit(main())
