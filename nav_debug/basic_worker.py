"""One local hardware check. stdin is a lease held by the dashboard server."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from collections import deque

DIRECTIONS = {"forward": (.1, 0.), "back": (-.1, 0.), "left": (0., .1), "right": (0., -.1)}


class Pulse:
    def __init__(self):
        self.until = self.next_allowed = 0
        self.xy = (0., 0.)

    def update(self, now, ready, command=None, sent=0):
        if not ready or command == "stop":
            self.until = 0
        elif command in DIRECTIONS and now >= self.next_allowed and 0 <= now - sent < .15:
            self.xy = DIRECTIONS[command]
            self.until = now + .3
            self.next_allowed = now + 1
        return self.xy if now < self.until else (0., 0.)


def direction_matches(command, velocity, threshold=0.02):
    """Return whether a measured gimbal-frame velocity has the requested sign."""
    index, sign = {
        "forward": (0, 1), "back": (0, -1),
        "left": (1, 1), "right": (1, -1),
    }.get(command, (None, 0))
    if index is None or len(velocity) <= index:
        return None
    value = velocity[index]
    return math.isfinite(value) and value * sign >= threshold


def open_feedback(device, baud):
    import termios
    import tty
    fd = os.open(device, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        tty.setraw(fd)
        attrs = termios.tcgetattr(fd)
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[4] = attrs[5] = getattr(termios, f"B{baud}")
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        return fd
    except Exception:
        os.close(fd)
        raise


def serial_open(pid, device):
    try:
        return any(os.path.samefile(fd, device) for fd in Path(f"/proc/{pid}/fd").iterdir())
    except OSError:
        return False


def existing_driver_or_navigation(node, package):
    names = set(node.get_node_names())
    known_drivers = {package, "livox_driver_node", "Srm27NavProtocolNode"}
    subscribers = node.count_subscribers("/cmd_vel_chassis")
    # The dashboard's live collector subscribes to this topic for display. Ignore
    # that one internal endpoint, while keeping the guard for any additional
    # subscriber or publisher that may belong to an active chassis driver.
    dashboard_only_subscriber = "srm27_nav_debug_live" in names and subscribers == 1
    return bool(names & known_drivers or
                (subscribers and not dashboard_only_subscriber) or
                node.count_publishers("/cmd_vel_chassis"))


def run(mode, report):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import Imu
    from livox_ros_driver2.msg import CustomMsg
    from geometry_msgs.msg import TransformStamped, TwistStamped
    from srm27_minco_interfaces.msg import PassageHeading, PassageHeadingFeedback, PassageState
    from tf2_msgs.msg import TFMessage

    rclpy.init()
    node = rclpy.create_node("nav_debug_basic")
    drive = mode == "drive"
    passage = mode == "passage"
    motion = drive or passage
    package = "srm27_nav_protocol" if mode != "lidar" else "livox_ros_driver2"
    exe = Path(get_package_prefix(package)) / "lib" / package / (package + "_node")
    config = Path(get_package_share_directory("srm27_nav_bringup")) / "config/real"
    prefix = f"/basic_{os.getpid()}"
    args = [str(exe), "--ros-args", "-r", "__node:=" + package, "--params-file"]
    samples = {key: deque(maxlen=2000) for key in ("cloud", "imu", "speed")}
    velocity = [0., 0., 0.]

    rx = mode == "feedback"
    reader = None
    feedback = {}
    passage_feedback = {}
    passage_feedback_at = 0.0
    speed_feedback_at = 0.0
    if drive or rx or passage:
        import yaml
        params = Path(get_package_share_directory(package)) / "config/srm27_nav_protocol.yaml"
        settings = yaml.safe_load(params.read_text())["/srm27_nav_protocol"]["ros__parameters"]
        device = settings["device_name"]
    if rx:
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts/test"))
        from test_chassis_speed_feedback import FrameParser, PKT_CHASSIS_SPEED
        parser = FrameParser()
    elif drive or passage:
        args += [str(params), "-r", "cmd_vel_chassis:=" + prefix + "/cmd",
                 "-r", "chassis_speed:=" + prefix + "/speed",
                 "-p", "max_linear_speed:=0.1", "-p", "cmd_timeout_sec:=0.15",
                 "-p", "linear_velocity_scale:=1.0"]
        pub = node.create_publisher(Twist, prefix + "/cmd", 1)
        if passage:
            heading_pub = node.create_publisher(PassageHeading, "passage/heading_request", 1)
            state_pub = node.create_publisher(PassageState, "passage/state", 1)
            tf_pub = node.create_publisher(TFMessage, "tf", 10)

            def on_speed(msg):
                nonlocal speed_feedback_at
                speed_feedback_at = time.monotonic()
                samples["speed"].append(speed_feedback_at)
                velocity[:] = [msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z]

            def on_passage_feedback(msg):
                nonlocal passage_feedback_at, passage_feedback
                passage_feedback_at = time.monotonic()
                passage_feedback = {
                    "request_id": int(msg.request_id),
                    "aligned": bool(msg.aligned),
                    "gimbal_lowered": bool(msg.gimbal_lowered),
                    "ready": bool(msg.ready),
                    "yaw_rate_command": float(msg.yaw_rate_command),
                }

            node.create_subscription(TwistStamped, prefix + "/speed", on_speed, 10)
            node.create_subscription(PassageHeadingFeedback, "passage/heading_feedback",
                                     on_passage_feedback, 10)
    else:
        args += [str(config / "nav2_params_srm_minco_fakeyaw.yaml"),
                 "-p", "user_config_path:=" + str(config / "mid360_user_config.json")]
        for key, topic, cls in (("cloud", "lidar", CustomMsg), ("imu", "imu", Imu)):
            name = prefix + "/" + topic
            args += ["-r", "livox/" + topic + ":=" + name]
            node.create_subscription(cls, name, lambda msg, k=key:
                                     samples[k].append(time.monotonic()) if k == "imu" or msg.point_num else None,
                                     qos_profile_sensor_data)

    os.set_blocking(0, False)
    pulse = Pulse()
    last_cmd = 0
    opened_at = None
    moving = False
    child = None
    started = last = time.monotonic()
    lease = started + 8
    pending = b""
    passage_enabled = False
    passage_request_id = 1
    passage_last_publish = 0.0
    last_direction = None
    last_direction_at = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.005)
            now = time.monotonic()
            command, sent = None, 0
            try:
                data = os.read(0, 4096)
                if not data:
                    break
                pending += data
            except BlockingIOError:
                pass
            while b"\n" in pending:
                line, pending = pending.split(b"\n", 1)
                action, stamp = json.loads(line)
                if action == "close":
                    if passage:
                        close_stamp = node.get_clock().now().to_msg()
                        heading = PassageHeading()
                        heading.stamp = close_stamp
                        heading.request_id = passage_request_id
                        heading.enabled = False
                        heading.yaw = 0.0
                        heading.lower_gimbal = False
                        heading_pub.publish(heading)
                        state = PassageState()
                        state.stamp = close_stamp
                        state.phase = PassageState.PHASE_IDLE
                        state.target_yaw = 0.0
                        state.committed = False
                        state.lower_gimbal_requested = False
                        state.chassis_ready = False
                        state_pub.publish(state)
                    return
                if action == "status":
                    lease = max(lease, stamp + 2)
                elif action == "passage_enable" and passage:
                    passage_enabled = True
                    command, sent = "stop", stamp
                elif action == "passage_disable" and passage:
                    passage_enabled = False
                    command, sent = "stop", stamp
                    last_direction = None
                elif action == "stop" and passage:
                    passage_enabled = False
                    command, sent = "stop", stamp
                    last_direction = None
                elif command != "stop":
                    command, sent = action, stamp
                    if action in DIRECTIONS:
                        last_direction, last_direction_at = action, stamp
                    elif action == "stop":
                        last_direction = None
            if now > lease:
                return
            if child is None and reader is None:
                if now - started < 1.5:
                    continue
                if existing_driver_or_navigation(node, package):
                    raise RuntimeError("检测到已有驱动或导航，请先停止")
                if rx:
                    reader = open_feedback(device, settings["baud_rate"])
                else:
                    child = subprocess.Popen(args, stdin=subprocess.DEVNULL)
            if rx:
                try:
                    chunk = os.read(reader, 4096)
                except BlockingIOError:
                    chunk = b""
                for cmd_id, payload, _ in parser.feed(chunk):
                    if cmd_id != PKT_CHASSIS_SPEED:
                        continue
                    frame = parser.decode(payload)
                    if frame and all(math.isfinite(v) for v in frame.values() if v is not None):
                        feedback = frame
                        velocity = [frame[key] for key in ("vx", "vy", "wz")]
                        samples["speed"].append(now)
            elif child.poll() is not None:
                raise RuntimeError("驱动已退出，请检查设备、权限和 .nav_debug/basic.log")
            if passage:
                # The isolated test has no navigation stack.  The operator is asked to
                # align the robot with the tunnel direction before enabling the posture,
                # so an identity map->base_link transform is the explicit test datum.
                if now - passage_last_publish >= .05:
                    stamp = node.get_clock().now().to_msg()
                    heading = PassageHeading()
                    heading.stamp = stamp
                    heading.request_id = passage_request_id
                    heading.enabled = passage_enabled
                    heading.yaw = 0.0
                    heading.lower_gimbal = passage_enabled
                    heading_pub.publish(heading)

                    state = PassageState()
                    state.stamp = stamp
                    state.phase = (PassageState.PHASE_TRAVERSE
                                   if passage_enabled and passage_feedback.get("ready")
                                   else PassageState.PHASE_ALIGN if passage_enabled
                                   else PassageState.PHASE_IDLE)
                    state.target_yaw = 0.0
                    state.committed = passage_enabled
                    state.lower_gimbal_requested = passage_enabled
                    state.chassis_ready = bool(passage_feedback.get("ready"))
                    state_pub.publish(state)

                    transform = TransformStamped()
                    transform.header.stamp = stamp
                    transform.header.frame_id = "map"
                    transform.child_frame_id = "base_link"
                    transform.transform.rotation.w = 1.0
                    tf_pub.publish(TFMessage(transforms=[transform]))
                    passage_last_publish = now
            for q in samples.values():
                while q and now - q[0] > 1:
                    q.popleft()
            # The protocol sender can sleep for 1 s while USB opens.
            if motion and serial_open(child.pid, device):
                opened_at = opened_at or now
            else:
                opened_at = None
            serial_ready = bool(opened_at is not None and now - opened_at >= 1.1
                        and pub.get_subscription_count() == 1 and node.count_publishers(prefix + "/cmd") == 1)
            passage_ready = bool(passage_feedback.get("ready") and
                                 now - passage_feedback_at <= .4 and
                                 now - speed_feedback_at <= .4)
            motion_ready = serial_ready and (not passage or passage_ready)
            x, y = pulse.update(now, motion_ready, command, sent)
            if motion and (now - last_cmd >= .02 or command or (not motion_ready and moving)):
                msg = Twist()
                msg.linear.x, msg.linear.y = x, y
                pub.publish(msg)
                last_cmd = now
                moving = bool(x or y)
            if now - last >= .1:
                last = now
                direction = last_direction if passage and now - last_direction_at <= 1.5 else None
                direction_ok = direction_matches(direction, velocity) if direction else None
                result = dict(at=now, ready=serial_ready and now >= pulse.next_allowed,
                              moving=bool(x or y), velocity=velocity, feedback=feedback,
                              **{k: len(q) for k, q in samples.items()})
                if passage:
                    result["passage"] = {
                        "enabled": passage_enabled,
                        "protocol_ok": serial_ready and now - speed_feedback_at <= .4,
                        "speed_hz": len(samples["speed"]),
                        "aligned": bool(passage_feedback.get("aligned")),
                        "gimbal_lowered": bool(passage_feedback.get("gimbal_lowered")),
                        "ready": passage_ready,
                        "phase": ("traverse" if passage_enabled and passage_feedback.get("ready")
                                  else "align" if passage_enabled else "idle"),
                        "direction": direction,
                        "direction_ok": direction_ok,
                        "yaw_rate_command": passage_feedback.get("yaw_rate_command"),
                    }
                temp = report.with_suffix(".tmp")
                temp.write_text(json.dumps(result, allow_nan=False))
                temp.replace(report)
    finally:
        if reader is not None:
            os.close(reader)
        if child is not None and child.poll() is None:
            if drive and rclpy.ok():
                for _ in range(10):
                    pub.publish(Twist())
                    time.sleep(.02)
            child.send_signal(signal.SIGINT)
            try:
                child.wait(3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()


if __name__ == "__main__":
    run(sys.argv[1], Path(sys.argv[2]))
