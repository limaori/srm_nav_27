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

    rclpy.init()
    node = rclpy.create_node("nav_debug_basic")
    drive = mode == "drive"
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
    if drive or rx:
        import yaml
        params = Path(get_package_share_directory(package)) / "config/srm27_nav_protocol.yaml"
        settings = yaml.safe_load(params.read_text())["/srm27_nav_protocol"]["ros__parameters"]
        device = settings["device_name"]
    if rx:
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts/test"))
        from test_chassis_speed_feedback import FrameParser, PKT_CHASSIS_SPEED
        parser = FrameParser()
    elif drive:
        args += [str(params), "-r", "cmd_vel_chassis:=" + prefix + "/cmd",
                 "-r", "chassis_speed:=" + prefix + "/speed",
                 "-p", "max_linear_speed:=0.1", "-p", "cmd_timeout_sec:=0.15",
                 "-p", "linear_velocity_scale:=1.0"]
        pub = node.create_publisher(Twist, prefix + "/cmd", 1)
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
                    return
                if action == "status":
                    lease = max(lease, stamp + 2)
                elif command != "stop":
                    command, sent = action, stamp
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
            for q in samples.values():
                while q and now - q[0] > 1:
                    q.popleft()
            # The protocol sender can sleep for 1 s while USB opens.
            if drive and serial_open(child.pid, device):
                opened_at = opened_at or now
            else:
                opened_at = None
            ready = bool(opened_at is not None and now - opened_at >= 1.1
                         and pub.get_subscription_count() == 1 and node.count_publishers(prefix + "/cmd") == 1)
            x, y = pulse.update(now, ready, command, sent)
            if drive and (now - last_cmd >= .02 or command or (not ready and moving)):
                msg = Twist()
                msg.linear.x, msg.linear.y = x, y
                pub.publish(msg)
                last_cmd = now
                moving = bool(x or y)
            if now - last >= .1:
                last = now
                result = dict(at=now, ready=ready and now >= pulse.next_allowed,
                              moving=bool(x or y), velocity=velocity, feedback=feedback,
                              **{k: len(q) for k, q in samples.items()})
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
