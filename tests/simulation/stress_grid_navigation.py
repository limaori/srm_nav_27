#!/usr/bin/env python3
"""针对标准 SRM27 Gazebo 与 Nav2 启动链路执行单项压测场景。"""

import argparse
from collections import Counter, defaultdict
import gzip
import json
from math import asin, atan2, cos, degrees, hypot, isfinite, sin
from pathlib import Path
import subprocess
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import BackUp, NavigateThroughPoses, NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
import numpy as np
import yaml
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import Imu, JointState, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from srm27_minco_interfaces.msg import (
    MincoPathRequest, MincoTrajectory, PassageHeading, PassageHeadingFeedback,
)
from std_msgs.msg import Header, String, UInt32
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener

from check_grid_navigation import pose, stamp, wait_for_navigation_ready


def yaw(q):
    return atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def wrap(angle):
    return atan2(sin(angle), cos(angle))


def position(point):
    return np.array([point.x, point.y])


def metrics(values):
    if not values:
        return {"samples": 0}
    return {"samples": len(values), "min": float(np.min(values)),
            "median": float(np.median(values)), "p95": float(np.percentile(values, 95)),
            "max": float(np.max(values))}


class Trace:
    def __init__(self, node, directory, check_zlio):
        self.node = node
        self.directory = directory
        self.stream = gzip.open(directory / "telemetry.jsonl.gz", "wt")
        self.ns = "/red_standard_robot1/"
        self.truth = None
        self.samples = []
        self.diags = Counter()
        self.tf = defaultdict(list)
        self.lidar = defaultdict(list)
        self.cmd = defaultdict(list)
        self.requests = {}
        self.trajectories = {}
        self.status = defaultdict(dict)
        self.status_events = []
        self.grid = None
        self.clearance = None
        self.costmap = None
        self.watch_costmap = None
        self.costmap_changes = []
        self.start_wall = time.monotonic()
        self.origin = None
        self.plan = None
        self.passage_locked = False
        self.passage_lease_received = 0.0
        self.request_limits = set()
        self.clock = None
        self.clock_leads = []
        self.external_validation_results = Counter()
        self.environment = {}
        self.clock_window = []
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)
        self.check_zlio = check_zlio
        self.map_corrections = []
        self.localization_states = Counter()
        self.localization_latest = None
        self.lio_frames = []
        self.lio_faults = []
        self.map_poses = {}
        self.imu_times = defaultdict(list)
        self.joint_yaw = []
        self.wheel_motion = []
        self.subscribe(TwistStamped, "chassis_speed", self.chassis_speed)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscribe(OccupancyGrid, "map", self.static_grid, qos)
        self.subscribe(OccupancyGrid, "local_costmap/costmap", self.local_grid, qos)
        self.node.create_subscription(Clock, "/clock", self.receive_clock, qos_profile_sensor_data)
        self.subscribe(Odometry, "odometry", self.navigation_odometry)
        self.subscribe(Odometry, "chassis_odometry_gt", self.truth_sample)
        self.subscribe(TFMessage, "tf", self.tf_sample)
        self.subscribe(String, "backend_node/localization_state", self.localization_state, qos)
        self.subscribe(PointCloud2, "livox/lidar", lambda m: self.cloud("raw", m))
        self.subscribe(PointCloud2, "velodyne_points", lambda m: self.cloud("converted", m))
        self.subscribe(PointCloud2, "sensor_scan", lambda m: self.cloud("sensor_scan", m))
        self.subscribe(PointCloud2, "registered_scan", lambda m: self.cloud("registered", m))
        for topic in ("terrain_map", "terrain_map_ext"):
            self.subscribe(PointCloud2, topic, lambda m, name=topic: self.cloud(name, m))
        self.subscribe(MincoPathRequest, "planning/follow_path", self.request)
        self.subscribe(MincoTrajectory, "planning/minco_trajectory", self.trajectory)
        self.subscribe(RosPath, "FollowPath/mpc_prediction", self.prediction)
        self.subscribe(RosPath, "plan", self.global_plan)
        self.subscribe(DiagnosticArray, "FollowPath/diagnostics", self.diagnostic)
        self.subscribe(DiagnosticArray, "planning/diagnostics", self.planner_diagnostic)
        self.subscribe(DiagnosticArray, "fake_vel_transform/diagnostics", self.transform_diagnostic)
        for topic in ("cmd_vel_nav_fake", "cmd_vel_sim", "rotation_cmd", "passage/rotation_cmd"):
            self.subscribe(Twist, topic, lambda m, name=topic: self.command(name, m))
        self.subscribe(Header, "passage/commit", self.passage_lease)
        self.subscribe(UInt32, "passage/blocked_lane",
                       lambda msg: self.event("passage_blocked", lane=msg.data))
        for name in ("navigate_to_pose", "navigate_through_poses", "follow_path", "backup", "srm27_behavior"):
            self.subscribe(GoalStatusArray, name + "/_action/status",
                           lambda m, action=name: self.action_status(action, m), qos)
        if check_zlio:
            from localization_interfaces.msg import FrontendFrame, FrontendSession
            self.subscribe(PassageHeading, "passage/heading_request", lambda m: self.event(
                "heading_request", request_id=m.request_id, enabled=m.enabled, yaw=m.yaw))
            self.subscribe(PassageHeadingFeedback, "passage/heading_feedback", lambda m: self.event(
                "heading_feedback", request_id=m.request_id, aligned=m.aligned,
                yaw_rate_command=m.yaw_rate_command))
            self.subscribe(FrontendFrame, "zlio/frame", self.zlio_frame, QoSProfile(depth=64))
            self.subscribe(FrontendSession, "zlio/session", self.zlio_session, qos)
            for topic in ("livox/imu", "livox/imu_saturated"):
                self.subscribe(Imu, topic, lambda m, name=topic: self.imu_times[name].append(stamp(m)),
                               QoSProfile(depth=512, reliability=qos_profile_sensor_data.reliability))
            self.subscribe(JointState, "joint_states", self.gimbal_joint)

    def subscribe(self, kind, name, callback, qos=qos_profile_sensor_data):
        self.node.create_subscription(kind, self.ns + name, callback, qos)

    @property
    def now(self):
        return stamp(self.truth) if self.truth is not None else 0.0

    @property
    def xy(self):
        return position(self.truth.pose.pose.position)

    @property
    def speed(self):
        v = self.truth.twist.twist.linear
        return hypot(v.x, v.y)

    def event(self, event, **values):
        self.stream.write(json.dumps(dict(event=event, sim=round(self.now, 7),
                                          wall=round(time.monotonic() - self.start_wall, 7),
                                          **values), allow_nan=False) + "\n")

    def passage_lease(self, msg):
        active = bool(msg.frame_id)
        self.passage_lease_received = time.monotonic()
        if active != self.passage_locked:
            self.passage_locked = active
            stamped = msg.stamp.sec + msg.stamp.nanosec * 1e-9
            self.event("passage_lease", active=active, stamp=stamped)

    def receive_clock(self, msg):
        self.clock = msg.clock.sec + msg.clock.nanosec / 1e9
        measurement = self.clock, time.monotonic()
        if not self.clock_window:
            self.clock_window.append(measurement)
        self.clock_window[1:] = [measurement]

    def zlio_frame(self, msg):
        self.lio_frames.append((stamp(msg.odometry), msg.epoch, msg.matches, msg.lidar_updated))
        self.event("zlio_frame", stamp=stamp(msg.odometry), epoch=msg.epoch,
                   matches=msg.matches, lidar_updated=msg.lidar_updated)

    def zlio_session(self, msg):
        if msg.failed or msg.reset_required:
            self.lio_faults.append({"epoch": msg.epoch, "failed": msg.failed,
                                    "reset_required": msg.reset_required})

    def gimbal_joint(self, msg):
        if "gimbal_yaw_joint" in msg.name:
            self.joint_yaw.append((stamp(msg), msg.position[msg.name.index("gimbal_yaw_joint")]))

    def chassis_speed(self, msg):
        v = msg.twist
        self.wheel_motion.append((stamp(msg), hypot(v.linear.x, v.linear.y), v.angular.z))
        self.event("chassis_speed", stamp=stamp(msg), vx=v.linear.x, vy=v.linear.y, wz=v.angular.z)

    def start_rotation_ready(self, rate):
        window = [wz for t, _, wz in reversed(self.wheel_motion[-32:]) if abs(t - self.now) < 0.4]
        if len(window) < 12:
            return False
        return (max(map(abs, window)) < 0.16 if rate == 0 else
                all(wz * rate > 0.60 * rate ** 2 for wz in window))

    def navigation_odometry(self, msg):
        if self.clock is not None:
            offset = stamp(msg) - self.clock
            self.clock_leads.append(offset)
            self.event("navigation_odom", stamp=stamp(msg), offset_from_latest_clock_s=offset)

    def static_grid(self, message):
        self.grid = message
        cells = np.asarray(message.data).reshape(message.info.height, message.info.width)
        self.clearance = distance_transform_edt(cells == 0) * message.info.resolution
        self.origin = position(message.info.origin.position)

    def distance(self, xy):
        i, j = np.floor((xy - self.origin) / self.grid.info.resolution).astype(int)
        if 0 <= i < self.grid.info.width and 0 <= j < self.grid.info.height:
            return float(self.clearance[j, i])
        return 0.0

    def local_grid(self, message):
        self.costmap = message
        if self.watch_costmap is None:
            return
        xy, size, map_to_odom = self.watch_costmap
        ij0 = (xy - size / 2 - map_to_odom - position(message.info.origin.position)) / message.info.resolution
        ij1 = ij0 + size / message.info.resolution
        x0, y0 = np.maximum(0, np.floor(ij0).astype(int))
        x1, y1 = np.ceil(ij1).astype(int)
        cells = np.asarray(message.data).reshape(message.info.height, message.info.width)
        segment = cells[y0:y1, x0:x1]
        lethal = int(np.count_nonzero(segment == 100))
        inflated = int(np.count_nonzero((segment > 0) & (segment < 100)))
        self.costmap_changes.append((self.now, lethal, inflated))
        self.event("obstacle_region_costmap", lethal=lethal, inflated=inflated)

    def truth_sample(self, message):
        old = self.truth
        self.truth = message
        if self.passage_locked and time.monotonic() - self.passage_lease_received > 0.35:
            self.passage_locked = False
            self.event("passage_lease", active=False, expired=True)
        p = pose(message)
        q = message.pose.pose.orientation
        roll = atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x**2 + q.y**2))
        pitch = asin(min(1.0, max(-1.0, 2 * (q.w * q.y - q.z * q.x))))
        clearance = self.distance(self.xy) if self.clearance is not None else None
        lateral = None
        if self.plan is not None:
            start, vectors, norm2 = self.plan
            deltas = self.xy - start
            progress = np.clip(np.sum(deltas * vectors, axis=1) / norm2, 0, 1)
            lateral = float(np.min(np.linalg.norm(deltas - progress[:, None] * vectors, axis=1)))
        dt = self.now - stamp(old) if old is not None else 0
        actual_vel = (self.xy - position(old.pose.pose.position)) / dt if dt > 0 else np.zeros(2)
        self.samples.append(
            (self.now, self.xy, self.speed, p["z"], p["yaw"], lateral, clearance, actual_vel, roll, pitch))
        self.event("truth", stamp=stamp(message), **p, speed=self.speed, actual_vel=actual_vel.tolist(),
                   lateral=lateral, clearance=clearance, roll=roll, pitch=pitch)
        try:
            tf = self.tf_buffer.lookup_transform("map", "gimbal_yaw", Time())
        except TransformException:
            return
        t = stamp(tf)
        if t not in self.map_poses:
            xy = position(tf.transform.translation)
            angle = yaw(tf.transform.rotation)
            self.map_poses[t] = (xy, angle)
            self.event("map_pose", stamp=t, xy=xy.tolist(), yaw=angle)

    def localization_state(self, message):
        fields = dict(field.split("=", 1) for field in message.data.split(";") if "=" in field)
        state = fields.get("status", "unknown")
        self.localization_states[state] += 1
        self.localization_latest = state
        self.event("localization_state", **fields)

    def tf_sample(self, message):
        for tf in message.transforms:
            if (tf.header.frame_id, tf.child_frame_id) == ("map", "odom"):
                self.map_corrections.append(
                    (stamp(tf), position(tf.transform.translation), yaw(tf.transform.rotation)))
            if tf.child_frame_id not in ("base_link", "gimbal_yaw", "gimbal_yaw_fake"):
                continue
            t = tf.header.stamp.sec + tf.header.stamp.nanosec / 1e9
            angle = yaw(tf.transform.rotation)
            self.tf[tf.child_frame_id].append((t, angle))
            self.event("tf", parent=tf.header.frame_id, child=tf.child_frame_id, t=t, yaw=angle)

    def cloud(self, name, message):
        t = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
        self.lidar[name].append(t)
        if name in ("terrain_map", "terrain_map_ext") and message.width * message.height > 0:
            self.environment[f"{name}_nonempty"] = self.environment.get(f"{name}_nonempty", 0) + 1
        values = {"name": name, "t": t, "points": message.width * message.height}
        if name == "converted" and len(self.lidar[name]) % 8 == 1 and any(f.name == "time" for f in message.fields):
            offsets = read_points(message, field_names=("time",))["time"]
            if len(offsets):
                values["time_offset_min"] = float(offsets.min())
                values["time_offset_max"] = float(offsets.max())
                old_min, old_max = self.environment.get(
                    "point_time_offsets", (values["time_offset_min"], values["time_offset_max"]))
                self.environment["point_time_offsets"] = [
                    min(old_min, values["time_offset_min"]), max(old_max, values["time_offset_max"])]
        self.event("cloud", **values)

    def command(self, name, message):
        v = [message.linear.x, message.linear.y, message.angular.z]
        self.cmd[name].append((self.now, *v))
        self.event("command", topic=name, velocity=v)

    def request(self, msg):
        if not msg.path.poses:
            return
        key = (msg.goal_epoch, msg.path_version)
        if key not in self.requests:
            endpoint = position(msg.path.poses[-1].pose.position)
            self.requests[key] = (self.now, endpoint)
            self.request_limits.add(msg.max_linear_speed)
            self.event("request", epoch=key[0], version=key[1], endpoint=endpoint.tolist(),
                       limit=msg.max_linear_speed, acceleration=msg.max_linear_accel)

    def trajectory(self, msg):
        key = (msg.goal_epoch, msg.path_version)
        if key not in self.trajectories and msg.piece_durations:
            self.trajectories[key] = self.now
            self.event("trajectory", epoch=key[0], version=key[1], duration=msg.duration,
                       reason=msg.terminal_reason,
                       generated=msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9,
                       expiry=msg.valid_until.sec + msg.valid_until.nanosec / 1e9)

    def diagnostic(self, message):
        for status in message.status:
            values = {kv.key: kv.value for kv in status.values}
            self.diags[values.get("planning_result", status.message)] += 1
            if "external_validation_result" in values:
                self.external_validation_results[values["external_validation_result"]] += 1
            self.event("controller", stamp=stamp(message), values=values)

    def planner_diagnostic(self, message):
        for status in message.status:
            values = {kv.key: kv.value for kv in status.values}
            self.event("planner", stamp=stamp(message), values=values)

    def transform_diagnostic(self, message):
        for status in message.status:
            self.event("velocity_transform", level=int(status.level),
                       values={kv.key: kv.value for kv in status.values})

    def prediction(self, message):
        if message.poses:
            self.event("mpc", poses=len(message.poses))

    def global_plan(self, message):
        if len(message.poses) >= 2 and message.header.frame_id == "map":
            points = np.array([position(p.pose.position) for p in message.poses])
            vectors = np.diff(points, axis=0)
            norm2 = np.maximum(1e-12, np.sum(vectors**2, axis=1))
            self.plan = points[:-1], vectors, norm2
            self.event("plan", points=points.tolist())

    def action_status(self, kind, message):
        for s in message.status_list:
            goal = bytes(s.goal_info.goal_id.uuid).hex()
            if self.status[kind].get(goal) != s.status:
                self.status[kind][goal] = s.status
                self.status_events.append((self.now, kind, goal, s.status))
                self.event("status", action=kind, goal=goal, state=s.status)

    def wait(self, condition, wall_seconds, what):
        deadline = time.monotonic() + wall_seconds
        while not condition():
            if time.monotonic() >= deadline:
                raise RuntimeError(f"timed out waiting for {what}")
            rclpy.spin_once(self.node, timeout_sec=0.04)

    def elapsed(self, seconds):
        deadline = self.now + seconds
        self.wait(lambda: self.now >= deadline, max(20, seconds * 3 + 15), "simulation time")

    def segment(self, start, end):
        rows = [s for s in self.samples if start <= s[0] <= end]
        moving = [s for s in rows if s[2] > 0.10]
        return {
            "lateral_error_m": metrics([s[5] for s in moving if s[5] is not None]),
            "speed_mps": metrics([s[2] for s in rows]),
            "center_clearance_m": metrics([s[6] for s in rows if s[6] is not None]),
            "height_peak_to_peak_m": float(np.ptp([s[3] for s in rows])) if rows else None,
            "roll_peak_to_peak_rad": float(np.ptp([s[8] for s in rows])) if rows else None,
            "pitch_peak_to_peak_rad": float(np.ptp([s[9] for s in rows])) if rows else None,
            "distance_m": sum(float(np.linalg.norm(b[1] - a[1])) for a, b in zip(rows, rows[1:])),
        }

    def summary(self):
        def stamps(items):
            gaps = [b - a for a, b in zip(items, items[1:]) if b > a]
            return {"rate_hz": (len(gaps) / sum(gaps)) if gaps else 0, "gap_s": metrics(gaps)}
        tf = {}
        for f, items in self.tf.items():
            tf[f] = stamps([t[0] for t in items])
            tf[f]["yaw_rate_radps"] = metrics([wrap(b[1] - a[1]) / (b[0] - a[0])
                                             for a, b in zip(items, items[1:]) if b[0] > a[0]])
        clock_start, clock_end = self.clock_window or [(0.0, 0.0)] * 2
        wall = clock_end[1] - clock_start[1]
        result = {"wall_seconds": wall, "sim_seconds": clock_end[0] - clock_start[0],
                "rtf": ((clock_end[0] - clock_start[0]) / wall) if wall > 0 else None,
                "tf": tf, "lidar": {k: stamps(v) for k, v in self.lidar.items()},
                "pointcloud": self.environment, "controller_results": dict(self.diags),
                "external_validation_results": dict(self.external_validation_results),
                "odom_ahead_of_clock_s": metrics([dt for dt in self.clock_leads if dt > 0.000001]),
                "request_count": len(self.requests), "trajectory_count": len(self.trajectories),
                "observed_request_speed_limits_mps": sorted(self.request_limits),
                "matched_versions": len(self.requests.keys() & self.trajectories.keys()),
                "action_status": {k: dict(Counter(v.values())) for k, v in self.status.items()},
                "commands": {k: {"speed_mps": metrics([hypot(v[1], v[2]) for v in values]),
                                 "yaw_rate_radps": metrics([v[3] for v in values])}
                             for k, values in self.cmd.items()}}
        times = np.asarray([row[0] for row in self.samples])
        errors, yaw_errors = [], []
        if len(times):
            xy = np.asarray([row[1] for row in self.samples])
            angles = np.unwrap([row[4] for row in self.samples])
            for t, (estimated, heading) in self.map_poses.items():
                if times[0] <= t <= times[-1]:
                    truth = [np.interp(t, times, axis) for axis in xy.T]
                    errors.append(float(np.linalg.norm(estimated - truth)))
                    yaw_errors.append(abs(degrees(wrap(heading - np.interp(t, times, angles)))))
        correction_pairs = [(a, b) for a, b in zip(self.map_corrections, self.map_corrections[1:])
                            if b[0] > a[0]]
        result["map_pose"] = {
            "xy_error_m": metrics(errors),
            "yaw_error_deg": metrics(yaw_errors),
            "map_to_odom_step_m": metrics([float(np.linalg.norm(b[1] - a[1]))
                                          for a, b in correction_pairs]),
            "map_to_odom_step_deg": metrics([abs(degrees(wrap(b[2] - a[2])))
                                            for a, b in correction_pairs]),
            "backend_states": dict(self.localization_states),
            "backend_final_state": self.localization_latest,
        }
        if self.check_zlio:
            result["zlio"] = {
                "xy_error_m": metrics(errors),
                "final_xy_error_m": errors[-1] if errors else None,
                "matches": metrics([matches for _, _, matches, _ in self.lio_frames]),
                "frame": stamps([t for t, _, _, _ in self.lio_frames]),
                "imu": {topic: stamps(times) for topic, times in self.imu_times.items()},
                "epochs": sorted({epoch for _, epoch, _, _ in self.lio_frames}),
                "lidar_updates": sum(updated for _, _, _, updated in self.lio_frames),
                "faults": self.lio_faults,
                "truth_subscribers": [endpoint.node_name for endpoint in
                                      self.node.get_subscriptions_info_by_topic(self.ns + "chassis_odometry_gt")],
            }
            if self.samples and self.wheel_motion:
                times = [row[0] for row in self.samples]
                actual = [row[2] for row in self.samples]
                paired = [(speed, np.interp(t, times, actual)) for t, speed, _ in self.wheel_motion
                          if times[0] <= t <= times[-1]]
                moving = [(speed, truth) for speed, truth in paired if truth >= 0.15]
                result["wheel_feedback"] = {
                    "moving_samples": len(moving),
                    "speed_error_mps": metrics([abs(speed - truth) for speed, truth in moving]),
                    "speed_ratio": metrics([speed / truth for speed, truth in moving]),
                }
            result["gimbal_yaw_rate_radps"] = metrics(
                [wrap(b[1] - a[1]) / (b[0] - a[0]) for a, b in zip(self.joint_yaw, self.joint_yaw[1:])
                 if b[0] > a[0]])
        return result


def make_pose(coords):
    p = PoseStamped()
    p.header.frame_id = "map"
    p.pose.position.x, p.pose.position.y = map(float, coords[:2])
    angle = coords[2] if len(coords) == 3 else 0.0
    p.pose.orientation.z, p.pose.orientation.w = sin(angle / 2), cos(angle / 2)
    return p


def begin_goal(trace, client, kind, points):
    goal = kind.Goal()
    if kind is NavigateThroughPoses:
        goal.poses = [make_pose(p) for p in points]
    else:
        goal.pose = make_pose(points[-1])
    feedback = []
    start = trace.now
    trace.event("goal_sent", points=points)
    response = client.send_goal_async(goal, feedback_callback=lambda msg: feedback.append(msg.feedback))
    trace.wait(response.done, 10, "action acceptance")
    handle = response.result()
    if not handle.accepted:
        raise RuntimeError("Nav2 rejected the action")
    return handle, handle.get_result_async(), feedback, start


def finish_goal(trace, flight, points, timeout=34, park_seconds=0.8):
    handle, future, feedback, start = flight
    trace.wait(lambda: future.done() or trace.now > start + timeout,
               max(120, timeout * 3), "action result")
    if not future.done():
        canceled = handle.cancel_goal_async()
        trace.wait(canceled.done, 6, "timeout cancellation")
        trace.wait(future.done, 10, "timeout cancellation result")
        status = "timeout"
    else:
        status = future.result().status
    ended = trace.now
    result_position = trace.xy
    trace.elapsed(park_seconds)
    end_pose = pose(trace.truth)
    parked_rows = [r for r in trace.samples if ended < r[0] <= trace.now]
    speeds = [r[2] for r in parked_rows if r[0] >= ended + park_seconds - 0.4]
    positions = np.array([s[1] for s in trace.samples if start <= s[0] <= ended])
    waypoint_errors = [float(np.min(np.linalg.norm(positions - p[:2], axis=1)))
                       if len(positions) else None for p in points]
    visited = 0
    if len(points) > 1:
        # 与路线感知行为树在中间航点采用相同的 1 m 接近判定半径。
        for xy in positions:
            if visited < len(points) - 1 and np.linalg.norm(xy - points[visited][:2]) <= 1.0:
                visited += 1
    return {"points": points, "outcome": status, "goal_error_m": float(np.linalg.norm(trace.xy - points[-1][:2])),
            "endpoint": end_pose, "nav_seconds": ended - start,
            "closest_to_each_waypoint_m": waypoint_errors,
            "intermediate_waypoints_visited_in_order": visited,
            "park_seconds": park_seconds,
            "post_result_max_drift_m": max((float(np.linalg.norm(r[1] - result_position))
                                            for r in parked_rows), default=None),
            "post_result_peak_speed_mps": max(speeds, default=None),
            "recoveries": max((f.number_of_recoveries for f in feedback), default=0),
            "motion": trace.segment(start, ended)}


def navigate(trace, client, kind, points, **kwargs):
    return finish_goal(trace, begin_goal(trace, client, kind, points), points, **kwargs)


def waypoint_test(trace, to_pose, through, routes, result):
    result["continuous"] = navigate(trace, through, NavigateThroughPoses, routes["patrol"], timeout=45)
    # 反转巡逻路线并在底盘平动过程中触发取消打断。
    points = list(reversed(routes["patrol"][:-1]))
    handle, future, feedback, start = begin_goal(trace, through, NavigateThroughPoses, points)
    trace.wait(lambda: trace.speed >= 2.0 or future.done(), 25, "cruise speed")
    if future.done():
        raise RuntimeError("reverse patrol ended before cancellation")
    result["preemption"] = {"old_route": points, "cancel_at": trace.now, "cancel_pose": pose(trace.truth),
                            "cancel_speed_mps": trace.speed}
    cancellation = handle.cancel_goal_async()
    trace.wait(cancellation.done, 8, "cancel acknowledgement")
    trace.wait(future.done, 10, "old goal terminal state")
    old_epochs = {key[0] for key in trace.requests}
    result["preemption"].update(cancelled_return_code=cancellation.result().return_code,
                                old_action_status=future.result().status,
                                cancel_result_delay_s=trace.now - result["preemption"]["cancel_at"])
    goal = [routes["redirect"]]
    flight = begin_goal(trace, to_pose, NavigateToPose, goal)
    result["preemption"]["redirect"] = finish_goal(trace, flight, goal)
    fresh = [k for k in trace.requests if k[0] not in old_epochs and k in trace.trajectories]
    first = min(fresh, key=lambda k: trace.trajectories[k]) if fresh else None
    result["preemption"].update(old_epochs=sorted(old_epochs), new_epochs=sorted({k[0] for k in fresh}),
                                first_new_matched_version=list(first) if first else None,
                                first_new_trajectory_delay_s=trace.trajectories[first] - flight[3] if first else None)
    transition = [s for s in trace.samples if result["preemption"]["cancel_at"] <= s[0] <= flight[3] + 1]
    start_transition = result["preemption"]["cancel_at"]
    commands = [v for v in trace.cmd["cmd_vel_sim"] if start_transition <= v[0] <= flight[3] + 1]
    steps = [hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(commands, commands[1:])]
    result["preemption"]["command_velocity_step_mps"] = metrics([step for step in steps if step > 1e-6])
    result["preemption"]["transition_accel_mps2"] = metrics([
        float(np.linalg.norm(b[7] - a[7]) / (b[0] - a[0]))
        for a, b in zip(transition, transition[1:]) if b[0] - a[0] >= 0.015
    ])
    if trace.check_zlio:
        # RViz 点击发送新的 NavigateToPose 也是通过直接发新目标来抢占当前点击目标。
        _, old, _, _ = begin_goal(trace, to_pose, NavigateToPose, [routes["patrol"][0]])
        trace.wait(lambda: trace.speed >= 1.0 or old.done(), 25, "moving before replacement goal")
        if old.done():
            raise RuntimeError("point goal ended before replacement")
        speed = trace.speed
        old_epochs = {key[0] for key in trace.requests}
        replacement = [routes["patrol"][-1]]
        next_goal = begin_goal(trace, to_pose, NavigateToPose, replacement)
        trace.wait(old.done, 10, "preempted point goal result")
        result["direct_preemption"] = {
            "speed_mps": speed,
            "old_status": old.result().status,
            "new_goal": finish_goal(trace, next_goal, replacement),
            "matched_new_epoch": any(key[0] not in old_epochs and key in trace.trajectories
                                     for key in trace.requests),
        }


def run_gazebo_query(trace, command, description):
    with subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True) as process:
        try:
            trace.wait(lambda: process.poll() is not None, 5, description)
        finally:
            if process.poll() is None:
                process.kill()
        output, errors = process.communicate()
    return subprocess.CompletedProcess(command, process.returncode, output, errors)


def gz_service(trace, name, kind, request):
    command = ["ign", "service", "-s", "/world/default/" + name, "--reqtype", "ignition.msgs." + kind,
               "--reptype", "ignition.msgs.Boolean", "--timeout", "3000", "--req", request]
    response = run_gazebo_query(trace, command, f"Gazebo {name} response")
    if response.returncode != 0 or "data: true" not in response.stdout:
        raise RuntimeError(f"Gazebo {name} failed: {response.stdout} {response.stderr}")


def obstacle_test(trace, to_pose, backup, routes, spawn, result, detour=False):
    scene = routes["obstacle"]
    result["staging"] = [navigate(trace, to_pose, NavigateToPose, [point])
                         for point in scene.get("approach_via", [])]
    result["approach"] = navigate(trace, to_pose, NavigateToPose, [scene["start"]])
    xy = np.array(scene["center"])
    dims = np.array(scene["size"])
    if detour:
        # 挡墙旁保留足够通道宽度，以容纳完整的 COS 车体包络。
        dims[0] = 0.42
    trace.watch_costmap = (xy, dims + 0.20, np.array(spawn))
    trace.elapsed(0.5)
    prior_lethal = max((row[1] for row in trace.costmap_changes), default=0)
    x, y = xy
    dx, dy = dims
    model = "stress_barrier"
    contact_topic = "/stress/barrier_contacts"
    box = f"<geometry><box><size>{dx} {dy} 1.1</size></box></geometry>"
    sdf = (f"<sdf version='1.8'><model name='{model}'><static>true</static>"
           f"<pose>{x} {y} 0.55 0 0 0</pose><link name='barrier'>"
           f"<collision name='collision'>{box}</collision><visual name='visual'>{box}</visual>"
           f"<sensor name='contacts' type='contact'><always_on>true</always_on>"
           f"<topic>{contact_topic}</topic><contact><collision>collision</collision></contact></sensor>"
           "</link></model></sdf>")
    target = [scene["goal"]]
    flight = begin_goal(trace, to_pose, NavigateToPose, target)
    trace.wait(lambda: trace.speed >= 0.40 or flight[1].done(), 12, "moving before physical injection")
    if flight[1].done():
        raise RuntimeError("goal already ended before obstacle injection")
    injected_at = trace.now
    speed = trace.speed
    contact_log = trace.directory / "barrier-contacts.log"
    with contact_log.open("w") as stream:
        monitor = subprocess.Popen(
            ["stdbuf", "-oL", "ign", "topic", "-e", "-t", contact_topic],
            stdout=stream, stderr=subprocess.STDOUT)
        try:
            trace.event("obstacle_injection_requested", speed=speed)
            gz_service(trace, "create", "EntityFactory", f"name: '{model}', sdf: {json.dumps(sdf)}")
            confirmed_at = trace.now
            trace.event("obstacle_created", center=xy.tolist(), dimensions=dims.tolist(),
                        during_motion=True, speed=speed, requested_at=injected_at)
            try:
                if detour:
                    result["dynamic_navigation"] = finish_goal(trace, flight, target)
                else:
                    trace.wait(lambda: (trace.now - injected_at >= 10.0
                                        or any(e[1] == "backup" and e[0] >= injected_at and e[3] == 4
                                               for e in trace.status_events) or flight[1].done()), 65,
                               "obstacle braking and BT recovery")
                info = run_gazebo_query(
                    trace, ["ign", "topic", "-i", "-t", contact_topic], "Gazebo contact topic discovery")
                (trace.directory / "barrier-contact-topic.log").write_text(info.stdout + info.stderr)
            finally:
                removed_at = trace.now
                gz_service(trace, "remove", "Entity", f"name: '{model}', type: MODEL")
                trace.event("obstacle_removed")
        finally:
            monitor.terminate()
            monitor.wait(timeout=3)
    if not detour:
        result["dynamic_navigation"] = finish_goal(trace, flight, target)
    window = [r for r in trace.samples if injected_at <= r[0] <= removed_at]
    min_gap = min((float(np.linalg.norm(np.maximum(abs(r[1] - xy) - dims / 2, 0))) for r in window),
                  default=None)
    barrier_updates = [r for r in trace.costmap_changes if injected_at <= r[0] <= removed_at]
    occupied = [r for r in barrier_updates if r[1] > prior_lethal]
    recovery = [e for e in trace.status_events if e[1] == "backup" and e[0] >= injected_at]
    result["obstacle"] = {"center": xy.tolist(), "size": dims.tolist(), "injected_sim_s": injected_at,
                          "injection_ack_sim_s": confirmed_at,
                          "visible_for_s": removed_at - injected_at, "injection_speed_mps": speed,
                          "min_center_to_barrier_m": min_gap, "costmap_updates": barrier_updates,
                          "contact_messages": contact_log.read_text().count("contact {"),
                          "contact_topic_advertised": "ignition.msgs.Contacts" in info.stdout,
                          "first_lethal_delay_s": occupied[0][0] - injected_at if occupied else None,
                          "backup_action_states": recovery, "baseline_lethal_cells": prior_lethal,
                          "first_stopped_delay_s": next((r[0] - injected_at for r in window if r[2] < 0.06), None)}
    if trace.check_zlio:
        from srm27_robot_description import load_geometry

        geometry = load_geometry()
        collision = geometry["collision"]
        half = np.asarray(geometry["chassis"]["size_xy"]) / 2
        # 这些工装场景锁定云台；按当前航向把底盘边界（加俯仰/横滚余量）投影到墙体坐标轴，避免把小陀螺包络半径误算成碰撞。
        clearance = []
        for row in window:
            a = abs(cos(row[4]))
            b = abs(sin(row[4]))
            tilt_padding = collision["overall_height"] * min(1.0, abs(row[8]) + abs(row[9]))
            world_half = np.array([a * half[0] + b * half[1], b * half[0] + a * half[1]])
            separation = abs(row[1] - xy) - dims / 2 - world_half - tilt_padding
            clearance.append(float(np.max(separation)))
        result["obstacle"]["robot_envelope_radius_m"] = collision["envelope_radius"]
        result["obstacle"]["min_footprint_separation_m"] = min(clearance, default=None)
    if detour:
        return
    # 同时直接通过 Action 服务端测试配置好的 BackUpFreeSpace 插件本身。
    start = trace.now
    start_xy = trace.xy
    goal = BackUp.Goal()
    goal.target.x = -0.60
    goal.speed = 0.20
    goal.time_allowance.sec = 5
    response = backup.send_goal_async(goal)
    trace.wait(response.done, 8, "BackUp response")
    handle = response.result()
    if not handle.accepted:
        raise RuntimeError("BackUp action rejected")
    future = handle.get_result_async()
    trace.wait(future.done, 30, "BackUp result")
    result["explicit_backup"] = {"status": future.result().status, "elapsed_s": trace.now - start,
                                 "start": start_xy.tolist(), "end": trace.xy.tolist(),
                                 "displacement_m": float(np.linalg.norm(trace.xy - start_xy))}
    result["post_backup_replan"] = navigate(trace, to_pose, NavigateToPose, [scene["start"]])


def processes():
    selected = ("srm27_behavior_server", "srm27_behavior_client", "controller_server",
                "planner_server", "bt_navigator", "ign gazebo")
    rows = {}
    for pid in Path("/proc").glob("[0-9]*"):
        try:
            args = (pid / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace")
            if not any(name in args.split()[0] or args.startswith(name) for name in selected):
                continue
            status = dict(line.split(":", 1) for line in (pid / "status").read_text().splitlines() if ":" in line)
            rows[pid.name] = {"name": args.split()[0].split("/")[-1],
                              "rss_kib": int(status["VmRSS"].split()[0]), "threads": int(status["Threads"])}
        except (IndexError, KeyError, OSError):
            continue
    return rows


def autonomous(trace, result, seconds):
    trace.wait(lambda: "srm27_behavior" in trace.status, 30, "behavior tree execution")
    trace.wait(lambda: 4 in trace.status["navigate_to_pose"].values(), 50, "first autonomous goal")
    start_wall = time.monotonic()
    start_sim = trace.now
    sampled = []
    lifecycle = {name: trace.node.create_client(GetState, trace.ns + name + "/get_state")
                 for name in ("controller_server", "planner_server", "bt_navigator", "behavior_server",
                              "map_server", "velocity_smoother")}
    while time.monotonic() - start_wall < seconds or trace.now - start_sim < 180:
        elapsed = time.monotonic() - start_wall
        if elapsed > 2 * seconds + 60:
            raise RuntimeError("autonomous patrol did not accumulate 180 seconds of simulation time")
        sample = {"wall_s": elapsed, "sim_s": trace.now - start_sim, "processes": processes(),
                  "lifecycle": {}, "nav_succeeded": list(trace.status["navigate_to_pose"].values()).count(4)}
        for name, service in lifecycle.items():
            f = service.call_async(GetState.Request())
            trace.wait(f.done, 5, f"{name} lifecycle state")
            sample["lifecycle"][name] = f.result().current_state.label
        sampled.append(sample)
        trace.event("autonomous_health", **sample)
        tick = time.monotonic() + 10
        trace.wait(lambda: time.monotonic() >= tick, 12, "patrol sampling interval")
        if elapsed > 480:
            raise RuntimeError("sim time did not progress sufficiently over the long run")
    result["duration_wall_s"] = time.monotonic() - start_wall
    result["duration_sim_s"] = trace.now - start_sim
    result["health"] = sampled
    result["patrol_motion"] = trace.segment(start_sim, trace.now)


def observe_passage(trace, section, origin=(0.0, 0.0), axis=(1.0, 0.0)):
    beam_start, beam_end, center_y, half_width = section
    rear_clearance = 0.30
    origin_side = 0
    beam_samples = 0
    for _, xy, *_ in trace.samples:
        dx, dy = xy - origin
        x = dx * axis[0] + dy * axis[1]
        y = dy * axis[0] - dx * axis[1]
        if abs(y - center_y) >= half_width:
            origin_side = 0
            beam_samples = 0
            continue
        side = -1 if x < beam_start - rear_clearance else (
            1 if x > beam_end + rear_clearance else 0)
        if side and origin_side and side != origin_side and beam_samples:
            return {"crossed": True, "direction": side, "beam_samples": beam_samples}
        if side:
            origin_side = side
            beam_samples = 0
        elif origin_side and beam_start <= x <= beam_end:
            beam_samples += 1
    return {"crossed": False, "direction": 0, "beam_samples": beam_samples}


def acceptance(result):
    def reached(leg):
        speed = leg["post_result_peak_speed_mps"]
        return (leg["outcome"] == GoalStatus.STATUS_SUCCEEDED and speed is not None and speed < 0.10
                and ("zlio" not in result or leg["goal_error_m"] <= 0.42))

    mode = result["mode"]
    if mode in ("spin", "narrow", "route"):
        checks = {"all_legs_reached_and_stopped": all(reached(leg) for leg in result["legs"])}
        if mode == "spin" and "zlio" in result:
            joint = result["gimbal_yaw_rate_radps"]
            chassis = result["commands"].get("cmd_vel_sim", {}).get("yaw_rate_radps", {})
            checks["gimbal_and_chassis_rotated"] = (
                abs(joint.get("median", 0.0)) > 0.5
                and max(abs(chassis.get("min", 0.0)), abs(chassis.get("max", 0.0))) > 1.0)
        if result["speed_limit_mps"] is not None:
            limits = result["observed_request_speed_limits_mps"]
            checks["planner_received_limit"] = bool(limits) and all(
                abs(limit - result["speed_limit_mps"]) < 1e-6 for limit in limits)
        if "limit_probe" in result:
            probe = result["limit_probe"]
            checks["blocked_corner_remained_outside_goal"] = (
                probe["outcome"] != GoalStatus.STATUS_SUCCEEDED
                and probe["post_result_peak_speed_mps"] is not None
                and probe["post_result_peak_speed_mps"] < 0.10)
        return checks
    if mode == "waypoints":
        change = result["preemption"]
        continuous = result["continuous"]
        checks = {"continuous_five_waypoints": reached(continuous)
                and ("zlio" not in result or continuous["intermediate_waypoints_visited_in_order"]
                     == len(continuous["points"]) - 1),
                "cancelled_at_cruise": change["cancel_speed_mps"] >= 2.0
                and change["old_action_status"] == GoalStatus.STATUS_CANCELED,
                "redirect_reached_and_stopped": reached(change["redirect"]),
                "received_new_epoch_trajectory": change["first_new_matched_version"] is not None}
        if "direct_preemption" in result:
            replacement = result["direct_preemption"]
            checks["new_click_preempted_active_goal"] = (
                replacement["old_status"] in (GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED)
                and replacement["matched_new_epoch"] and reached(replacement["new_goal"]))
        return checks
    if mode in ("detour", "obstacle"):
        obstacle = result["obstacle"]
        clearance = (obstacle["min_footprint_separation_m"] if "min_footprint_separation_m" in obstacle
                     else (obstacle["min_center_to_barrier_m"] or 0.0) - 0.33)
        safe_clearance = clearance is not None and clearance > 0.0 and obstacle["contact_messages"] == 0
        checks = {"staged_and_stopped": all(reached(leg) for leg in
                                           [*result["staging"], result["approach"]]),
                  "detected_in_costmap": obstacle["first_lethal_delay_s"] is not None}
        if mode == "detour":
            checks["bypassed_barrier_while_present"] = safe_clearance and reached(result["dynamic_navigation"])
        else:
            checks.update(
                stopped_before_barrier=safe_clearance and obstacle["first_stopped_delay_s"] is not None,
                bt_backup_succeeded=any(event[3] == GoalStatus.STATUS_SUCCEEDED
                                        for event in obstacle["backup_action_states"]),
                explicit_backup_succeeded=result["explicit_backup"]["status"] == GoalStatus.STATUS_SUCCEEDED,
                replanned_and_stopped=reached(result["dynamic_navigation"]) and reached(result["post_backup_replan"]),
            )
        return checks
    states = result["action_status"].get("navigate_to_pose", {})
    tree_states = result["action_status"].get("srm27_behavior", {})
    return {"patrol_completed_goals": states.get(GoalStatus.STATUS_SUCCEEDED, 0) >= 3,
            "no_aborted_patrol_goal": not states.get(GoalStatus.STATUS_ABORTED, 0),
            "patrol_tree_stayed_running": tree_states.get(GoalStatus.STATUS_EXECUTING) == 1
            and not tree_states.get(GoalStatus.STATUS_ABORTED, 0),
            "navigation_lifecycle_stayed_active": all(
                value == "active" for row in result["health"] for value in row["lifecycle"].values())}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("mode", choices=["spin", "waypoints", "obstacle", "detour", "narrow", "route", "autonomous"])
    parser.add_argument("output", type=Path)
    parser.add_argument("--seconds", type=float, default=200)
    parser.add_argument("--speed-limit", type=float)
    parser.add_argument("--probe-limit-point", action="store_true")
    parser.add_argument("--forbid-contact-with", metavar="MODEL", help="记录底盘与指定 Gazebo 模型的物理接触并判为失败")
    parser.add_argument("--start-spin-rate", type=float, help="实测轮速达到指定起旋状态后发点")
    parser.add_argument("--settle", type=float, default=0.0)
    parser.add_argument("--check-zlio", action="store_true")
    parser.add_argument("--require-backend", action="store_true", help="稳态组必须收到后端状态")
    parser.add_argument("--snapshot", type=Path, action="append", default=[], help="地图、车模或实际参数文件")
    parser.add_argument("--run-metadata", type=Path, help="场景种子、定位/初值、轨迹来源、渲染等 JSON")
    parser.add_argument("--goal", type=float, nargs=2, action="append")
    parser.add_argument("--route-timeout", type=float, default=34)
    parser.add_argument("--park-seconds", type=float, default=0.8)
    section_args = parser.add_mutually_exclusive_group()
    section_args.add_argument("--require-lane", type=int, help="按场景中从零开始的通道编号审计穿梁真值")
    section_args.add_argument("--require-passage", type=float, nargs=4,
                        metavar=("BEAM_X_MIN", "BEAM_X_MAX", "LANE_Y", "CENTER_TOLERANCE"),
                        help="route 模式同时要求 Gazebo 真值连续穿过指定梁下截面")
    args = parser.parse_args()
    if args.require_backend and not args.check_zlio:
        parser.error("--require-backend requires --check-zlio")
    if args.start_spin_rate is not None and not isfinite(args.start_spin_rate):
        parser.error("--start-spin-rate 必须为有限数值")
    if not isfinite(args.park_seconds) or args.park_seconds < 0.4:
        parser.error("--park-seconds must be finite and at least 0.4")
    if not isfinite(args.route_timeout) or args.route_timeout <= 0:
        parser.error("--route-timeout must be finite and positive")
    origin, axis = (0.0, 0.0), (1.0, 0.0)
    if args.require_lane is not None:
        lanes = yaml.safe_load((args.scene / "sim.yaml").read_text())["passage_model"]
        if not 0 <= args.require_lane < len(lanes):
            parser.error("--require-lane 超出场景通道范围")
        ax, ay, bx, by, width, _, _, start, end = lanes[args.require_lane]
        origin = (ax, ay)
        length = hypot(bx - ax, by - ay)
        axis = ((bx - ax) / length, (by - ay) / length)
        args.require_passage = (start, end, 0.0, width)
    if args.require_passage is not None:
        xmin, xmax, _, width = args.require_passage
        if (args.mode != "route" or not all(map(isfinite, args.require_passage))
                or xmin >= xmax or width <= 0.0):
            parser.error("--require-passage requires route mode and valid section dimensions")
    name = args.scene.parent.name
    # Explicit route goals do not require a canned patrol/obstacle fixture.
    routes = {} if args.mode == "route" else json.loads(
        Path(__file__).with_name("grid_stress_routes.json").read_text())[name]
    spawn_data = json.loads((args.scene / "goals.json").read_text())["spawn"]
    args.output.mkdir(parents=True, exist_ok=True)
    if args.run_metadata or args.snapshot or args.require_backend:
        from navigation_report import manifest
        (args.output / "manifest.json").write_text(json.dumps(manifest(args), default=str, indent=2))
    rclpy.init()
    ns = "/red_standard_robot1/"
    tf_remaps = ["--ros-args", "-r", "/tf:=" + ns + "tf", "-r", "/tf_static:=" + ns + "tf_static"]
    node = rclpy.create_node("grid_stress", cli_args=tf_remaps)
    trace = Trace(node, args.output, args.check_zlio)
    to_pose = ActionClient(node, NavigateToPose, trace.ns + "navigate_to_pose")
    through = ActionClient(node, NavigateThroughPoses, trace.ns + "navigate_through_poses")
    backup = ActionClient(node, BackUp, trace.ns + "backup")
    result = {"map": name, "mode": args.mode, "speed_limit_mps": args.speed_limit,
              "trace_start_monotonic": trace.start_wall}
    contact_monitor = None
    contact_path = args.output / "chassis-contacts.log"
    try:
        trace.wait(lambda: trace.truth is not None and trace.grid is not None
                   and trace.lidar["raw"] and to_pose.server_is_ready(),
                   90, "production Gazebo and Nav2 topics")
        wait_for_navigation_ready(node, trace.ns, trace.wait)
        if args.settle > 0.0:
            trace.elapsed(args.settle)
        if args.forbid_contact_with:
            topic = f"/world/default/model/{ns.strip('/')}/link/base_link/sensor/chassis_contact/contact"
            info = subprocess.check_output(["ign", "topic", "-i", "-t", topic], timeout=5, text=True)
            if "ignition.msgs.Contacts" not in info:
                raise RuntimeError(f"底盘接触传感器未发布 {topic}")
            with contact_path.open("wb") as stream:
                contact_monitor = subprocess.Popen(["stdbuf", "-oL", "ign", "topic", "-e", "-t", topic],
                                                   stdout=stream)
            trace.elapsed(0.5)
        if args.start_spin_rate is not None:
            trace.wait(lambda: trace.start_rotation_ready(args.start_spin_rate),
                       30, "measured chassis starting angular speed")
            result["initial_chassis_wz_radps"] = trace.wheel_motion[-1][2]
        result["initial"] = pose(trace.truth)
        if args.check_zlio:
            trace.wait(lambda: len(trace.map_poses) >= 3 and bool(trace.lio_frames), 15, "ZLIO map pose")
        if args.mode == "spin":
            result["legs"] = [navigate(trace, to_pose, NavigateToPose, [target]) for target in routes["spin"]]
        elif args.mode == "waypoints":
            waypoint_test(trace, to_pose, through, routes, result)
        elif args.mode in ("detour", "obstacle"):
            obstacle_test(trace, to_pose, backup, routes, [spawn_data["x"], spawn_data["y"]], result,
                          detour=args.mode == "detour")
        elif args.mode == "narrow":
            if args.speed_limit is not None:
                speed_pub = node.create_publisher(SpeedLimit, trace.ns + "speed_limit", 10)
                trace.wait(lambda: speed_pub.get_subscription_count() > 0, 10, "Nav2 speed limit subscriber")
                limit = SpeedLimit()
                limit.speed_limit = args.speed_limit
                speed_pub.publish(limit)
                trace.elapsed(0.4)
            result["legs"] = [navigate(trace, to_pose, NavigateToPose, [target]) for target in routes["narrow"]]
            if args.probe_limit_point:
                point = routes["corner_limit"]
                result["limit_probe"] = navigate(trace, to_pose, NavigateToPose, [point], timeout=14)
                result["limit_probe"]["goal_cell_center_clearance_m"] = trace.distance(point)
        elif args.mode == "route":
            if not args.goal:
                raise RuntimeError("route mode requires at least one --goal X Y")
            result["legs"] = [navigate(trace, to_pose, NavigateToPose, [target],
                                       timeout=args.route_timeout, park_seconds=args.park_seconds)
                              for target in args.goal]
        else:
            autonomous(trace, result, args.seconds)
    except (RuntimeError, subprocess.SubprocessError) as error:
        result["error"] = str(error)
    finally:
        result.update(trace.summary())
        result["checks"] = acceptance(result) if "error" not in result else {}
        if contact_monitor:
            listening = contact_monitor.poll() is None
            if listening:
                contact_monitor.terminate()
            contact_monitor.wait(timeout=5)
            prefix = f'name: "{args.forbid_contact_with}::'.encode()
            with contact_path.open("rb") as stream:
                contacts = sum(prefix in line for line in stream)
            result["chassis_contact"] = {"model": args.forbid_contact_with, "samples": contacts}
            result["checks"]["no_contact_with_model"] = listening and contacts == 0 and "error" not in result
        if args.require_passage is not None:
            result["passage"] = observe_passage(trace, args.require_passage, origin, axis)
            if "error" not in result:
                result["checks"]["physically_crossed_passage"] = result["passage"]["crossed"]
        if args.check_zlio and result["checks"]:
            if args.require_backend or trace.localization_states:
                result["checks"]["backend_stayed_localized"] = (
                    bool(trace.localization_states) and trace.localization_latest == "NORMAL"
                    and trace.localization_states["LOST"] == 0)
            zlio = result["zlio"]
            result["checks"]["zlio_stayed_live"] = (
                len(zlio["epochs"]) == 1 and not zlio["faults"] and zlio["lidar_updates"] > 0
                and zlio["frame"]["gap_s"].get("max", float("inf")) < 0.5)
            result["checks"]["localized_with_lidar"] = (
                zlio["xy_error_m"].get("p95", float("inf")) <= 0.15
                and set(zlio["truth_subscribers"]) == {node.get_name()})
        trace.tf_listener.unregister()
        trace.stream.close()
        (args.output / "result.json").write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
        node.destroy_node()
        rclpy.shutdown()
    return 0 if result["checks"] and all(result["checks"].values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
