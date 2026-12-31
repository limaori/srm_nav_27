#!/usr/bin/env python3
"""Short-range point cloud guard upstream of the fakeyaw transform."""
import json
import math
import time
from collections import deque
from functools import partial

import numpy as np
import rclpy
import yaml
from srm27_robot_description import load_geometry, sim_control
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from rclpy.qos_event import PublisherEventCallbacks, SubscriptionEventCallbacks
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from srm27_minco_interfaces.msg import (
    MincoPathRequest, MincoTrajectory, MovingObstacle, PassageState, VelocityField,
)
from std_msgs.msg import String, UInt64
from visualization_msgs.msg import Marker, MarkerArray
from tf2_msgs.msg import TFMessage

from cloud_motion import FlatFloor, FloorMap, Tracker, detect, velocity_field
from predictive_guard import PredictiveGuard
from srm_speed_limits import merge_params_files


def seconds(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


def guard_profile(config_path, model, posture, simulation, scene_path='', speed_limits='auto'):
    """Read the same MPC clock and safety settings as the launch chain."""
    # Simulation uses the physical drive limit from the model. Real runs
    # can override the controller's acceleration in a separate speed profile.
    config = merge_params_files(config_path, '' if simulation else speed_limits).merged
    controller = config['controller_server']['ros__parameters']
    follow = controller['FollowPath']
    scene = {}
    if simulation and scene_path:
        with open(scene_path, encoding='utf-8') as stream:
            scene = yaml.safe_load(stream) or {}
    overrides = scene.get('navigation_overrides', {}).get('controller_server', {}).get('ros__parameters', {})
    checker = {**controller['general_goal_checker'], **overrides.get('general_goal_checker', {})}
    local = overrides.get('FollowPath', {})
    safety = {**follow['safety'], **local.get('safety', {})}
    mpc = {**follow['mpc'], **local.get('mpc', {})}
    geometry = load_geometry(model=model, dongshao_mode=posture, real=not simulation)
    radius = geometry['collision']['envelope_radius']
    if simulation:
        control = sim_control(geometry)
        accel = scene.get('velocity', {}).get('max_drive_acceleration', control['sim_max_drive_acceleration'])
        delay = control['sim_actuation_delay']
        reaction = control['sim_reaction_margin']
        brake = control['sim_braking_deceleration']
        clearance = (scene.get('navigation_clearance_radius', safety['robot_radius']) +
                     scene.get('navigation_clearance_margin', safety.get('clearance_margin', 0.)))
    else:
        real = config.get('real_robot_geometry', {}).get('ros__parameters', {})
        override = real.get(model, {}).get(posture, {})
        radius = override.get('robot_radius', radius)
        footprint = override or safety
        clearance = footprint['robot_radius'] + footprint.get('clearance_margin', 0.)
        accel = follow['limits']['max_linear_accel']
        delay = safety['reaction_latency']
        reaction = .10
        brake = safety['braking_deceleration']
    level_arena = (simulation and scene.get('world') == 'rmul_2027' and
                   model == 'dongshao' and posture == 'normal')
    return dict(goal_tolerance=float(checker['xy_goal_tolerance']),
                path_request_topic=local.get('path_request_topic', follow.get(
                    'path_request_topic', 'planning/follow_path')),
                trajectory_topic=local.get('trajectory_topic', follow.get(
                    'trajectory_topic', 'planning/minco_trajectory')),
                floor_lidar=geometry['lidar'] if level_arena else None,
                envelope_radius=float(radius), static_clearance=float(clearance),
                drive_acceleration=float(accel), braking_deceleration=float(brake), actuation_delay=float(delay),
                reaction_margin=float(reaction), prediction_dt=float(mpc['prediction_dt']))


class CloudAvoidance(Node):
    def __init__(self):
        super().__init__('cloud_avoidance')
        self.field = None
        self.position = None
        self.transform = None
        self.tracker = Tracker()
        self.sources = {}
        self.epoch = 0
        self.trusted = True
        self.yield_on_turn = self.declare_parameter("yield_on_turn", False).value
        profile = {}
        config = self.declare_parameter('controller_config', '').value
        if config:
            profile = guard_profile(config, self.declare_parameter('robot_model', 'dongshao').value,
                                    self.declare_parameter('dongshao_mode', 'normal').value,
                                    self.declare_parameter('simulation_profile', False).value,
                                    self.declare_parameter('scene_config', '').value,
                                    self.declare_parameter('speed_limits_file', 'auto').value)

        def setting(key, default):
            return self.declare_parameter(key, profile.get(key, default)).value

        self.goal_tolerance = setting('goal_tolerance', .40)
        if not math.isfinite(self.goal_tolerance) or self.goal_tolerance <= 0.:
            raise ValueError('goal_tolerance must be finite and positive')
        self.endpoint = None
        self.clear_reference()
        self.guard = PredictiveGuard(
            radius=setting('envelope_radius', .433),
            clearance=setting('static_clearance', .448), brake=setting('braking_deceleration', 4.949),
            delay=setting('actuation_delay', .05), reaction=setting('reaction_margin', .10),
            dt=setting('prediction_dt', .02), accel=setting('drive_acceleration', 10.),
            arena=bool(profile.get('floor_lidar')),
            supervise=self.declare_parameter('minco_avoidance', False).value)
        strategy = 'MINCO 轨迹绕行 + 点云保护' if self.guard.supervise else '速度预测保护'
        self.get_logger().info(f'动态避障策略 {strategy}，包络 {self.guard.radius:.3f} m，'
                               f'加速 {self.guard.accel:.3f} m/s²，制动 {self.guard.brake:.3f} m/s²，'
                               f'MPC 步长 {self.guard.dt:.3f} s')
        self.command_stamp = -math.inf
        self.velocity = np.zeros(2)
        self.previous = np.zeros(2)
        self.scan_stamp = self.pose_stamp = -math.inf
        self.scan_stats = {}
        self.committed = False
        # Humble installs one incompatible-QoS warning handler per endpoint.
        # Each handler is polled on every /clock tick, even without traffic.
        # The simulation graph has fixed QoS profiles. Keep all defaults on hardware.
        subscribe, publish = self.create_subscription, self.create_publisher
        if profile.get('floor_lidar'):
            subscribe = partial(
                subscribe, event_callbacks=SubscriptionEventCallbacks(use_default_callbacks=False))
            publish = partial(publish, event_callbacks=PublisherEventCallbacks(use_default_callbacks=False))
        self.output = publish(Twist, 'output', 1)
        self.status = publish(String, 'avoidance/status', 1)
        subscribe(Path, 'plan', self.on_plan, qos_profile_sensor_data)
        subscribe(Path, 'FollowPath/mpc_prediction', self.on_prediction, qos_profile_sensor_data)
        self.report = publish(String, 'dynamic_tracks', 1)
        self.motion = publish(VelocityField, 'dynamic_velocity_field', 1)
        self.markers = publish(MarkerArray, 'dynamic_track_markers', 1)
        subscribe(UInt64, 'zlio_bridge/epoch', self.on_epoch, 1)
        subscribe(String, 'backend_node/localization_state', self.on_state,
                  QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        subscribe(OccupancyGrid, 'map', self.on_map, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        subscribe(TFMessage, 'tf', self.on_transform, qos_profile_sensor_data)
        subscribe(TFMessage, 'tf_static', self.on_transform, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        subscribe(PassageState, 'passage/state', self.on_passage, 1)
        subscribe(Odometry, 'odometry', self.on_pose, qos_profile_sensor_data)
        # On slopes, absolute odom Z does not measure clearance above the floor.
        # The single-scan terrain layer already attaches ground-relative height.
        self.terrain_heights = self.declare_parameter('terrain_heights', False).value
        lidar = profile.get('floor_lidar')
        self.floor = FlatFloor(lidar) if lidar and not self.terrain_heights else None
        if self.guard.supervise:
            subscribe(MincoPathRequest, profile.get('path_request_topic', 'planning/follow_path'),
                      self.on_request_bytes, 1, raw=True)
            subscribe(MincoTrajectory, profile.get('trajectory_topic', 'planning/minco_trajectory'),
                      self.on_trajectory, 1)
        self.planes = deque(maxlen=6)
        if self.floor:
            subscribe(Odometry, 'lidar_odometry', self.on_lidar, qos_profile_sensor_data)
        topic = 'terrain_map' if self.terrain_heights else 'sensor_scan'
        subscribe(PointCloud2, topic, self.on_cloud, qos_profile_sensor_data)
        subscribe(Twist, 'cmd_vel_before_avoidance', self.on_command, 1)

    def reset(self):
        self.planes.clear()
        self.endpoint = None
        self.clear_reference()
        self.guard.reset()
        self.command_stamp = -math.inf
        self.velocity = np.zeros(2)
        self.tracker = Tracker()
        self.sources = {}
        self.position = None
        self.scan_stamp = self.pose_stamp = -math.inf
        self.scan_stats = {}
        self.previous = np.zeros(2)

    def on_plan(self, msg):
        self.endpoint = None
        self.clear_reference()
        if not self.trusted or not msg.poses or msg.header.frame_id not in ('map', 'odom'):
            return
        last = msg.poses[-1]
        if last.header.frame_id not in ('', msg.header.frame_id):
            return
        p = last.pose.position
        if math.isfinite(p.x) and math.isfinite(p.y):
            self.endpoint = (seconds(msg.header.stamp), msg.header.frame_id, np.array([p.x, p.y]))

    def goal_odom(self, now):
        if self.endpoint is None:
            return None
        stamp, frame, point = self.endpoint
        if not -.05 <= now - stamp <= 2.:
            return None
        if frame == 'odom':
            return point
        if self.transform is None:
            return None
        x, y, yaw = self.transform
        c, s = math.cos(yaw), math.sin(yaw)
        return np.array([[c, s], [-s, c]]) @ (point - [x, y])

    def clear_reference(self):
        self.request_bytes = None
        self.request = None
        self.route = None
        self.route_stamp = -math.inf
        self.route_plan_stamp = -math.inf
        self.route_source = None
        self.trajectory = None
        self.trajectory_stamp = -math.inf

    def on_request_bytes(self, data):
        # FollowPath refreshes the active request at 10 Hz. Only skip parsing
        # if the complete serialized request (including frames, plan stamp,
        # versions, poses and limits) is identical to the last valid one.
        if (self.route is not None and not self.committed and self.trusted
                and self.position is not None and data == self.request_bytes):
            self.route_stamp = self.pose_stamp
            return
        self.on_request(deserialize_message(data, MincoPathRequest), data)

    def on_request(self, msg, data=None):
        if (self.committed or not self.trusted or self.position is None or
                not msg.goal_epoch or len(msg.path.poses) < 2 or
                msg.path.header.frame_id not in ('map', 'odom')):
            self.clear_reference()
            return
        # A single reliable writer refreshes the active request even if the
        # global plan hasn't changed. Version numbers are opaque identifiers.
        key = (msg.path_version, msg.goal_epoch)
        stamp = seconds(msg.path.header.stamp)
        if stamp < self.route_plan_stamp:
            return
        if key != self.request:
            self.clear_reference()
            self.request = key
        self.request_bytes = None
        self.route = None
        self.route_stamp = self.pose_stamp
        self.route_plan_stamp = stamp
        frame = msg.path.header.frame_id
        poses = msg.path.poses
        if len(poses) > 2048 or any(p.header.frame_id not in ('', frame) for p in poses):
            return
        points = np.array([(p.pose.position.x, p.pose.position.y) for p in poses])
        if not np.isfinite(points).all() or np.max(np.abs(points)) > 1.e6:
            return
        if self.route_source is not None:
            old_frame, old_xy = self.route_source
            if (old_frame != frame or old_xy.shape != points.shape
                    or np.any(np.linalg.norm(old_xy - points, axis=1) >= 1.e-5)):
                return
        else:
            self.route_source = frame, points
        if not np.any(np.linalg.norm(np.diff(points, axis=0), axis=1) > 1.e-5):
            return
        self.route = self.route_source
        self.request_bytes = data

    def on_trajectory(self, msg):
        if self.request != (msg.path_version, msg.goal_epoch):
            return
        stamp, expiry = seconds(msg.header.stamp), seconds(msg.valid_until)
        if (stamp < self.trajectory_stamp or abs(stamp - self.pose_stamp) > .30 or
                (self.endpoint is not None and stamp < self.endpoint[0])):
            return
        self.trajectory_stamp = stamp
        self.trajectory = None
        goal = msg.terminal_reason == 'global_goal'
        if (self.committed or not self.trusted or self.position is None
                or msg.header.frame_id != 'odom'
                or not 2 <= len(msg.t) == len(msg.x) == len(msg.y) == len(msg.vx) == len(msg.vy) <= 500
                or not np.isfinite([stamp, expiry, msg.duration, msg.terminal_speed]).all()
                or expiry <= stamp or msg.terminal_reason not in ('global_goal', 'planning_horizon')
                or goal != msg.terminal_is_global_goal or goal != msg.terminal_requires_stop):
            return
        times = np.asarray(msg.t)
        points = np.column_stack((msg.x, msg.y))
        velocity = np.column_stack((msg.vx, msg.vy))
        dt = np.diff(times)
        if (times[0] != 0. or abs(times[-1] - msg.duration) > 1.e-6
                or not np.isfinite(times).all() or not np.isfinite(points).all()
                or not np.isfinite(velocity).all() or np.any(dt <= 0.)
                or np.any(np.linalg.norm(velocity, axis=1) > 6.)
                or np.any(np.linalg.norm(np.diff(points, axis=0), axis=1) > 6.*dt + 1.e-6)
                or (goal and (abs(msg.terminal_speed) > 1.e-6 or np.linalg.norm(velocity[-1]) > .03))):
            return
        # A delayed reference may still have a valid timestamp but belong to
        # a pose before a localization correction or a major evasive turn.
        age = self.pose_stamp - stamp
        expected = np.array([np.interp(age, times, axis) for axis in points.T])
        if np.linalg.norm(expected - self.position) > .35 + 6.*max(0., -age):
            return
        if times[-1] >= .4:
            self.trajectory = stamp, expiry, times, points

    def active_trajectory(self, now):
        if (self.trajectory is None or self.committed or not self.trusted or
                self.route is None or not -.025 <= now - self.route_stamp <= .25):
            return None
        stamp, expiry, times, points = self.trajectory
        age = now - stamp
        if not -.025 <= age <= .16 or now > expiry:
            return None
        return max(0., age), times, points

    def on_prediction(self, msg):
        if self.committed or not self.trusted or self.position is None:
            return
        stamp = seconds(msg.header.stamp)
        if (msg.header.frame_id != 'odom' or not 4 <= len(msg.poses) <= 300
                or abs(stamp - self.pose_stamp) > .30
                or any(p.header.frame_id not in ('', 'odom') for p in msg.poses)):
            self.guard.predict(None, stamp)
            return
        # The controller stamps the entire Path once. Time advances by
        # prediction_dt per column, including the initial state at index 0.
        points = np.array([(p.pose.position.x, p.pose.position.y) for p in msg.poses])
        self.guard.predict(points, stamp)

    def on_state(self, msg):
        # Only the backend publishes this latched status. If disabled, use
        # the regular scan and pose freshness checks.
        fields = msg.data.split(';')
        trusted = 'pose_trusted=true' in fields and 'tf_frozen=false' in fields
        if trusted != self.trusted:
            # A corrected map transform invalidates old object associations even
            # when the frontend epoch has not changed.
            self.reset()
            self.transform = None
            self.output.publish(Twist())
        self.trusted = trusted

    def on_epoch(self, msg):
        if msg.data != self.epoch:
            self.reset()
            self.output.publish(Twist())
        self.epoch = msg.data

    def on_map(self, msg):
        p = msg.info.origin.position
        grid = np.asarray(msg.data).reshape(msg.info.height, msg.info.width)
        self.field = FloorMap(grid, msg.info.resolution, [p.x, p.y])

    def on_transform(self, msg):
        for tf in msg.transforms:
            if tf.child_frame_id == 'odom' and tf.header.frame_id == 'map':
                p = tf.transform.translation
                q = tf.transform.rotation
                self.transform = p.x, p.y, math.atan2(2 * (q.w*q.z + q.x*q.y),
                                                     1 - 2 * (q.y*q.y + q.z*q.z))

    def on_passage(self, msg):
        committed = msg.committed or msg.under_beam
        if self.committed != committed:
            self.planes.clear()
            self.guard.release()
            self.guard.predict(None, 0.)
            self.clear_reference()
            self.previous = np.zeros(2)
        self.committed = committed

    def on_pose(self, msg):
        if msg.header.frame_id == 'odom':
            p = msg.pose.pose.position
            stamp = seconds(msg.header.stamp)
            if stamp < self.pose_stamp - .5:
                self.reset()
            if stamp <= self.pose_stamp:
                return
            self.position = np.array([p.x, p.y])
            self.pose_stamp = stamp
            q = msg.pose.pose.orientation
            c, s = 1 - 2*(q.y*q.y + q.z*q.z), 2*(q.w*q.z + q.x*q.y)
            v = msg.twist.twist.linear
            self.velocity = np.array([c*v.x - s*v.y, s*v.x + c*v.y])
            if not np.isfinite([*self.position, *self.velocity]).all():
                self.reset()

    def on_lidar(self, msg):
        if (not self.trusted or self.committed or msg.header.frame_id != 'odom'
                or msg.child_frame_id != self.floor.frame):
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        plane = self.floor.plane([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])
        self.planes.append((msg.header.stamp, plane))

    def on_cloud(self, msg):
        if not self.trusted or self.field is None or self.position is None or self.transform is None:
            return
        if (msg.header.frame_id != 'odom' or msg.is_bigendian or
                [(f.name, f.offset, f.datatype) for f in msg.fields[:3]] !=
                [('x', 0, 7), ('y', 4, 7), ('z', 8, 7)]):
            return
        stamp = seconds(msg.header.stamp)
        if stamp <= self.scan_stamp or abs(stamp - self.pose_stamp) > .2:
            return
        self.field.set_transform(*self.transform)
        xyz = np.ndarray((msg.height, msg.width, 3), dtype='<f4', buffer=msg.data,
                         strides=(msg.row_step, msg.point_step, 4)).reshape(-1, 3)
        if self.terrain_heights and len(xyz):
            offset = next((f.offset for f in msg.fields if f.name == 'intensity'
                           and f.datatype == 7 and f.count == 1), None)
            if offset is None or offset + 4 > msg.point_step:
                return
            xyz = xyz.copy()
            xyz[:, 2] = np.ndarray((msg.height, msg.width), dtype='<f4', buffer=msg.data,
                                   strides=(msg.row_step, msg.point_step), offset=offset).ravel()
        started = time.perf_counter()
        # Use exact ROS stamps. A late pose must not delay this scan or
        # supply an obsolete plane after a turn or a localization reset.
        stats = {}
        plane = None
        if self.floor and not self.committed:
            for stamp_msg, candidate in reversed(self.planes):
                if stamp_msg == msg.header.stamp:
                    plane = candidate
                    break
            stats.update(floor_matched=plane is not None, floor_support=0)
        measured = detect(xyz, self.position, self.field, plane=plane, stats=stats)
        detected = time.perf_counter()
        self.tracker.update(stamp, measured)
        self.guard.observe(self.tracker.tracks)
        self.scan_stamp = stamp
        self.sources = velocity_field(self.tracker.tracks, stamp,
                                      static_map=self.field if self.guard.supervise else None)
        self.scan_stats = dict(stats, scan_t=stamp, scan_points=len(xyz), detections=len(measured),
                               detection_ms=(detected-started)*1000.,
                               tracking_ms=(time.perf_counter()-detected)*1000.)
        snapshot = VelocityField(header=msg.header, epoch=self.epoch)
        for uid, source in self.sources.items():
            snapshot.obstacles.append(MovingObstacle(
                id=uid, x=float(source.centre[0]), y=float(source.centre[1]),
                vx=float(source.velocity[0]), vy=float(source.velocity[1]),
                radius=source.radius, confidence=source.confidence, age=source.age))
        self.motion.publish(snapshot)
        report = self.report.get_subscription_count()
        markers = self.markers.get_subscription_count()
        if not (report or markers):
            return
        tracks = [{'id': tr.uid, 'p': tr.forecast(stamp).tolist(), 'v': tr.velocity.tolist(),
                   'age': stamp - tr.stamp, 'confidence': tr.confidence(stamp),
                   'moving': tr.uid in self.sources}
                  for tr in self.tracker.tracks]
        if report:
            self.report.publish(String(data=json.dumps({
                't': stamp, 'frame': 'odom', 'epoch': self.epoch, 'tracks': tracks,
                'xy': [p.tolist() for p in measured]})))
        if markers:
            self.draw(msg.header, tracks)

    def draw(self, header, tracks):
        # Replace the whole display even for an empty scan or a stopped
        # target. Never draw an occluded extrapolation as an observation.
        markers = MarkerArray(markers=[Marker(header=header, action=Marker.DELETEALL)])
        for tr in tracks:
            if tr['age'] != 0.:
                continue
            x, y = tr['p']
            vx, vy = tr['v']
            centre = Point(x=x, y=y, z=.22)
            for kind in (Marker.CYLINDER, Marker.ARROW):
                m = Marker(header=header, ns=str(kind), id=tr['id'], type=kind)
                m.pose.orientation.w = 1.
                m.color.r, m.color.g = 1., .55
                m.color.a = .28 + .45 * tr['confidence']
                if kind == Marker.CYLINDER:
                    m.pose.position = centre
                    m.scale.x = m.scale.y = .55
                    m.scale.z = .10
                elif tr['moving']:
                    m.points = [centre, Point(x=x+.42*vx, y=y+.42*vy, z=.22)]
                    m.scale.x, m.scale.y, m.scale.z = .055, .14, .14
                    m.color.g = .12
                else:
                    continue
                markers.markers.append(m)
        self.markers.publish(markers)

    @staticmethod
    def check_output(safe, speed):
        if not np.isfinite(safe).all() or np.linalg.norm(safe) > speed + 1.e-8:
            raise ValueError('invalid guard output')
        return safe

    def on_command(self, msg):
        started = time.monotonic()
        now = self.get_clock().now().nanoseconds * 1.e-9
        if now < self.command_stamp:
            self.reset()
        self.command_stamp = now
        command = np.array([msg.linear.x, msg.linear.y])
        speed = math.hypot(*command)
        info = dict(mode=self.guard.mode, input=speed if math.isfinite(speed) else None)
        if not self.trusted:
            reason = 'localization'
        elif not math.isfinite(speed) or not math.isfinite(msg.angular.z):
            reason = 'invalid'
        elif not -.05 <= now - self.scan_stamp <= .25:
            reason = 'scan'
        elif not -.05 <= now - self.pose_stamp <= .25:
            reason = 'pose'
        else:
            reason = None

        if reason or self.committed:
            # Stale sensors always stop. Otherwise only the narrow passage
            # executor can command motion under the beam.
            self.previous = np.zeros(2)
            self.guard.release()
            if reason:
                msg = Twist()
            info.update(reason=reason or 'passage', output=0. if reason else speed)
        else:
            position = self.position + self.velocity * max(0., now - self.pose_stamp)
            options = dict(scan_stamp=self.scan_stamp, sources=self.sources,
                           yield_on_turn=self.yield_on_turn)
            try:
                safe, info = self.guard.choose(
                    command, position, self.tracker.tracks, self.field, now, self.velocity, self.previous,
                    goal=None if self.guard.supervise else self.goal_odom(now),
                    tolerance=self.goal_tolerance,
                    trajectory=self.active_trajectory(now) if self.guard.supervise else None,
                    **options)
                self.check_output(safe, speed)
            except (ArithmeticError, ValueError, IndexError) as error:
                self.get_logger().error(f'避障计算异常 {error}', throttle_duration_sec=2.)
                self.guard.reset()
                safe = np.zeros(2)
                info = dict(mode=self.guard.mode, reason='error', input=speed,
                            output=float(np.linalg.norm(safe)))
            elapsed = time.monotonic() - started
            info['decision_ms'] = elapsed*1000.
            if elapsed > .020:
                # Never execute a prediction which outlived a control cycle.
                safe = np.zeros(2)
                self.guard.release()
                info.update(reason='deadline', output=0., forward=0.)
            self.previous = safe
            msg.linear.x, msg.linear.y = map(float, safe)
        self.output.publish(msg)
        if self.status.get_subscription_count():
            info.update(self.scan_stats, t=now, epoch=self.epoch, minco_avoidance=self.guard.supervise,
                        input_xy=command.tolist() if math.isfinite(speed) else None,
                        output_xy=[msg.linear.x, msg.linear.y],
                        measured=float(np.linalg.norm(self.velocity))
                        if self.position is not None else None,
                        elapsed_ms=(time.monotonic()-started)*1000.)
            self.status.publish(String(data=json.dumps(info, allow_nan=False)))


def main():
    rclpy.init()
    node = CloudAvoidance()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
