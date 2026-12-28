#!/usr/bin/env python3
"""Short-range point cloud guard upstream of the fakeyaw transform."""
import json
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from srm27_minco_interfaces.msg import MovingObstacle, PassageState, VelocityField
from std_msgs.msg import String, UInt64
from visualization_msgs.msg import Marker, MarkerArray
from tf2_msgs.msg import TFMessage

from cloud_motion import FloorMap, Tracker, detect, protect, velocity_field


def seconds(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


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
        self.velocity = np.zeros(2)
        self.previous = np.zeros(2)
        self.scan_stamp = self.pose_stamp = -math.inf
        self.committed = False
        self.output = self.create_publisher(Twist, 'output', 1)
        self.report = self.create_publisher(String, 'dynamic_tracks', 1)
        self.motion = self.create_publisher(VelocityField, 'dynamic_velocity_field', 1)
        self.markers = self.create_publisher(MarkerArray, 'dynamic_track_markers', 1)
        self.create_subscription(UInt64, 'zlio_bridge/epoch', self.on_epoch, 1)
        self.create_subscription(String, 'backend_node/localization_state', self.on_state,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(OccupancyGrid, 'map', self.on_map, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(TFMessage, 'tf', self.on_transform, qos_profile_sensor_data)
        self.create_subscription(TFMessage, 'tf_static', self.on_transform, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(PassageState, 'passage/state', self.on_passage, 1)
        self.create_subscription(Odometry, 'odometry', self.on_pose, qos_profile_sensor_data)
        # On slopes, absolute odom Z does not measure clearance above the floor.
        # The single-scan terrain layer already attaches ground-relative height.
        self.terrain_heights = self.declare_parameter('terrain_heights', False).value
        topic = 'terrain_map' if self.terrain_heights else 'sensor_scan'
        self.create_subscription(PointCloud2, topic, self.on_cloud, qos_profile_sensor_data)
        self.create_subscription(Twist, 'cmd_vel_before_avoidance', self.on_command, 1)

    def reset(self):
        self.tracker = Tracker()
        self.sources = {}
        self.position = None
        self.scan_stamp = self.pose_stamp = -math.inf
        self.previous = np.zeros(2)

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
        self.committed = msg.committed or msg.under_beam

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
        measured = detect(xyz, self.position, self.field)
        self.tracker.update(stamp, measured)
        self.scan_stamp = stamp
        self.sources = velocity_field(self.tracker.tracks, stamp)
        snapshot = VelocityField(header=msg.header, epoch=self.epoch)
        for uid, source in self.sources.items():
            snapshot.obstacles.append(MovingObstacle(
                id=uid, x=float(source.centre[0]), y=float(source.centre[1]),
                vx=float(source.velocity[0]), vy=float(source.velocity[1]),
                radius=source.radius, confidence=source.confidence, age=source.age))
        self.motion.publish(snapshot)
        tracks = [{'id': tr.uid, 'p': tr.forecast(stamp).tolist(), 'v': tr.velocity.tolist(),
                   'age': stamp - tr.stamp, 'confidence': tr.confidence(stamp),
                   'moving': tr.uid in self.sources}
                  for tr in self.tracker.tracks]
        self.report.publish(String(data=json.dumps({
            't': stamp, 'frame': 'odom', 'epoch': self.epoch, 'tracks': tracks,
            'xy': [p.tolist() for p in measured]})))
        if self.markers.get_subscription_count():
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

    def on_command(self, msg):
        now = self.get_clock().now().nanoseconds * 1.e-9
        if (not self.trusted or not -.05 <= now - self.scan_stamp <= .25
                or not -.05 <= now - self.pose_stamp <= .25):
            self.previous = np.zeros(2)
            self.output.publish(Twist())
            return
        # The narrow passage executor owns its swept rectangular footprint.
        if not self.committed:
            command = np.array([msg.linear.x, msg.linear.y])
            position = self.position + self.velocity * max(0., now - self.pose_stamp)
            safe = protect(command, position, self.tracker.tracks, self.field, now,
                           self.velocity, self.previous, scan_stamp=self.scan_stamp,
                           sources=self.sources, yield_on_turn=self.yield_on_turn)
            self.previous = safe
            msg.linear.x, msg.linear.y = map(float, safe)
        else:
            self.previous = np.zeros(2)
        self.output.publish(msg)


def main():
    rclpy.init()
    node = CloudAvoidance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
