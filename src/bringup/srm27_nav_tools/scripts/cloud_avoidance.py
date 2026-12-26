#!/usr/bin/env python3
"""Short-range point cloud guard upstream of the fakeyaw transform."""
import json
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from srm27_minco_interfaces.msg import PassageState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from cloud_motion import FloorMap, detect, protect


def seconds(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


class CloudAvoidance(Node):
    def __init__(self):
        super().__init__('cloud_avoidance')
        self.field = None
        self.position = None
        self.transform = None
        self.obstacles = []
        self.recent = []
        self.scan_stamp = self.pose_stamp = -math.inf
        self.committed = False
        self.output = self.create_publisher(Twist, 'output', 1)
        self.report = self.create_publisher(String, 'dynamic_tracks', 1)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(TFMessage, 'tf', self.on_transform, qos_profile_sensor_data)
        self.create_subscription(TFMessage, 'tf_static', self.on_transform, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(PassageState, 'passage/state', self.on_passage, 1)
        self.create_subscription(Odometry, 'odometry', self.on_pose, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, 'sensor_scan', self.on_cloud, qos_profile_sensor_data)
        self.create_subscription(Twist, 'cmd_vel_before_avoidance', self.on_command, 1)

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
            self.position = np.array([p.x, p.y])
            self.pose_stamp = seconds(msg.header.stamp)

    def on_cloud(self, msg):
        if self.field is None or self.position is None or self.transform is None:
            return
        if (msg.header.frame_id != 'odom' or msg.is_bigendian or
                [(f.name, f.offset, f.datatype) for f in msg.fields[:3]] !=
                [('x', 0, 7), ('y', 4, 7), ('z', 8, 7)]):
            return
        stamp = seconds(msg.header.stamp)
        if stamp < self.scan_stamp - .5:
            self.recent.clear()
            self.scan_stamp = -math.inf
        if stamp <= self.scan_stamp or abs(stamp - self.pose_stamp) > .2:
            return
        self.field.set_transform(*self.transform)
        xyz = np.ndarray((msg.height, msg.width, 3), dtype='<f4', buffer=msg.data,
                         strides=(msg.row_step, msg.point_step, 4)).reshape(-1, 3)
        measured = detect(xyz, self.position, self.field)
        self.recent = [(t, p) for t, p in self.recent if stamp - t < .38 and
                       all(np.linalg.norm(p - q) > .35 for q in measured)]
        self.recent.extend((stamp, p) for p in measured)
        self.obstacles = [p for t, p in self.recent]
        self.scan_stamp = stamp
        self.report.publish(String(data=json.dumps({
            't': stamp, 'frame': 'odom', 'xy': [p.tolist() for p in measured]})))

    def on_command(self, msg):
        now = self.get_clock().now().nanoseconds * 1.e-9
        if not (-.05 <= now - self.scan_stamp <= .25 and -.05 <= now - self.pose_stamp <= .25):
            self.output.publish(Twist())
            return
        # The narrow passage executor owns its swept rectangular footprint.
        if not self.committed:
            command = np.array([msg.linear.x, msg.linear.y])
            safe = protect(command, self.position, self.obstacles, self.field)
            msg.linear.x, msg.linear.y = map(float, safe)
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
