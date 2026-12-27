#!/usr/bin/env python3
"""Check that each terrain obstacle is an actual return from its stamped scan."""
import argparse
from collections import OrderedDict
import json
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2


def point_keys(msg, obstacles):
    fields = {f.name: f.offset for f in msg.fields}
    if msg.is_bigendian or [fields[n] for n in ('x', 'y', 'z')] != [0, 4, 8]:
        raise ValueError('Expected little endian XYZ float32')
    if not msg.width:
        return set()
    shape = (msg.height, msg.width)
    strides = (msg.row_step, msg.point_step)
    # sampleScanVoxels selects real returns, never interpolated centroids.
    xyz = np.ndarray(shape, dtype='S12', buffer=msg.data, strides=strides)
    if obstacles:
        z = np.ndarray(shape, dtype='<f4', buffer=msg.data, strides=strides,
                       offset=fields['intensity'])
        xyz = xyz[(z >= .10) & (z <= 2.)]
    return set(xyz.ravel().tolist())


class Audit(Node):
    def __init__(self):
        super().__init__('audit_cloud', namespace='/red_standard_robot1')
        self.frames = OrderedDict()
        self.stats = {}
        for topic in ('registered_scan', 'terrain_map', 'terrain_map_ext'):
            if topic != 'registered_scan':
                self.stats[topic] = dict(frames=0, obstacles=0, outside_scan=0, mixed_frames=0)
            self.create_subscription(PointCloud2, topic, lambda m, t=topic: self.observe(t, m),
                                     qos_profile_sensor_data)

    def observe(self, topic, msg):
        stamp = msg.header.stamp
        t = stamp.sec * 10**9 + stamp.nanosec
        # Older terrain nodes round the acquisition stamp through double seconds.
        key = next((k for k in self.frames if abs(k-t) <= 1), t)
        frame = self.frames.setdefault(key, {})
        frame[topic] = point_keys(msg, topic != 'registered_scan')
        while len(self.frames) > 8:
            self.frames.popitem(last=False)
        if 'registered_scan' not in frame:
            return
        for name, stats in self.stats.items():
            if name in frame:
                points = frame.pop(name)
                extra = len(points - frame['registered_scan'])
                stats['frames'] += 1
                stats['obstacles'] += len(points)
                stats['outside_scan'] += extra
                stats['mixed_frames'] += int(extra > 0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--frames', type=int, default=200)
    parser.add_argument('--timeout', type=float, default=60.)
    args = parser.parse_args()
    rclpy.init()
    node = Audit()
    try:
        until = time.monotonic() + args.timeout
        while min(s['frames'] for s in node.stats.values()) < args.frames and time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.1)
        print(json.dumps(node.stats))
        if any(s['frames'] < args.frames or not s['obstacles'] or s['outside_scan']
               for s in node.stats.values()):
            raise SystemExit(1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
