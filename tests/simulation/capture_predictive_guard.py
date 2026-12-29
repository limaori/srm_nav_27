#!/usr/bin/env python3
"""Read an existing RMUL simulation without publishing commands or starting navigation."""
import argparse
import json
from pathlib import Path
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path as RosPath
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from srm27_minco_interfaces.msg import PassageState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


def stamp(t):
    return t.sec + t.nanosec*1.e-9


def capture(node, stream, duration):
    def save(kind, *args):
        print(json.dumps([kind, round(time.monotonic(), 6), *args], separators=(',', ':')),
              file=stream)

    def subscribe(kind, topic, callback):
        node.create_subscription(kind, topic, callback, qos_profile_sensor_data)

    def pose(msg):
        if msg.header.frame_id != 'odom':
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        v = msg.twist.twist.linear
        save('pose', stamp(msg.header.stamp), p.x, p.y, q.z, q.w, v.x, v.y)

    def mpc(msg):
        save('mpc', stamp(msg.header.stamp), msg.header.frame_id,
             [[stamp(p.header.stamp), p.pose.position.x, p.pose.position.y] for p in msg.poses])

    def plan(msg):
        point = msg.poses[-1].pose.position if msg.poses else None
        save('plan', stamp(msg.header.stamp), msg.header.frame_id,
             [point.x, point.y] if point else None)

    def transform(msg):
        for tf in msg.transforms:
            if tf.header.frame_id == 'map' and tf.child_frame_id == 'odom':
                t, q = tf.transform.translation, tf.transform.rotation
                save('map', t.x, t.y, q.z, q.w)

    subscribe(String, 'dynamic_tracks', lambda m: save('tracks', json.loads(m.data)))
    subscribe(Odometry, 'odometry', pose)
    subscribe(Twist, 'cmd_vel_before_avoidance', lambda m: save('in', m.linear.x, m.linear.y))
    subscribe(Twist, 'cmd_vel_nav_fake', lambda m: save('out', m.linear.x, m.linear.y))
    subscribe(PassageState, 'passage/state', lambda m: save('beam', m.committed or m.under_beam))
    subscribe(RosPath, 'FollowPath/mpc_prediction', mpc)
    subscribe(RosPath, 'plan', plan)
    subscribe(TFMessage, 'tf', transform)
    start = time.monotonic()
    while rclpy.ok() and time.monotonic()-start < duration:
        rclpy.spin_once(node, timeout_sec=.2)
        if time.monotonic()-start > 6. and not node.count_publishers('dynamic_tracks'):
            raise RuntimeError('No dynamic_tracks publisher in selected namespace')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('file', type=Path)
    parser.add_argument('--namespace', default='/red_standard_robot1')
    parser.add_argument('--seconds', type=float, default=95.)
    args = parser.parse_args()
    if not 0. < args.seconds <= 3600.:
        parser.error('Capture duration must be in (0, 3600] seconds')
    rclpy.init(args=[])
    node = Node('avoidance_readonly_replay', namespace=args.namespace)
    try:
        with args.file.open('x', buffering=65536) as stream:
            capture(node, stream, args.seconds)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
