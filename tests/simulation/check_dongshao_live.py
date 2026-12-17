#!/usr/bin/env python3
"""Exercise only /dongshao_preview and check live articulated TF.

Start dongshao_display.launch.py with matching mode first. This sends preview joint_commands,
observes joint_states and TF, and restores the initial pose before exiting.
"""
import argparse
import json
from pathlib import Path

import yaml
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener


NAMES = ['gimbal_yaw_joint', 'small_yaw_joint', 'big_pitch_joint', 'small_pitch_joint']


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=['cad', 'normal', 'passage'], default='cad')
    parser.add_argument('--bounded-yaw', action='store_true',
                        help='Passage preview was launched with explicit yaw bounds')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[2]
    modes = yaml.safe_load((root / 'src/simulation/srm27_robot_description/config/'
                           'srm27_sentry_dong_modes.yaml').read_text())
    rclpy.init()
    node = Node('articulation_check', namespace='dongshao_preview', cli_args=[
        '--ros-args', '-r', '/tf:=/dongshao_preview/tf',
        '-r', '/tf_static:=/dongshao_preview/tf_static'])
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    publisher = node.create_publisher(JointState, 'joint_commands', 10)
    latest = {}
    subscription = node.create_subscription(
        JointState, 'joint_states', lambda msg: latest.update(zip(msg.name, msg.position)), 10)

    def command(positions):
        msg = JointState()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.name = NAMES
        msg.position = list(positions)
        publisher.publish(msg)

    def set_pose(positions, expected=None):
        until = time.monotonic() + 1.
        while time.monotonic() < until:
            command(positions)
            rclpy.spin_once(node, timeout_sec=.05)
        for name, value in zip(NAMES, positions if expected is None else expected):
            if abs(latest.get(name, 999.) - value) >= .005:
                raise RuntimeError(f'Preview joint state missing or incorrect for {name}')
        poses = {}
        for link in ['livox_frame', 'camera_link']:
            tr = buffer.lookup_transform('base_link', link, rclpy.time.Time()).transform
            poses[link] = np.array([tr.translation.x, tr.translation.y, tr.translation.z,
                                   tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w])
        return poses

    original = None
    results = {}
    try:
        until = time.monotonic() + 8.
        while len(latest) < len(NAMES) and time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.1)
        if any(name not in latest for name in NAMES):
            raise RuntimeError('No complete preview joint state received')
        original = [latest[name] for name in NAMES]
        if args.mode != 'cad':
            target = [modes[args.mode]['positions'][name] for name in NAMES]
            for actual, expected in zip(original, target):
                if abs(actual - expected) > .005:
                    raise RuntimeError('Initial state differs from the requested mode')
            baseline = set_pose(target)
            # Commands to held pitch axes must leave their mode angles intact.
            requested = [target[0], .2, -.4, .4]
            small_yaw_held = modes[args.mode].get('hold_small_yaw', False)
            expected = [target[0], target[1] if small_yaw_held else .2, target[2], target[3]]
            moved = set_pose(requested, expected)
            if np.linalg.norm(moved['livox_frame'] - baseline['livox_frame']) > 1e-7:
                raise RuntimeError('Small yaw changed the LiDAR pose')
            requested[0] = .7
            if args.mode == 'normal' or args.bounded_yaw:
                expected[0] = .7
            moved = set_pose(requested, expected)
            lidar_delta = float(np.linalg.norm(moved['livox_frame'] - baseline['livox_frame']))
            if args.mode == 'passage' and not args.bounded_yaw:
                if lidar_delta > 1e-7:
                    raise RuntimeError('Uncalibrated passage yaw preview did not hold its pose')
            elif lidar_delta < .01:
                raise RuntimeError('Unlocked big yaw did not move the LiDAR')
            print(json.dumps(dict(mode=args.mode, held_pitch=expected[2:],
                                  small_yaw_movable=not small_yaw_held, lidar_delta=lidar_delta), indent=2))
            return 0

        zero = set_pose([0., 0., 0., 0.])
        for joint, angles in [
            ('big_pitch', [0., 0., .3, 0.]), ('small_pitch', [0., 0., 0., -.3]),
            ('both_pitch', [0., 0., .3, -.3]), ('small_yaw', [0., .4, 0., 0.]),
            ('big_yaw', [.5, 0., 0., 0.]),
        ]:
            moved = set_pose(angles)
            lidar_delta = float(np.linalg.norm(moved['livox_frame'] - zero['livox_frame']))
            camera_delta = float(np.linalg.norm(moved['camera_link'] - zero['camera_link']))
            if camera_delta <= .01:
                raise RuntimeError(f'{joint} did not move the camera')
            if (joint != 'big_yaw' and lidar_delta > 1e-7) or (joint == 'big_yaw' and lidar_delta <= .01):
                raise RuntimeError(f'{joint} violated LiDAR attachment to big yaw')
            results[joint] = dict(lidar_pose_unchanged=lidar_delta < 1e-7,
                                 camera_z_m=float(moved['camera_link'][2]))
        # Exercise both pitch axes between the user's two endpoint poses.
        start = np.array([modes['normal']['positions'][name] for name in NAMES])
        end = np.array([modes['passage']['positions'][name] for name in NAMES])
        start[:2] = end[:2] = 0.
        lidar = None
        for fraction in np.linspace(0., 1., 5):
            moved = set_pose(start + fraction * (end - start))
            if lidar is None:
                lidar = moved['livox_frame']
            np.testing.assert_allclose(moved['livox_frame'], lidar, atol=1e-7)
        results['mode_transition'] = dict(both_pitch_axes_moved=True, lidar_pose_unchanged=True)
        print(json.dumps(results, indent=2))
    finally:
        until = time.monotonic() + .5
        while original is not None and rclpy.ok() and time.monotonic() < until:
            command(original)
            rclpy.spin_once(node, timeout_sec=.05)
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
