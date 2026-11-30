#!/usr/bin/env python3
"""Capture real Fortress laser returns or a physical traversal of a STEP feature."""

import argparse
import json
import math
from pathlib import Path
import subprocess
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
import yaml

from check_grid_navigation import stamp


def transform(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return np.array([p.x, p.y, p.z]), Rotation.from_quat([q.x, q.y, q.z, q.w])


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("scene", type=Path)
    cli.add_argument("output", type=Path)
    cli.add_argument("--start", nargs=3, type=float, metavar=("X", "Y", "Z"))
    cli.add_argument("--drive-to", nargs=2, type=float, metavar=("X", "Y"))
    cli.add_argument("--speed", type=float, default=0.28)
    cli.add_argument("--seconds", type=float, default=6.0)
    args = cli.parse_args()
    if args.drive_to and not args.start:
        cli.error("--drive-to requires --start")
    if args.drive_to and args.drive_to == args.start[:2]:
        cli.error("--drive-to must differ from the start position")
    if args.speed <= 0 or args.seconds <= 0:
        cli.error("speed and duration must be positive")
    args.output.mkdir(parents=True, exist_ok=True)
    scene = yaml.safe_load((args.scene / "sim.yaml").read_text())
    namespace = "/" + scene["robot"]["name"]
    origin = scene["map_to_odom"]
    rclpy.init()
    node = rclpy.create_node("step_field_probe")
    truth, clouds = [], {}
    collecting = [False]
    node.create_subscription(Odometry, namespace + "/chassis_odometry_gt",
                             truth.append, qos_profile_sensor_data)

    def receive_cloud(msg, topic):
        if topic not in clouds or collecting[0]:
            clouds[topic] = msg

    for topic in ("livox/lidar", "sensor_scan"):
        node.create_subscription(PointCloud2, namespace + "/" + topic,
                                 lambda msg, t=topic: receive_cloud(msg, t), qos_profile_sensor_data)
    velocity = node.create_publisher(Twist, namespace + "/cmd_vel_sim", 10) if args.drive_to else None

    def wait(condition, timeout, description):
        end = time.monotonic() + timeout
        while not condition():
            if time.monotonic() > end:
                raise RuntimeError("timed out waiting for " + description)
            rclpy.spin_once(node, timeout_sec=0.015)

    def position():
        return transform(truth[-1])[0]

    result = {"map": scene["world"], "requested_start": args.start, "requested_goal": args.drive_to}
    try:
        wait(lambda: truth and "livox/lidar" in clouds, 90, "official Gazebo world and lidar")
        if args.start:
            x, y, z = args.start
            request = (f'name:"{scene["robot"]["name"]}", position:{{x:{x} y:{y} z:{z}}}, '
                       'orientation:{w:1}')
            command = ["ign", "service", "-s", "/world/default/set_pose",
                       "--reqtype", "ignition.msgs.Pose", "--reptype", "ignition.msgs.Boolean",
                       "--timeout", "3000", "--req", request]
            with subprocess.Popen(command, stdout=subprocess.PIPE, text=True) as process:
                try:
                    wait(lambda: process.poll() is not None, 6, "Gazebo set_pose response")
                finally:
                    if process.poll() is None:
                        process.kill()
                if "data: true" not in process.communicate()[0]:
                    raise RuntimeError("Gazebo rejected feature start pose")
            wait(lambda: np.linalg.norm(position()[:2] - args.start[:2]) < 0.05, 8, "feature pose")

        begin = stamp(truth[-1])
        wait(lambda: stamp(truth[-1]) > begin + 0.7, 20, "vehicle settle")
        collecting[0] = True
        start_time = time.monotonic()
        begin = stamp(truth[-1])
        index = len(truth) - 1
        start = position()
        direction = None
        if args.drive_to:
            delta = np.asarray(args.drive_to) - start[:2]
            distance = np.linalg.norm(delta)
            if distance <= 0.045:
                raise RuntimeError("vehicle already inside the drive target tolerance")
            direction = delta / distance

        def finished():
            elapsed = stamp(truth[-1]) - begin
            command = Twist()
            if direction is not None:
                progress = (position()[:2] - start[:2]) @ direction
                command.linear.x, command.linear.y = (args.speed * direction).tolist()
                velocity.publish(command)
                if progress >= distance - 0.045:
                    return True
            return elapsed >= args.seconds

        wait(finished, max(30, args.seconds * 8), "Gazebo simulation time or drive target")
        wall_elapsed = time.monotonic() - start_time
        subset = truth[index:]
        positions = np.asarray([transform(msg)[0] for msg in subset])
        rotations = np.asarray([transform(msg)[1].as_euler("xyz") for msg in subset])
        result.update(start=positions[0].tolist(), final=positions[-1].tolist(),
                      z_range_m=[float(positions[:, 2].min()), float(positions[:, 2].max())],
                      maximum_tilt_deg=float(np.degrees(abs(rotations[:, :2]).max())),
                      simulation_seconds=stamp(truth[-1]) - begin, wall_seconds=wall_elapsed)
        result["real_time_factor"] = result["simulation_seconds"] / wall_elapsed
        if direction is not None:
            result["goal_error_m"] = float(np.linalg.norm(positions[-1, :2] - args.drive_to))
            result["progress_m"] = float((positions[-1, :2] - start[:2]) @ direction)
        np.savez_compressed(args.output / "trace.npz", positions=positions, rotations=rotations,
                            stamps=[stamp(msg) for msg in subset])

        for topic, msg in clouds.items():
            raw = read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
            points = np.column_stack([raw[k] for k in ("x", "y", "z")])
            points = points[np.isfinite(points).all(axis=1)]
            if topic == "sensor_scan":
                points = Rotation.from_euler("z", origin["yaw"]).apply(points)
                points += [origin["x"], origin["y"], 0.0]
            np.save(args.output / (topic.replace("/", "_") + ".npy"), points)
            result[topic] = {"frame": msg.header.frame_id, "points": len(points)}
    except RuntimeError as error:
        result["error"] = str(error)
    finally:
        if velocity is not None:
            velocity.publish(Twist())
        (args.output / "result.json").write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
        node.destroy_node()
        rclpy.shutdown()
    return 1 if "error" in result else 0


if __name__ == "__main__":
    raise SystemExit(main())
