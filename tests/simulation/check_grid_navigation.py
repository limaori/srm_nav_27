#!/usr/bin/env python3
"""通过 Nav2 与 Gazebo 真值里程计联合检查正在运行的仿真场景。"""

import argparse
import json
from math import atan2, hypot
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from srm27_minco_interfaces.msg import MincoPathRequest, MincoTrajectory
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener


def pose(odometry):
    p = odometry.pose.pose.position
    q = odometry.pose.pose.orientation
    yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
    return dict(x=p.x, y=p.y, z=p.z, yaw=yaw)


def stamp(odometry):
    t = odometry.header.stamp
    return t.sec + t.nanosec * 1e-9


def wait_for_navigation_ready(node, namespace, wait):
    manager = node.create_client(Trigger, namespace.rstrip("/") + "/lifecycle_manager_navigation/is_active")
    state = None
    retry_at = 0.0

    def active():
        nonlocal state, retry_at
        if state is not None and state.done() and state.result().success:
            return True
        now = time.monotonic()
        if now >= retry_at:
            # 发现服务后首个 DDS 响应仍可能丢失。保持总等待上限，每次只等一个响应。
            if state is not None and not state.done():
                manager.remove_pending_request(state)
            state = manager.call_async(Trigger.Request())
            retry_at = now + 1.0
        return False

    try:
        wait(manager.service_is_ready, 10, "Nav2 lifecycle manager")
        wait(active, 25, "all Nav2 lifecycle nodes to activate")
    finally:
        node.destroy_client(manager)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("--namespace", default="red_standard_robot1")
    parser.add_argument("--timeout", type=float, default=180)
    parser.add_argument("--goal", nargs=2, type=float, metavar=("X", "Y"))
    parser.add_argument("--check-lidar", action="store_true", help="check for CAD self-returns at spawn")
    parser.add_argument("--check-zlio", action="store_true", help="require ZLIO output and map pose at spawn")
    args = parser.parse_args()
    poses = json.loads((args.scene / "goals.json").read_text())
    manifest = json.loads((args.scene / "scene_manifest.json").read_text())
    ns = "/" + args.namespace.strip("/")
    target, spawn = poses["goal"], poses["spawn"]
    if args.goal:
        target = dict(x=args.goal[0], y=args.goal[1], yaw=0.0)
    state = {}
    requests, trajectories, mpc_predictions = set(), set(), []
    truth = []
    scans = []
    spawn_scan_ranges = None
    rclpy.init()
    tf_remaps = ["--ros-args", "-r", "/tf:=" + ns + "/tf", "-r", "/tf_static:=" + ns + "/tf_static"]
    node = rclpy.create_node("grid_navigation_check", cli_args=tf_remaps if args.check_zlio else None)

    def key(message):
        return message.goal_epoch, message.path_version

    def lidar_scan(message):
        scans.append(message.width * message.height)
        if spawn_scan_ranges is not None:
            points = read_points(message, field_names=("x", "y", "z"))
            ranges = np.sqrt(points["x"]**2 + points["y"]**2 + points["z"]**2)
            spawn_scan_ranges.append(ranges[np.isfinite(ranges)])

    node.create_subscription(
        OccupancyGrid, ns + "/map", lambda msg: state.update(map=msg),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    node.create_subscription(Odometry, ns + "/chassis_odometry_gt", truth.append, qos_profile_sensor_data)
    node.create_subscription(
        PointCloud2, ns + "/livox/lidar", lidar_scan,
        qos_profile_sensor_data,
    )
    if args.check_zlio:
        from localization_interfaces.msg import FrontendFrame

        tf_buffer = Buffer()
        tf_listener = TransformListener(tf_buffer, node)
        node.create_subscription(
            PointCloud2, ns + "/velodyne_points",
            lambda msg: state.update(lio_input_points=msg.width * msg.height),
            qos_profile_sensor_data,
        )
        node.create_subscription(
            FrontendFrame, ns + "/zlio/frame",
            lambda msg: state.update(zlio_output_points=msg.cloud.width * msg.cloud.height),
            qos_profile_sensor_data,
        )
    node.create_subscription(
        MincoPathRequest, ns + "/planning/follow_path",
        lambda msg: requests.add(key(msg)) if msg.path.poses else None, 10,
    )
    node.create_subscription(
        MincoTrajectory, ns + "/planning/minco_trajectory",
        lambda msg: trajectories.add(key(msg)) if msg.piece_durations else None, 10,
    )
    node.create_subscription(
        RosPath, ns + "/FollowPath/mpc_prediction",
        lambda msg: mpc_predictions.append(len(msg.poses)) if msg.poses else None, 10,
    )
    client = ActionClient(node, NavigateToPose, ns + "/navigate_to_pose")

    def wait(condition, seconds, description):
        deadline = time.monotonic() + seconds
        while not condition():
            if time.monotonic() >= deadline:
                raise RuntimeError(f"timed out waiting for {description}")
            rclpy.spin_once(node, timeout_sec=0.1)

    result = {"map": args.scene.parent.name, "goal": target, "spawn": spawn}
    try:
        wait(lambda: truth and scans and "map" in state and client.server_is_ready(),
             60, "Gazebo sensors, map and Nav2")
        resolution = state["map"].info
        if [resolution.width, resolution.height] != manifest["size_cells"]:
            raise RuntimeError("unexpected map dimensions")
        if state["map"].data.count(100) != manifest["occupied_cells"]:
            raise RuntimeError("map_server occupancy differs from the scene manifest")
        if args.check_zlio:
            wait(lambda: state.get("lio_input_points", 0) > 0, 15, "valid LIO input points")
            result["lio_input_points"] = state["lio_input_points"]
            wait(lambda: state.get("zlio_output_points", 0) > 0, 45, "initialized ZLIO output")
            result["zlio_output_points"] = state["zlio_output_points"]
        wait_for_navigation_ready(node, ns, wait)

        start_stamp = stamp(truth[-1])
        wait(lambda: stamp(truth[-1]) >= start_stamp + 1.0, 15, "spawn to settle")
        initial = pose(truth[-1])
        result["initial_pose"] = initial
        if hypot(initial["x"] - spawn["x"], initial["y"] - spawn["y"]) > 0.08:
            raise RuntimeError("Gazebo spawn deviates from the configured map position")
        if args.check_zlio:
            wait(lambda: tf_buffer.can_transform(poses["frame_id"], "gimbal_yaw", Time()),
                 10, "ZLIO map pose")
            transform = tf_buffer.lookup_transform(poses["frame_id"], "gimbal_yaw", Time())
            estimate = transform.transform.translation
            result["zlio_spawn_error_m"] = hypot(estimate.x - initial["x"], estimate.y - initial["y"])
            if result["zlio_spawn_error_m"] > 0.08:
                raise RuntimeError("ZLIO map pose deviates from the Gazebo spawn position")
        if args.check_lidar:
            spawn_scan_ranges = []
            wait(lambda: len(spawn_scan_ranges) >= 5, 15, "five settled lidar scans")
            ranges = np.concatenate(spawn_scan_ranges)
            spawn_scan_ranges = None
            # 出生点周围净空与地面高度已经把场地撞击点挡在该距离之外。
            near = int(np.count_nonzero(ranges < 0.45))
            result["spawn_lidar"] = {
                "finite_returns": len(ranges), "near_returns_below_0_45_m": near,
                "min_range_m": float(ranges.min()) if len(ranges) else None,
            }
            if not len(ranges) or near:
                raise RuntimeError("expected world returns and no near-field self-returns at spawn")
        begin = stamp(truth[-1])
        feedback = []
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = poses["frame_id"]
        goal.pose.pose.position.x = target["x"]
        goal.pose.pose.position.y = target["y"]
        goal.pose.pose.orientation.w = 1.0
        response = client.send_goal_async(goal, feedback_callback=lambda msg: feedback.append(msg.feedback))
        wait(response.done, 10, "goal response")
        handle = response.result()
        if not handle.accepted:
            raise RuntimeError("Nav2 rejected goal")
        navigation = handle.get_result_async()
        wait(navigation.done, args.timeout, "NavigateToPose result")
        result.update(
            action_status=navigation.result().status,
            recoveries=max((msg.number_of_recoveries for msg in feedback), default=0),
            navigation_sim_seconds=round(stamp(truth[-1]) - begin, 3),
        )

        stopped_at = stamp(truth[-1])
        wait(lambda: stamp(truth[-1]) >= stopped_at + 2.0, 25, "two seconds after the result")
        final = pose(truth[-1])
        error = hypot(final["x"] - target["x"], final["y"] - target["y"])
        if args.check_zlio:
            estimate = tf_buffer.lookup_transform(poses["frame_id"], "gimbal_yaw", Time()).transform.translation
            result["zlio_final_error_m"] = hypot(estimate.x - final["x"], estimate.y - final["y"])
            result["zlio_goal_error_m"] = hypot(estimate.x - target["x"], estimate.y - target["y"])
        stationary = [sample for sample in truth if stamp(sample) >= stopped_at + 0.5]
        speed = max(hypot(sample.twist.twist.linear.x, sample.twist.twist.linear.y)
                    for sample in stationary)
        drift = max(hypot(pose(sample)["x"] - final["x"], pose(sample)["y"] - final["y"])
                    for sample in stationary)
        vertical_drift = max(abs(pose(sample)["z"] - final["z"]) for sample in stationary)
        result.update(
            final_pose=final, goal_error_m=error, stopped_peak_speed_mps=speed,
            stopped_peak_drift_m=drift, stopped_samples=len(stationary),
            stopped_peak_vertical_drift_m=vertical_drift,
            truth_height_range_m=[min(msg.pose.pose.position.z for msg in truth),
                                  max(msg.pose.pose.position.z for msg in truth)],
            laser_scans=len(scans), requested_paths=len(requests),
            received_trajectories=len(trajectories), matched_trajectories=len(requests & trajectories),
            mpc_predictions=len(mpc_predictions),
        )
        if result["action_status"] != GoalStatus.STATUS_SUCCEEDED or error > 0.42:
            raise RuntimeError("navigation did not arrive at the expected pose")
        if speed > 0.05 or drift > 0.03 or vertical_drift > 0.005 or len(stationary) < 10:
            raise RuntimeError("robot did not remain stationary after navigation")
        if not (requests & trajectories and mpc_predictions):
            raise RuntimeError("external MINCO trajectory did not reach MPC")
    except RuntimeError as error:
        result["error"] = str(error)
    finally:
        print(json.dumps(result, indent=2, sort_keys=True), flush=True)
        if args.check_zlio:
            tf_listener.unregister()
        node.destroy_node()
        rclpy.shutdown()
    return 1 if "error" in result else 0


if __name__ == "__main__":
    raise SystemExit(main())
