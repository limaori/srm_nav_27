#!/usr/bin/env python3
"""Random single-goal passage endurance test driven through the debug console.

The simulator is started and stopped through nav_debug_server. Each trial
teleports the robot to a reproducible random pose before the RMUL passage and
sends one NavigateToPose action. No waypoint mission is launched.
"""

import argparse
import json
import math
import random
import subprocess
import time
import urllib.error
import urllib.request

import rclpy
from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient
from rclpy.node import Node
from srm27_minco_interfaces.msg import PassageState
from std_srvs.srv import Trigger

API = "http://127.0.0.1:8765"
LOG = "/tmp/rmul_random_passage_8h.jsonl"
GOAL_X, GOAL_Y = 6.50, 7.76
# Match the currently configured Nav2 SimpleGoalChecker tolerance.
GOAL_TOLERANCE = 0.40
CONFIG = {
    "task": "navigation", "mode": "sim", "map": "rmul_2027",
    "world": "rmul_2027", "robot_model": "dongshao",
    "dongshao_mode": "passage", "localization_mode": "ground_truth",
    "localization_frontend": "zlio", "backend_enabled": False,
    "planner_frontend": "yastar", "planner_backend": "minimum_snap",
    "controller": "minco_mpc", "behavior": False, "rviz": False,
    "gazebo_gui": False, "localization_backend": "none",
}


def api_json(path, payload=None, timeout=20):
    data = None if payload is None else json.dumps(payload).encode()
    request = urllib.request.Request(
        API + path, data=data,
        headers={"Content-Type": "application/json"},
        method="GET" if payload is None else "POST",
    )
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            return json.load(response)
    except urllib.error.HTTPError as error:
        detail = error.read().decode("utf-8", errors="replace").strip()
        try:
            detail = json.loads(detail).get("error", detail)
        except (json.JSONDecodeError, AttributeError):
            pass
        raise RuntimeError(f"debug console {path} returned HTTP {error.code}: {detail}") from error


def start_recording():
    status = api_json("/api/record/status")
    if status.get("state") in {"recording", "starting", "stopping"}:
        raise RuntimeError(
            "debug-console recorder is already active "
            f"(id={status.get('id')}, state={status.get('state')})")
    result = api_json("/api/record/start", {})
    if result.get("state") != "recording" or not result.get("id"):
        raise RuntimeError(f"debug-console recorder did not start: {result}")
    return result["id"]


def compact_sample(value, depth=0):
    """Keep a small, bounded diagnostic excerpt without retaining a replay."""
    if depth >= 3:
        return type(value).__name__
    if isinstance(value, dict):
        return {
            str(key)[:80]: compact_sample(item, depth + 1)
            for key, item in list(value.items())[:24]
        }
    if isinstance(value, (list, tuple)):
        items = [compact_sample(item, depth + 1) for item in value[:16]]
        return items + ([f"... {len(value) - 16} more"] if len(value) > 16 else [])
    if isinstance(value, str):
        return value[:128]
    if isinstance(value, (int, float, bool)) or value is None:
        return value
    return type(value).__name__


def stop_review_discard(recording_id):
    status = api_json("/api/record/status")
    if status.get("id") != recording_id:
        raise RuntimeError(
            f"recorder ownership changed while handling {recording_id}: "
            f"current id={status.get('id')} state={status.get('state')}")
    if status.get("state") in {"recording", "starting", "stopping"}:
        meta = api_json("/api/record/stop", {})
    elif status.get("state") == "stopped":
        meta = status
    else:
        raise RuntimeError(
            f"owned recorder {recording_id} is in unexpected state {status.get('state')}")
    replay = api_json("/api/recordings/data?id=" + recording_id)
    controller = replay.get("controller", [])
    sampled_controller = []
    if controller:
        stride = max(1, math.ceil(len(controller) / 16))
        sampled_controller = [compact_sample(row) for row in controller[::stride][:16]]
    review = {
        "duration_ms": replay.get("duration_ms"),
        "diagnostics": len(controller),
        "truth_samples": len(replay.get("truth", [])),
        "trajectory_samples": len(replay.get("trajectory", [])),
        "controller_sample_stride": max(1, math.ceil(len(controller) / 16)),
        "controller_samples": sampled_controller,
    }
    api_json("/api/recordings/discard", {"id": recording_id})
    return meta, review


class TrialNode(Node):
    def __init__(self):
        super().__init__("rmul_random_passage_supervisor")
        self.action = ActionClient(
            self, NavigateToPose, "/red_standard_robot1/navigate_to_pose")
        self.global_clear = self.create_client(
            ClearEntireCostmap,
            "/red_standard_robot1/global_costmap/clear_entirely_global_costmap")
        self.local_clear = self.create_client(
            ClearEntireCostmap,
            "/red_standard_robot1/local_costmap/clear_entirely_local_costmap")
        self.stop_all = self.create_client(
            Trigger, "/red_standard_robot1/srm_cmd_mux/stop_all")
        self.resume_all = self.create_client(
            Trigger, "/red_standard_robot1/srm_cmd_mux/resume_all")
        self.latest_truth_velocity = None
        self.create_subscription(
            Odometry, "/red_standard_robot1/chassis_odometry_gt",
            self.on_truth_odometry, 10)
        self.create_subscription(
            PassageState, "/red_standard_robot1/passage/state", self.on_passage, 20)
        self.create_subscription(
            DiagnosticArray, "/red_standard_robot1/FollowPath/diagnostics",
            self.on_diagnostics, 20)
        self.reset_trial()

    def on_truth_odometry(self, message):
        velocity = message.twist.twist
        self.latest_truth_velocity = (
            time.monotonic(), math.hypot(velocity.linear.x, velocity.linear.y),
            abs(velocity.angular.z))

    def mux_call(self, client, name):
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError(f"command mux {name} service unavailable")
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=5)
        if not future.done() or future.exception() or not future.result().success:
            raise RuntimeError(f"command mux {name} failed")

    def wait_until_stopped(self, timeout=12.0):
        deadline = time.monotonic() + timeout
        stable_since = None
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            sample = self.latest_truth_velocity
            now = time.monotonic()
            if (sample is not None and now - sample[0] <= 0.20 and
                    sample[1] <= 0.18 and sample[2] <= 0.15):
                if stable_since is None:
                    stable_since = now
                elif now - stable_since >= 0.30:
                    return
            else:
                stable_since = None
        sample = self.latest_truth_velocity
        raise RuntimeError(f"robot did not settle after stop_all: {sample}")

    def reset_trial(self):
        self.feedback = []
        self.phases = set()
        self.committed = False
        self.diagnostics = []

    def on_passage(self, message):
        self.phases.add(int(message.phase))
        self.committed = self.committed or bool(message.committed)

    def on_diagnostics(self, message):
        for status in message.status:
            self.diagnostics.append({item.key: item.value for item in status.values})

    def clear_costmap(self, client):
        if not client.wait_for_service(timeout_sec=8):
            raise RuntimeError("costmap clear service unavailable")
        future = client.call_async(ClearEntireCostmap.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=8)
        if not future.done() or future.exception():
            raise RuntimeError("costmap clear failed")

    def reposition(self, x, y, yaw):
        # Gazebo set_pose changes pose and can preserve link velocity. Hold the
        # real command mux at zero across the teleport, and verify ground-truth
        # linear/yaw rates have settled before releasing it for the new goal.
        self.mux_call(self.stop_all, "stop_all")
        self.wait_until_stopped()
        request = (
            f'name: "red_standard_robot1" position {{ x: {x:.6f} y: {y:.6f} z: 0.15 }} '
            f'orientation {{ z: {math.sin(yaw / 2):.8f} w: {math.cos(yaw / 2):.8f} }}')
        result = subprocess.run(
            ["ign", "service", "-s", "/world/default/set_pose", "--timeout", "2000",
             "--reqtype", "ignition.msgs.Pose", "--reptype", "ignition.msgs.Boolean",
             "--req", request], capture_output=True, text=True, timeout=5)
        if result.returncode or "data: true" not in result.stdout:
            raise RuntimeError(f"Gazebo set_pose failed: {result.stdout} {result.stderr}")
        self.wait_until_stopped()
        self.clear_costmap(self.global_clear)
        self.clear_costmap(self.local_clear)
        self.mux_call(self.resume_all, "resume_all")
        time.sleep(0.2)

    def navigate(self, timeout):
        self.reset_trial()
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = GOAL_X
        goal.pose.pose.position.y = GOAL_Y
        goal.pose.pose.orientation.w = 1.0
        started = time.monotonic()

        def feedback(message):
            pose = message.feedback.current_pose.pose.position
            self.feedback.append((pose.x, pose.y, message.feedback.distance_remaining))

        sent = self.action.send_goal_async(goal, feedback_callback=feedback)
        rclpy.spin_until_future_complete(self, sent, timeout_sec=10)
        if not sent.done() or not sent.result().accepted:
            return self.report("rejected", started)
        handle = sent.result()
        result = handle.get_result_async()
        deadline = started + timeout
        while not result.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not result.done():
            # Never teleport/restart a trial while Nav2 may still own the old
            # goal. The previous implementation fired this request and moved
            # on immediately, which let old controller and passage state race
            # with the next set_pose call.
            # Nav2 can acknowledge a cancel request before the controller has
            # delivered the terminal result. Retry the request while forcing
            # the command mux to zero, then give the caller a recoverable
            # signal instead of teleporting under an active goal.
            cancellation_error = None
            for attempt in range(3):
                cancel = handle.cancel_goal_async()
                cancel_deadline = time.monotonic() + 5.0
                while not cancel.done() and time.monotonic() < cancel_deadline:
                    rclpy.spin_once(self, timeout_sec=0.05)
                if not cancel.done():
                    cancellation_error = "Nav2 goal cancellation was not acknowledged"
                else:
                    cancel_response = cancel.result()
                    if not cancel_response.goals_canceling and not result.done():
                        cancellation_error = (
                            "Nav2 rejected goal cancellation while the goal was still active")
                    else:
                        cancellation_error = None
                if result.done():
                    break
                try:
                    self.mux_call(self.stop_all, "stop_all")
                except Exception:
                    pass
                result_deadline = time.monotonic() + 5.0
                while not result.done() and time.monotonic() < result_deadline:
                    rclpy.spin_once(self, timeout_sec=0.05)
                if result.done():
                    break
            if not result.done():
                raise RuntimeError(
                    cancellation_error or "Nav2 goal remained active after cancellation retries")
            # Let the command mux/controller publish the post-cancel stop before
            # the following trial teleports the model to another random pose.
            settle_deadline = time.monotonic() + 0.5
            while time.monotonic() < settle_deadline:
                rclpy.spin_once(self, timeout_sec=0.05)
            return self.report("timeout", started)
        status = {
            GoalStatus.STATUS_SUCCEEDED: "succeeded",
            GoalStatus.STATUS_ABORTED: "aborted",
            GoalStatus.STATUS_CANCELED: "canceled",
        }.get(result.result().status, str(result.result().status))
        return self.report(status, started)

    def report(self, status, started):
        final = self.feedback[-1] if self.feedback else None
        error = math.hypot(final[0] - GOAL_X, final[1] - GOAL_Y) if final else None
        values = self.diagnostics

        def numbers(key):
            output = []
            for sample in values:
                try:
                    output.append(float(sample[key]))
                except (KeyError, ValueError):
                    pass
            return output

        missed = numbers("missed_deadline_count")
        control = numbers("total_control_time_ms")
        snapshot = numbers("costmap_snapshot_ms")
        passed = (status == "succeeded" and error is not None and
                  error <= GOAL_TOLERANCE and
                  int(PassageState.PHASE_TRAVERSE) in self.phases)
        return {
            "status": status, "passed": passed,
            "duration_s": round(time.monotonic() - started, 2),
            "final_map_pose": [round(final[0], 3), round(final[1], 3)] if final else None,
            "goal_error_m": round(error, 3) if error is not None else None,
            "passage_phases": sorted(self.phases), "committed": self.committed,
            "diagnostic_samples": len(values),
            "missed_deadline_max": max(missed) if missed else None,
            "control_ms_max": round(max(control), 2) if control else None,
            "snapshot_ms_max": round(max(snapshot), 3) if snapshot else None,
        }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--seconds", type=float, default=8 * 3600,
                        help="maximum test duration, capped at 8 hours")
    parser.add_argument("--seed", type=int, default=20261226)
    parser.add_argument("--trial-timeout", type=float, default=60)
    parser.add_argument("--record-every", type=int, default=10,
                        help="record and inspect every Nth trial, and every failure")
    parser.add_argument("--log", default=None,
                        help="append compact trial results to this JSONL file")
    args = parser.parse_args()
    global LOG
    LOG = args.log or f"/tmp/rmul_random_passage_8h_{time.strftime('%Y%m%d_%H%M%S')}.jsonl"
    duration = min(max(args.seconds, 1), 8 * 3600)
    randomizer = random.Random(args.seed)

    status = api_json("/api/launch/status")
    if status.get("state") != "running":
        api_json("/api/launch/start", CONFIG)
        time.sleep(18)

    rclpy.init()
    node = TrialNode()
    end_time = time.monotonic() + duration
    trial = 0
    repeat_pose = None
    repeat_capture = False
    active_recording_id = None
    try:
        if not node.action.wait_for_server(timeout_sec=20):
            raise RuntimeError("NavigateToPose action unavailable")
        while time.monotonic() < end_time:
            trial += 1
            is_repeat = repeat_pose is not None
            if is_repeat:
                x, y, yaw = repeat_pose
                repeat_pose = None
            else:
                x = randomizer.uniform(1.42, 2.00)
                y = randomizer.uniform(7.68, 7.79)
                yaw = randomizer.uniform(-0.20, 0.20)
            started = time.monotonic()
            recording_id = None
            capture = repeat_capture or trial % max(1, args.record_every) == 0
            repeat_capture = False
            try:
                node.reposition(x, y, yaw)
                if capture:
                    recording_id = start_recording()
                    active_recording_id = recording_id
                result = node.navigate(args.trial_timeout)
                result.update({"trial": trial, "start": [round(x, 3), round(y, 3), round(yaw, 3)]})
                if ((result["status"] != "succeeded" or not result["passed"])
                        and not is_repeat and recording_id is None):
                    repeat_pose = (x, y, yaw)
                    repeat_capture = True
                    result["recorded_repeat_scheduled"] = True
                if recording_id:
                    _, review = stop_review_discard(recording_id)
                    result["replay_review"] = review
                    recording_id = None
                    active_recording_id = None
            except Exception as error:
                if "cancellation was not acknowledged" in str(error) or \
                        "goal remained active after cancellation" in str(error) or \
                        "rejected goal cancellation" in str(error):
                    result = {"trial": trial, "status": "unsafe_cancel", "error": repr(error)}
                    # Do not let one Nav2 action-server cancellation race end
                    # the long random test. The old node is discarded and the
                    # debug-console stack is restarted before the next
                    # teleport, so no active goal can race with set_pose.
                    if recording_id:
                        try:
                            stop_review_discard(recording_id)
                            recording_id = None
                            active_recording_id = None
                        except Exception:
                            pass
                    with open(LOG, "a", encoding="utf-8") as output:
                        output.write(json.dumps(result, ensure_ascii=False) + "\n")
                    print(json.dumps(result, ensure_ascii=False), flush=True)
                    try:
                        node.destroy_node()
                    except Exception:
                        pass
                    try:
                        api_json("/api/launch/stop", {})
                    except Exception:
                        pass
                    time.sleep(3)
                    api_json("/api/launch/start", CONFIG)
                    time.sleep(18)
                    node = TrialNode()
                    if not node.action.wait_for_server(timeout_sec=20):
                        raise RuntimeError("NavigateToPose action unavailable after stack recovery")
                else:
                    result = {"trial": trial, "status": "exception", "error": repr(error)}
                    if recording_id:
                        try:
                            _, review = stop_review_discard(recording_id)
                            result["replay_review"] = review
                            active_recording_id = None
                        except Exception:
                            pass
            result["wall_s"] = round(time.monotonic() - started, 2)
            with open(LOG, "a", encoding="utf-8") as output:
                output.write(json.dumps(result, ensure_ascii=False) + "\n")
            print(json.dumps(result, ensure_ascii=False), flush=True)
    finally:
        if active_recording_id:
            try:
                stop_review_discard(active_recording_id)
            except Exception as error:
                print(f"cleanup could not discard owned recording: {error}", flush=True)
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass
        finally:
            try:
                api_json("/api/launch/stop", {})
            except Exception:
                pass


if __name__ == "__main__":
    main()
