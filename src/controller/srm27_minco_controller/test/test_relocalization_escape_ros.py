"""Isolated FollowPath regression for a blocked start after a localization reset.

Run with a private ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY=1. No planner replies,
Gazebo or robot hardware. Optional SRM_ESCAPE_RECORDING supplies a debug recording
and SRM_ESCAPE_MS selects an odom costmap to replay instead of the synthetic wall.
Set SRM_ESCAPE_EXPECT=blocked when the selected map has no safe escape.
"""
import base64
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import pytest
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import FollowPath
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

NAV = Path(__file__).resolve().parents[4] / 'src/bringup/srm27_nav_bringup'


def scene(scenario):
    grid = OccupancyGrid()
    grid.header.frame_id = 'odom'
    grid.info.origin.orientation.w = 1.
    origin = grid.info.origin.position
    recording = os.getenv('SRM_ESCAPE_RECORDING')
    if scenario in ('escape', 'drive') and recording:
        data = json.loads(Path(recording).read_text())
        ms = int(os.getenv('SRM_ESCAPE_MS', '48986'))
        ts, layer = min(data['costmap'], key=lambda row: abs(row[0] - ms))
        assert layer['frame'] == 'odom' and layer['a'][2] == 0.
        _, x, y, *_ = next(row for row in reversed(data['odom']) if row[0] <= ts)
        grid.info.width, grid.info.height = layer['w'], layer['h']
        grid.info.resolution = layer['res']
        origin.x, origin.y = layer['a'][:2]
        # Nav2 publishes lethal as 100 and inflated costs as 1..99.
        grid.data = [100 if v == 100 else -1 if v == 255 else 0
                     for v in base64.b64decode(layer['values_b64'])]
        # Keep the last route and transform it into the costmap frame at this instant.
        _, tx, ty, angle, *_ = next(row for row in reversed(data['correction']) if row[0] <= ts)
        _, plan, frame, *_ = next(row for row in reversed(data['plan']) if row[0] <= ts)
        assert frame == 'map'
        co, si = math.cos(angle), math.sin(angle)
        path = [(co * (a - tx) + si * (b - ty), -si * (a - tx) + co * (b - ty))
                for a, b, *_ in plan]
        print('costmap', ts, 'route size', len(path), 'start', x, y)
        return grid, x, y, path
    grid.info.width = grid.info.height = 160
    grid.info.resolution = .05
    origin.x = origin.y = -4.
    grid.data = [100 if ((scenario != 'open' and col == 73) or
                         (scenario == 'boxed' and col == 86)) else 0
                 for _ in range(160) for col in range(160)]
    return grid, 0., 0., [(0., 0.), (2., -.2)]


@pytest.mark.parametrize('scenario', ['escape', 'drive', 'open', 'boxed'])
def test_replan_after_loss(tmp_path, scenario):
    if not int(os.getenv('ROS_DOMAIN_ID', '0')) or os.getenv('ROS_LOCALHOST_ONLY') != '1':
        pytest.skip('requires an isolated localhost ROS domain')
    if os.getenv('SRM_ESCAPE_RECORDING') and os.getenv('SRM_ESCAPE_EXPECT') == 'blocked':
        if scenario == 'drive':
            pytest.skip('selected frame is intentionally blocked')
        if scenario == 'escape':
            scenario = 'recorded_boxed'
    grid, x, y, path = scene('escape' if scenario == 'recorded_boxed' else scenario)
    start_x, start_y = x, y
    cfg = yaml.safe_load((NAV / 'config/simulation/current/nav2_params_srm_fakeyaw.yaml').read_text())
    follow = cfg['controller_server']['ros__parameters']['FollowPath']
    follow.update(localization_guard={'replan_on_recovery': True},
                  build_grace_period=1.0, publish_visualization=False)
    follow['recovery'].update(fail_threshold=2, stuck_clearance=.66, escaped_clearance=.74,
                              cooldown_sec=.2, window_sec=1.2, publish_visualization=False)
    follow['limits'] = dict(max_linear_speed=3., max_linear_accel=10.,
                            max_angular_speed=10., max_angular_accel=30.)
    local = cfg['local_costmap']['local_costmap']['ros__parameters']
    local.update(plugins=['static_layer'], rolling_window=False,
                 static_layer={'plugin': 'nav2_costmap_2d::StaticLayer',
                               'map_subscribe_transient_local': True, 'map_topic': '/map'})
    params = tmp_path / 'controller.yaml'
    params.write_text(yaml.safe_dump({key: cfg[key] for key in ('controller_server', 'local_costmap')}))
    rclpy.init()
    node = rclpy.create_node('replan_regression')
    tf = TransformBroadcaster(node)
    clock = node.create_publisher(Clock, 'clock', 1)
    odom = node.create_publisher(Odometry, 'odometry', 1)
    mapping = node.create_publisher(OccupancyGrid, 'map', QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    mapping.publish(grid)
    loc = node.create_publisher(String, 'backend_node/localization_state', 1)
    diagnostics, commands = [], []
    node.create_subscription(DiagnosticArray, 'FollowPath/diagnostics', lambda msg:
        diagnostics.append({v.key: v.value for v in msg.status[0].values}), 10)
    node.create_subscription(Twist, 'escape_test_cmd', lambda msg:
        commands.append((msg.linear.x, msg.linear.y)), 10)
    start = time.monotonic()
    trusted = True
    last_tick = start

    def tick():
        nonlocal last_tick, x, y
        now = time.monotonic()
        # Simple planar plant. The fake-yaw command is already in odom axes.
        if scenario == 'drive' and commands and trusted:
            vx, vy = commands[-1]
            dt = min(.04, now - last_tick)
            x += vx * dt
            y += vy * dt
        last_tick = now
        ns = int((10. + time.monotonic() - start) * 1e9)
        clock.publish(Clock(clock=rclpy.time.Time(nanoseconds=ns).to_msg()))
        ns -= 30_000_000
        stamp = rclpy.time.Time(nanoseconds=ns).to_msg()
        transforms = []
        for child in ('gimbal_yaw', 'gimbal_yaw_fake'):
            tr = TransformStamped()
            tr.header.frame_id, tr.header.stamp, tr.child_frame_id = 'odom', stamp, child
            tr.transform.translation.x, tr.transform.translation.y = x, y
            tr.transform.rotation.w = 1.
            transforms.append(tr)
        tf.sendTransform(transforms)
        msg = Odometry()
        msg.header = transforms[0].header
        msg.child_frame_id = 'gimbal_yaw'
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.w = 1.
        if scenario == 'drive' and commands and trusted:
            msg.twist.twist.linear.x, msg.twist.twist.linear.y = commands[-1]
        odom.publish(msg)
        fields = ('status=NORMAL;pose_trusted=true;tf_frozen=false;tf_published=true'
                  if trusted else 'status=LOST;pose_trusted=false;tf_frozen=true;tf_published=false')
        loc.publish(String(data=f'{fields};stamp_ns={ns if trusted else 0};epoch=1;generation=1;pose_revision=1'))

    node.create_timer(.02, tick)
    server = subprocess.Popen(['ros2', 'run', 'nav2_controller', 'controller_server',
                               '--ros-args', '--params-file', str(params), '-r', 'cmd_vel:=escape_test_cmd'],
                              start_new_session=True)

    def wait(predicate, timeout=5):
        deadline = time.monotonic() + timeout
        while not predicate():
            assert server.poll() is None and time.monotonic() < deadline, (diagnostics[-1:], commands[-3:])
            rclpy.spin_once(node, timeout_sec=.02)

    def result(future):
        wait(future.done, 10)
        return future.result()

    client = ActionClient(node, FollowPath, 'follow_path')
    try:
        service = node.create_client(ChangeState, 'controller_server/change_state')
        wait(service.service_is_ready, 12)
        for state in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            assert result(service.call_async(ChangeState.Request(transition=Transition(id=state)))).success
        wait(lambda: client.server_is_ready() and loc.get_subscription_count())
        # Enter an actual running epoch, then revoke before the second request.
        goal = FollowPath.Goal(controller_id='FollowPath')
        goal.path.header.frame_id = 'odom'
        for px, py in path:
            pose = PoseStamped()
            pose.header.frame_id = 'odom'
            pose.pose.position.x, pose.pose.position.y = px, py
            pose.pose.orientation.w = 1.
            goal.path.poses.append(pose)
        handle = result(client.send_goal_async(goal))
        assert handle.accepted
        done = handle.get_result_async()
        wait(lambda: diagnostics and diagnostics[-1].get('localization_gate') == 'running')
        trusted = False
        wait(lambda: diagnostics[-1].get('localization_gate') == 'untrusted')
        until = time.monotonic() + 1.1
        commands.clear()
        wait(lambda: time.monotonic() > until)
        assert commands and all(math.hypot(*cmd) < 1e-6 for cmd in commands)
        assert not done.done(), 'untrusted time consumed the build grace period'
        trusted = True
        if scenario in ('escape', 'drive'):
            wait(lambda: diagnostics[-1].get('recovery_active') == 'true')
            sample = diagnostics[-1]
            assert sample['localization_gate'] == 'await_validated_trajectory'
            assert sample['command_owner'] == 'recovery' and int(sample['execution_epoch']) > 1
            wait(lambda: any(math.hypot(*cmd) > .01 for cmd in commands))
            print('post-reset clearance', sample['recovery_clearance'], 'velocity', commands[-1])
            if scenario == 'drive':
                wait(lambda: any(d.get('recovery_exit') == 'escaped' for d in diagnostics), 2.)
                distance = math.hypot(x - start_x, y - start_y)
                print('escaped after', distance, 'm, position', x, y)
                assert distance > .15
                assert not done.done()
            trusted = False
            wait(lambda: diagnostics[-1]['localization_gate'] == 'untrusted' and commands[-1] == (0., 0.))
            result(handle.cancel_goal_async())
            assert result(done).status == GoalStatus.STATUS_CANCELED
        else:
            wait(done.done, 3)
            assert done.result().status == GoalStatus.STATUS_ABORTED
            assert not any(d['recovery_active'] == 'true' for d in diagnostics)
            if scenario != 'open':
                assert any(d['recovery_trigger'] == 'no_escape_direction' for d in diagnostics)
                assert max(int(d['recovery_failures']) for d in diagnostics) >= 2
            assert all(math.hypot(*cmd) < 1e-6 for cmd in commands)
    finally:
        if server.poll() is None:
            os.killpg(server.pid, signal.SIGINT)
            try:
                server.wait(timeout=4)
            except subprocess.TimeoutExpired:
                os.killpg(server.pid, signal.SIGKILL)
                server.wait()
        client.destroy()
        node.destroy_node()
        rclpy.shutdown()
