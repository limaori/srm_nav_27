#!/usr/bin/env python3
"""Displace the RMUL model or observe a debug-console localization disturbance."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path
import re
import subprocess

import rclpy
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from srm27_minco_interfaces.msg import MincoPathRequest, MincoTrajectory
from std_msgs.msg import String
from std_srvs.srv import Trigger

from rmul_recovery_report import evaluate, read
from run_rmul_avoidance import Circuit, check_simulation, sec


def service(name, kind, request):
    response = subprocess.check_output([
        'ign', 'service', '-s', '/world/default/' + name, '--reqtype', 'ignition.msgs.' + kind,
        '--reptype', 'ignition.msgs.Boolean', '--timeout', '2000', '--req', request],
        timeout=5, text=True)
    if 'data: true' not in response:
        raise RuntimeError(f'Gazebo {name} failed: {response}')


def move_model(dx, dy, dyaw):
    # Pause only for the read-modify-write of the *model*. Its root rotates,
    # and reading it live would introduce a random extra yaw during the CLI call.
    name = 'red_standard_robot1'
    def read_pose():
        output = subprocess.check_output(['ign', 'model', '-m', name, '-p'], timeout=5, text=True)
        xyz, rpy = re.findall(r'\[([-0-9. ]+)\]', output.split('RPY (rad)')[-1])
        return (*map(float, xyz.split()), *map(float, rpy.split()))

    try:
        service('control', 'WorldControl', 'pause: true')
        previous = read_pose()
        pose = read_pose()
        if pose != previous:
            raise RuntimeError('Model continued moving during pause')
        x, y, z, roll, pitch, yaw = pose
        if max(abs(roll), abs(pitch)) > .05:
            raise RuntimeError('Only displace a level robot')
        yaw += math.radians(dyaw)
        if not (0.4 <= x+dx <= 12.2 and .4 <= y+dy <= 8.15 and -.02 < z < .02):
            raise RuntimeError('Only displace a level robot inside the arena')
        service('set_pose', 'Pose',
                f'name: "{name}" position: {{x:{x+dx} y:{y+dy} z:{z}}} '
                f'orientation: {{z:{math.sin(yaw/2)} w:{math.cos(yaw/2)}}}')
    finally:
        service('control', 'WorldControl', 'pause: false')


class Recovery(Circuit):
    def __init__(self, stream):
        super().__init__(stream)
        self.create_subscription(Odometry, 'odometry', self.odometry, qos_profile_sensor_data)
        self.create_subscription(MincoPathRequest, 'planning/follow_path',
                                 lambda m: self.save('request', self.now(), m.goal_epoch,
                                                     m.path_version), 50)
        self.create_subscription(MincoTrajectory, 'planning/minco_trajectory',
                                 lambda m: self.save('traj', self.now(), m.goal_epoch,
                                                     m.path_version, sec(m.header.stamp)),
                                 qos_profile_sensor_data)
        self.speed = None
        self.reset = self.create_client(Trigger, 'localization_reset')

    def watch_console(self, seconds):
        def observe(msg):
            event = json.loads(msg.data).get('last')
            if event and self.speed is not None and 'inject' not in self.received:
                if not -.1 <= self.now() - event['sim_s'] <= .65:
                    return
                self.save('console', event['sim_s'], event)
                self.save('inject', event['sim_s'], event['dx'], event['dy'], event['yaw_deg'])
        self.create_subscription(String, 'zlio_bridge/sim_disturbance', observe, 10)
        if not self.wait(65., lambda: 'console' in self.received):
            raise RuntimeError('No new debug-console disturbance')
        self.elapse(seconds)

    def ground_truth(self, msg):
        super().ground_truth(msg)
        self.speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)

    def odometry(self, msg):
        if msg.header.frame_id != 'odom' or msg.child_frame_id != 'gimbal_yaw':
            raise RuntimeError('Unexpected odometry frames')
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        self.save('odom', sec(msg.header.stamp), p.x, p.y, yaw)

    def elapse(self, seconds):
        end = self.now() + seconds
        if not self.wait(3*seconds+10, lambda: self.now() >= end):
            raise RuntimeError('Simulation clock stalled')

    def inject(self, args):
        if args.reset and (self.speed is None or self.speed > .10):
            raise RuntimeError('Coordinated reset requires a parked robot')
        self.save('inject', self.now(), *args.delta)
        if any(args.delta):
            with ThreadPoolExecutor(max_workers=1) as pool:
                moved = pool.submit(move_model, *args.delta)
                self.wait(22., moved.done)
                moved.result(timeout=1.)
        if args.reset:
            # Gazebo reports the set_pose step itself as a velocity spike for one tick.
            if any(args.delta):
                self.elapse(.10)
            if self.speed is None or self.speed > .10:
                raise RuntimeError('Coordinated reset requires a parked robot')
            if not self.reset.wait_for_service(timeout_sec=2.):
                raise RuntimeError('Reset service unavailable')
            future = self.reset.call_async(Trigger.Request())
            if not self.wait(3., future.done) or not future.result().success:
                raise RuntimeError('Coordinated reset rejected')
            self.save('reset', self.now())
        self.elapse(args.observe)

    def run(self, args):
        if not args.goal:
            self.inject(args)
            return
        if not self.action.wait_for_server(timeout_sec=5.):
            raise RuntimeError('Navigation server unavailable')
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = args.goal
        goal.pose.pose.orientation.w = 1.
        self.save('goal', self.now(), *args.goal)
        pending = self.action.send_goal_async(goal)
        if not self.wait(5., pending.done) or not pending.result().accepted:
            raise RuntimeError('Goal rejected')
        handle = pending.result()
        result = handle.get_result_async()
        # The result can arrive while we are still observing the disturbance.
        result.add_done_callback(lambda f: self.save('result', self.now(), f.result().status))
        deadline = self.now()+24.
        try:
            if not self.wait(6., lambda: self.speed > .30) or result.done():
                raise RuntimeError('Robot did not start moving')
            self.inject(args)
            self.wait(35., lambda: result.done() or self.now() >= deadline)
        finally:
            if not result.done():
                self.wait(3., handle.cancel_goal_async().done)
                self.wait(3., result.done)
        self.elapse(2.5)
        if 'result' not in self.received:
            self.save('result', self.now(), 0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--delta', type=float, nargs=3, default=(0., 0., 0.),
                        metavar=('DX', 'DY', 'YAW_DEG'))
    parser.add_argument('--reset', action='store_true')
    parser.add_argument('--watch-console', action='store_true',
                        help='Observe one new automatic or manual console injection for up to 65 s')
    parser.add_argument('--goal', type=float, nargs=2, metavar=('X', 'Y'))
    parser.add_argument('--observe', type=float, default=10.)
    args = parser.parse_args()
    if args.watch_console and (args.goal or args.reset or any(args.delta)):
        parser.error('--watch-console is observation-only')
    if not any(args.delta) and not args.reset and not args.watch_console:
        parser.error('Specify --delta DX DY YAW_DEG, --reset or --watch-console')
    if args.reset and args.goal:
        parser.error('Use a physical displacement for tests in motion')
    if args.goal and not all(math.isfinite(x) for x in args.goal):
        parser.error('Invalid navigation goal')
    if not all(math.isfinite(x) for x in args.delta) or not 3 <= args.observe <= 60:
        parser.error('Invalid displacement or observation time')
    config = check_simulation()
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output / 'config.json').write_text(json.dumps(config, indent=2))
    rclpy.init()
    with (args.output / 'obs.jsonl').open('w', buffering=1) as stream:
        node = Recovery(stream)
        try:
            if args.watch_console:
                node.watch_console(args.observe)
            else:
                if not node.wait(30., lambda: node.ready() and node.state and node.state[0] == 'NORMAL'):
                    raise RuntimeError('Robot not spinning with trusted localization')
                node.elapse(.8)
                node.run(args)
        finally:
            node.destroy_node()
            rclpy.shutdown()
    report = evaluate(read(args.output))
    (args.output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report))
    if not report['passed']:
        raise SystemExit('Recovery not verified')


if __name__ == '__main__':
    main()
