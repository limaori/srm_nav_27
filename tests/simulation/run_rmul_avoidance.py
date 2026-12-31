#!/usr/bin/env python3
"""Run a seeded 2027 circuit on an already running debug-console simulation."""
import argparse
import json
import math
from pathlib import Path
import shutil
import time
from urllib.request import urlopen

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist, TwistStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path as RosPath
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, JointState
from srm27_minco_interfaces.msg import PassageHeading, PassageHeadingFeedback, PassageState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from arena_geometry import circuit, rmuc_circuit
from rmul_avoidance_report import (
    evaluate, forbidden_samples, mobility_summary, rmul_forbidden_zones, scene_description,
)

ROOT = Path(__file__).resolve().parents[2]


def check_simulation(*, clear=False):
    with urlopen('http://127.0.0.1:8765/api/launch/status', timeout=5) as request:
        status = json.load(request)
    config = status.get('config', {})
    world = config.get('world')
    if world not in ('rmul_2027', 'rmuc_2027'):
        raise RuntimeError('Select an RMUL or RMUC 2027 simulation')
    expected = dict(mode='sim', task='navigation', map=world, world=world,
                    robot_model='dongshao', dongshao_mode='normal', dynamic_obstacles=not clear,
                    rviz=True, gazebo_gui=False, behavior=True, behavior_tree='test_rmul_avoidance',
                    localization_mode='lio', localization_frontend='zlio', backend_enabled=True,
                    localization_backend='zloc_backend', backend_optimization='prior',
                    planner_frontend='yastar', planner_backend='minimum_snap', controller='minco_mpc')
    if status.get('state') != 'running' or any(config.get(k) != v for k, v in expected.items()):
        traffic = 'without cars' if clear else 'with five cars'
        raise RuntimeError(f'Start 2027 avoidance {traffic} in the debug console with RViz only')
    return config


def sec(stamp):
    return stamp.sec + stamp.nanosec * 1.e-9


class Circuit(Node):
    def __init__(self, stream):
        super().__init__('rmul_circuit', namespace='/red_standard_robot1',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.stream = stream
        self.action = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.wz = self.gimbal = 0.
        self.received = set()
        self.state = None
        self.create_subscription(String, 'backend_node/localization_state', self.status,
                                 QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(DiagnosticArray, 'FollowPath/diagnostics', self.diagnostic,
                                 qos_profile_sensor_data)
        self.create_subscription(Imu, 'chassis_imu', self.imu, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, 'gimbal_yaw_rate', self.rate, qos_profile_sensor_data)
        recording = QoSProfile(depth=300, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(TFMessage, 'tf', self.tf, recording)
        self.create_subscription(Odometry, 'odometry', self.odometry, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'chassis_odometry_gt', self.ground_truth, recording)
        self.create_subscription(JointState, 'joint_states', self.joints, recording)
        self.create_subscription(PassageState, 'passage/state', self.passage, recording)
        self.create_subscription(RosPath, 'plan', self.plan, recording)
        self.create_subscription(PassageHeading, 'passage/heading_request', self.heading_request, 100)
        self.create_subscription(PassageHeadingFeedback, 'passage/heading_feedback',
                                 self.heading_feedback, 100)
        self.create_subscription(String, 'avoidance/status',
                                 lambda m: self.save('avoidance', self.now(), json.loads(m.data)),
                                 recording)
        self.create_subscription(String, 'dynamic_tracks',
                                 lambda m: self.save('tracks', self.now(), json.loads(m.data)),
                                 recording)
        for topic, label in [('cmd_vel_before_avoidance', 'raw'), ('cmd_vel_nav_fake', 'safe')]:
            self.create_subscription(Twist, topic,
                                     lambda m, k=label: self.save(k, self.now(), m.linear.x, m.linear.y),
                                     qos_profile_sensor_data)

    def plan(self, msg):
        frame = msg.header.frame_id
        if any(p.header.frame_id not in ('', frame) for p in msg.poses):
            frame = ''
        self.save('plan', sec(msg.header.stamp), frame,
                  [[p.pose.position.x, p.pose.position.y] for p in msg.poses])

    def diagnostic(self, msg):
        for status in msg.status:
            values = {kv.key: kv.value for kv in status.values}
            self.save('control', self.now(), {k: values[k] for k in (
                'trajectory_id', 'path_version', 'execution_epoch', 'localization_gate',
                'planning_result', 'external_validation_result', 'command_owner', 'stop_reason') if k in values})

    def status(self, msg):
        fields = dict(k.split('=', 1) for k in msg.data.split(';') if '=' in k)
        state = (fields['status'], int(fields['epoch']), int(fields['generation']))
        if self.state != state:
            if state[0] in ('SUSPECT', 'LOST') or self.state and self.state[0] in ('SUSPECT', 'LOST'):
                print(self.now(), state, fields.get('reason'), flush=True)
            self.state = state
        self.save('state', self.now(), *state, fields['pose_trusted'], fields['tf_frozen'],
                  int(fields['stamp_ns'])*1.e-9)

    def now(self):
        return self.get_clock().now().nanoseconds * 1.e-9

    def save(self, key, stamp, *values):
        self.received.add(key)
        print(json.dumps([key, round(stamp, 6), *values], separators=(',', ':')), file=self.stream)

    def imu(self, msg):
        self.wz = msg.angular_velocity.z

    def rate(self, msg):
        self.gimbal = msg.twist.angular.z

    def joints(self, msg):
        joints = dict(zip(msg.name, msg.position))
        if 'big_pitch_joint' in joints and 'small_pitch_joint' in joints:
            self.save('pitch', sec(msg.header.stamp), joints['big_pitch_joint'],
                      joints['small_pitch_joint'])

    def passage(self, msg):
        self.save('passage', sec(msg.stamp), msg.phase, msg.lane_index, msg.direction,
                  msg.lower_gimbal_requested, msg.committed, msg.under_beam)

    def heading_request(self, msg):
        self.save('request', sec(msg.stamp), msg.request_id, msg.enabled, msg.lower_gimbal,
                  msg.yaw, msg.align_yaw)

    def heading_feedback(self, msg):
        self.save('feedback', sec(msg.stamp), msg.request_id, msg.aligned, msg.gimbal_lowered,
                  msg.ready, msg.yaw_rate_command)

    def tf(self, msg):
        for tf in msg.transforms:
            if tf.child_frame_id == 'odom' and tf.header.frame_id == 'map':
                p, q = tf.transform.translation, tf.transform.rotation
                yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
                self.save('tf', sec(tf.header.stamp), p.x, p.y, yaw)

    def odometry(self, msg):
        if msg.header.frame_id != 'odom' or msg.child_frame_id != 'gimbal_yaw':
            raise RuntimeError('Unexpected odometry frames')
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        self.save('odom', sec(msg.header.stamp), p.x, p.y, yaw)

    def ground_truth(self, msg):
        p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        heading = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        self.save('gt', sec(msg.header.stamp), p.x, p.y, heading, math.hypot(v.linear.x, v.linear.y),
                  v.angular.z, self.wz, self.gimbal)

    def wait(self, seconds, condition=lambda: False):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not condition():
            rclpy.spin_once(self, timeout_sec=.04)
        return condition()

    def ready(self):
        return (self.now() > 0 and self.received >= {'tf', 'gt', 'tracks'}
                and abs(self.wz - 8.) < .35 and abs(self.gimbal + math.radians(150)) < .15)

    def navigate(self, x, y):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.w = 1.
        self.save('goal', self.now(), x, y)
        pending = self.action.send_goal_async(goal)
        if not self.wait(6., pending.done) or not pending.result().accepted:
            raise RuntimeError('Navigation goal was not accepted')
        handle = pending.result()
        result = handle.get_result_async()
        deadline = self.now() + 24.
        last_tick, progress = self.now(), time.monotonic()

        def finished():
            nonlocal last_tick, progress
            now = self.now()
            if now > last_tick:
                last_tick, progress = now, time.monotonic()
            return result.done() or now >= deadline or time.monotonic() - progress > 10.

        try:
            # The large RMUC mesh can run below 0.25x. Keep the same 24 simulation
            # seconds per action and a separate watchdog for a stalled simulator.
            self.wait(240., finished)
        finally:
            if not result.done():
                self.wait(3., handle.cancel_goal_async().done)
                self.wait(3., result.done)
        status = result.result().status if result.done() else 0
        self.save('result', self.now(), status)
        print(f'{self.now():.2f}s goal ({x}, {y}) status {status}', flush=True)
        self.wait(.30)
        return status == 4


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--seed', type=int, required=True)
    parser.add_argument('--clear', action='store_true',
                        help='run the same course on a simulation launched without obstacle cars')
    args = parser.parse_args()
    config = check_simulation(clear=args.clear)
    route = dict(seed=args.seed, passage_model=scene_description(config['world'])['passage_model'])
    if config['world'] == 'rmuc_2027':
        points, required = rmuc_circuit(args.seed)
    else:
        points, required = circuit(args.seed), ['north']
        route['forbidden_zones'] = rmul_forbidden_zones()
        if forbidden_samples(points, route['forbidden_zones']):
            raise ValueError('RMUL circuit requests a point inside a forbidden zone')
    route.update(points=points, required_tunnels=required)
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output / 'config.json').write_text(json.dumps(config, indent=2))
    (args.output / 'route.json').write_text(json.dumps(route))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    with (args.output / 'obs.jsonl').open('w', buffering=1) as stream:
        node = Circuit(stream)
        try:
            if not node.action.wait_for_server(timeout_sec=35) or not node.wait(35., node.ready):
                raise RuntimeError('No fresh simulation with the requested rotation rates')
            node.wait(1.2)
            print('seed', args.seed, 'route', points, flush=True)
            for point in points:
                if not node.navigate(*point):
                    break
            # Let the simulation clock and final truth samples pass the action result.
            # Each car also flushes every 25 samples at 50 Hz of simulation time.
            flush_after = node.now() + .55
            if not node.wait(12., lambda: node.now() >= flush_after):
                raise RuntimeError('Simulation did not advance enough to flush telemetry')
            if not args.clear:
                for i in range(1, 6):
                    name = f'random_obstacle_legacy_{i}.csv'
                    shutil.copyfile(ROOT / '.sim_run/obstacles' / name, args.output / name)
        finally:
            node.destroy_node()
            rclpy.shutdown()
    report = evaluate(args.output)
    (args.output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
    events = report['events']
    print({k: v for k, v in report.items() if k not in ('events', 'mobility', 'goal_results')},
          'passed', sum(e['passed'] for e in events), '/', len(events))
    for result in report['goal_results']:
        if not result['arrived']:
            print('Missed goal', result)
    print('mobility', mobility_summary([report]))
    if not report['complete']:
        raise SystemExit('Incomplete circuit')
    timing = report['motion'].get('passage_timing', [])
    if (any(not event['ordered'] for event in timing) or
            sum(event['entry_s'] is not None for event in timing) < len(report['tunnels'])):
        raise SystemExit('Missing or out-of-order fold, yaw or entry feedback')


if __name__ == '__main__':
    main()
