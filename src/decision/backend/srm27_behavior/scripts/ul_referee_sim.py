#!/usr/bin/env python3
"""Isolated RMUL red-side referee fixture. Never publishes hardware topics."""
import math
import os
from pathlib import Path
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rm_decision_interfaces.msg import (
    EventData, GameStatus, ProjectileAllowance, RfidStatus, Sefdefined,
)


class Match:
    """3V3 solo practice, in Gazebo seconds. Figures 3-5/6, sections 3.3.2 and 3.3.4."""

    def __init__(self):
        self.hp = 400.
        self.deaths = 0
        self.respawn = None
        self.weak = False
        self.progress = 0.
        self.elapsed = 0.
        self.started = False
        self.center_until = 0.
        self.owned = False

    def step(self, dt, x, y, damage=0):
        home = .30 <= x <= 2.80 and 6.30 <= y <= 8.30
        center = 4.80 <= x <= 7.80 and 2.80 <= y <= 5.80
        if not self.started:
            return home, center, False
        self.elapsed += dt
        if self.respawn is not None:
            if self.elapsed >= self.respawn:
                self.respawn, self.hp, self.weak = None, 80., True
        elif damage:
            self.hp = max(0., self.hp - damage)
            if self.hp == 0:
                self.deaths += 1
                self.respawn = self.elapsed + 5 * self.deaths
        elif home:
            self.weak = False
            self.hp = min(400., self.hp + 100 * dt)
        # RFID reports the card itself. The control-zone effect persists for
        # two seconds after losing the card (§3.3.5.3), except on death.
        if self.hp <= 0 or self.weak:
            self.center_until = 0.
        elif center:
            self.center_until = self.elapsed + 2.
        active = self.elapsed < self.center_until
        if active:
            self.progress = min(5., self.progress + dt)
        elif self.owned:
            self.progress = max(0., self.progress - dt)
        self.owned = self.progress >= 5 or (self.owned and self.progress > 0)
        return home, center, active


class Referee(Node):
    def __init__(self):
        super().__init__('ul_referee_sim')
        if not self.get_parameter('use_sim_time').value:
            raise RuntimeError('UL fixture requires Gazebo time')
        self.match = Match()
        self.pose = None
        self.last = None
        session = os.environ.get('SRM27_UL_CONTROL_DIR')
        self.control = Path(session) if session else None
        # Only the dashboard owns the per-launch start request. Standalone
        # simulated referees retain their automatic start on fresh truth.
        self.match.started = self.control is None
        self.create_subscription(Odometry, 'chassis_odometry_gt', self.observe, qos_profile_sensor_data)
        self.publishers_by_name = {
            k: self.create_publisher(cls, 'decision_sim/' + k, 5)
            for k, cls in [('identity', Sefdefined), ('game_status', GameStatus),
                           ('projectile_allowance', ProjectileAllowance),
                           ('rfid_status', RfidStatus), ('event_data', EventData)]}
        self.create_timer(.05, self.tick)

    def observe(self, msg):
        self.pose = msg.pose.pose.position
        self.received = time.monotonic()

    def tick(self):
        if self.pose is None or time.monotonic() - self.received > .5:
            return
        now = self.get_clock().now().nanoseconds * 1.e-9
        dt = 0. if self.last is None else max(0., min(.25, now - self.last))
        self.last = now
        if self.control:
            start_request = self.control / 'start'
            if start_request.is_file():
                try:
                    start_request.unlink()
                    if not self.match.started:
                        self.match.started = True
                        self.match.elapsed = 0.
                        dt = 0.
                        marker = self.control / 'started'
                        tmp = self.control / 'started.tmp'
                        tmp.write_text('started', encoding='ascii')
                        tmp.replace(marker)
                except OSError:
                    pass
        amount = 0
        if self.control:
            for cmd in self.control.glob('*.damage'):
                try:
                    value = int(cmd.read_text())
                    cmd.unlink()
                    if 1 <= value <= 400:
                        amount += value
                except (OSError, ValueError):
                    continue
        match = self.match
        home, center, active = match.step(dt, self.pose.x, self.pose.y, amount)
        remaining = max(0, math.ceil(300 - match.elapsed)) if match.started else 300
        data = {
            'game_status': GameStatus(game_type=4,
                                      game_progress=(5 if remaining == 0 else 4) if match.started else 1,
                                      stage_remain_time=remaining),
            'rfid_status': RfidStatus(friendly_supply_zone_non_overlap=int(home),
                                      center_gain_point_rmul=int(center)),
            'identity': Sefdefined(robot_id=7, robot_level=1, current_hp=int(match.hp),
                                   maximum_hp=400, power_management_chassis_output=int(match.hp > 0),
                                   power_management_gimbal_output=1, power_management_shooter_output=int(
                                       match.hp > 0 and not match.weak),
                                   chassis_power_limit=100, shooter_barrel_heat_limit=260,
                                   shooter_barrel_cooling_value=30),
            'event_data': EventData(center_control_valid=True, center_control=int(match.owned),
                                    supply_zone_rmul=int(home), center_gain_point_status=int(active)),
            'projectile_allowance': ProjectileAllowance(projectile_allowance_17mm=750),
        }
        for k, msg in data.items():
            self.publishers_by_name[k].publish(msg)


if __name__ == '__main__':
    rclpy.init()
    node = Referee()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
