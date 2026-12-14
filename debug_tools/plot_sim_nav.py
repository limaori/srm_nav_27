#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""SRM27 仿真导航示波器。

用途：在仿真时把“控制器输出 -> 导航/平滑器 -> mux 最终指令 -> 里程计实际速度”
画在同一时间轴上，界面风格与 debug_tools/plot_vxvywz.py 的实车速度示波一致。
工具只读 ROS 话题，不发布速度、不修改导航参数。

默认话题（仿真 start_sim_nav.sh 的 red_standard_robot1 命名空间）：
  cmd_vel_controller   MINCO 控制器原始输出
  cmd_vel_nav_fake      fakeyaw 平滑器输出（导航出口）
  cmd_vel_nav_body      fake_vel_transform 转换后的导航速度
  cmd_vel_sim           mux 最终发给 Gazebo 的速度
  odometry              Gazebo/真值实际速度
  rotation_cmd          决策层自转请求

用法：
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  ./debug_tools/plot_sim_nav.py
  ./debug_tools/plot_sim_nav.py --namespace red_standard_robot1 --window 30
  ./debug_tools/plot_sim_nav.py --duration 60 --csv /tmp/rmul_slalom_scope.csv
  ./debug_tools/plot_sim_nav.py --headless --duration 30 --save /tmp/sim_scope.png

如果使用根命名空间，传 --namespace ""。
"""

import argparse
import csv
import math
import os
import sys
import time
from collections import deque
from pathlib import Path


def _prepare_mpl():
    try:
        from _common import prepare_matplotlib_env, setup_cjk_font
        prepare_matplotlib_env()
        setup_cjk_font()
    except ImportError:
        pass


def topic(namespace, name):
    ns = namespace.strip('/')
    return f'/{ns}/{name}' if ns else f'/{name}'


class SimScope:
    def __init__(self, args):
        import rclpy
        from rclpy.node import Node
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry

        self.rclpy = rclpy
        rclpy.init(args=None)
        self.node = Node('sim_nav_scope')
        self.args = args
        self.started = time.monotonic()
        self.last_sample = -1.0
        self.latest = {name: None for name in ('controller', 'nav_fake', 'nav_body', 'sim', 'actual', 'rotation')}
        self.history = deque(maxlen=max(100, int(args.window * args.sample_hz * 1.5)))
        self.csv_file = None
        self.csv_writer = None

        qos = 10
        self.subs = []
        self.subs.append(self.node.create_subscription(
            Twist, topic(args.namespace, args.controller_topic),
            lambda msg: self._twist('controller', msg), qos))
        self.subs.append(self.node.create_subscription(
            Twist, topic(args.namespace, args.nav_fake_topic),
            lambda msg: self._twist('nav_fake', msg), qos))
        self.subs.append(self.node.create_subscription(
            Twist, topic(args.namespace, args.nav_body_topic),
            lambda msg: self._twist('nav_body', msg), qos))
        self.subs.append(self.node.create_subscription(
            Twist, topic(args.namespace, args.sim_topic),
            lambda msg: self._twist('sim', msg), qos))
        self.subs.append(self.node.create_subscription(
            Odometry, topic(args.namespace, args.odom_topic),
            lambda msg: self._odom('actual', msg), qos))
        self.subs.append(self.node.create_subscription(
            Twist, topic(args.namespace, args.rotation_topic),
            lambda msg: self._twist('rotation', msg), qos))

        if args.csv:
            self._open_csv(args.csv)

    @staticmethod
    def _vec(msg):
        return (float(msg.linear.x), float(msg.linear.y), float(msg.angular.z))

    def _twist(self, key, msg):
        self.latest[key] = self._vec(msg)

    def _odom(self, key, msg):
        v = msg.twist.twist
        self.latest[key] = (float(v.linear.x), float(v.linear.y), float(v.angular.z))

    def _open_csv(self, path):
        try:
            Path(path).parent.mkdir(parents=True, exist_ok=True)
            self.csv_file = open(path, 'w', newline='', encoding='utf-8')
            fields = ['t']
            for key in self.latest:
                fields += [f'{key}_vx', f'{key}_vy', f'{key}_wz', f'{key}_speed']
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(fields)
            self.csv_file.flush()
        except OSError as exc:
            print(f'[警告] 无法写 CSV {path}: {exc}', file=sys.stderr)

    @staticmethod
    def _speed(v):
        return '' if v is None else math.hypot(v[0], v[1])

    def sample(self):
        now = time.monotonic()
        if self.last_sample >= 0 and now - self.last_sample < 1.0 / self.args.sample_hz:
            return None
        self.last_sample = now
        row = {'t': now - self.started}
        for key, value in self.latest.items():
            row[key] = value
        self.history.append(row)
        if self.csv_writer:
            out = [f'{row["t"]:.6f}']
            for key in self.latest:
                value = row[key]
                out += ['' if value is None else f'{value[0]:.9g}',
                        '' if value is None else f'{value[1]:.9g}',
                        '' if value is None else f'{value[2]:.9g}',
                        '' if value is None else f'{self._speed(value):.9g}']
            self.csv_writer.writerow(out)
            self.csv_file.flush()
        return row

    def ready_summary(self):
        names = {
            'controller': self.args.controller_topic,
            'nav_fake': self.args.nav_fake_topic,
            'nav_body': self.args.nav_body_topic,
            'sim': self.args.sim_topic,
            'actual': self.args.odom_topic,
            'rotation': self.args.rotation_topic,
        }
        return ', '.join(f'{key}={topic(self.args.namespace, value)}' for key, value in names.items())

    def close(self):
        if self.csv_file:
            self.csv_file.close()
        self.node.destroy_node()
        self.rclpy.shutdown()


def _values(history, key, component):
    xs, ys = [], []
    for row in history:
        value = row.get(key)
        if value is not None:
            xs.append(row['t'])
            ys.append(value[component])
    return xs, ys


def _speed_values(history, key):
    xs, ys = [], []
    for row in history:
        value = row.get(key)
        if value is not None:
            xs.append(row['t'])
            ys.append(math.hypot(value[0], value[1]))
    return xs, ys


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--namespace', '-n', default='red_standard_robot1')
    parser.add_argument('--window', type=float, default=20.0, help='图上显示最近多少秒')
    parser.add_argument('--sample-hz', type=float, default=50.0)
    parser.add_argument('--plot-hz', type=float, default=20.0)
    parser.add_argument('--duration', type=float, default=0.0, help='采集秒数，0 表示直到 Ctrl+C')
    parser.add_argument('--csv', default='', help='同时保存对齐后的 CSV')
    parser.add_argument('--save', nargs='?', const='', default=None, help='退出时保存 PNG；不带路径则保存到当前目录')
    parser.add_argument('--headless', action='store_true', help='无窗口运行，必须配合 --duration，保存最终 PNG')
    parser.add_argument('--controller-topic', default='cmd_vel_controller')
    parser.add_argument('--nav-fake-topic', default='cmd_vel_nav_fake')
    parser.add_argument('--nav-body-topic', default='cmd_vel_nav_body')
    parser.add_argument('--sim-topic', default='cmd_vel_sim')
    parser.add_argument('--odom-topic', default='odometry')
    parser.add_argument('--rotation-topic', default='rotation_cmd')
    args = parser.parse_args()
    if args.window <= 0 or args.sample_hz <= 0 or args.plot_hz <= 0:
        parser.error('--window/--sample-hz/--plot-hz 必须大于 0')
    if args.headless and args.duration <= 0:
        parser.error('--headless 必须指定 --duration')

    _prepare_mpl()
    try:
        import matplotlib
        if args.headless:
            matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from matplotlib.animation import FuncAnimation
    except ImportError as exc:
        print(f'[错误] 需要 matplotlib: {exc}', file=sys.stderr)
        return 2

    scope = SimScope(args)
    print('[仿真示波] 只读模式，不发布速度。')
    print(f'[仿真示波] {scope.ready_summary()}')
    if args.csv:
        print(f'[仿真示波] CSV: {args.csv}')

    fig, axes = plt.subplots(5, 1, figsize=(13, 11), sharex=True)
    fig.canvas.manager.set_window_title('SRM27 仿真导航示波器') if not args.headless else None
    lines = {}
    save_done = {'value': False}
    specs = [
        ('vx', 0, '平移 vx (m/s)'),
        ('vy', 1, '平移 vy (m/s)'),
        ('speed', None, '合速度 |v| (m/s)'),
        ('wz', 2, '角速度 wz (rad/s)'),
        ('error', None, '速度误差：cmd_vel_sim - odometry (m/s)'),
    ]
    palette = {'controller': 'tab:blue', 'nav_fake': 'tab:orange', 'nav_body': 'tab:purple',
               'sim': 'tab:red', 'actual': 'tab:green', 'rotation': 'tab:brown'}
    labels = {'controller': '控制器', 'nav_fake': '导航/fakeyaw', 'nav_body': '导航/body',
              'sim': 'mux最终指令', 'actual': '实际里程计', 'rotation': '自转请求'}
    for ax, (kind, component, ylabel) in zip(axes, specs):
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.25)
        if kind == 'error':
            lines['error_vx'], = ax.plot([], [], 'k-', label='vx误差')
            lines['error_vy'], = ax.plot([], [], 'c-', label='vy误差')
        else:
            keys = ('controller', 'nav_fake', 'nav_body', 'sim', 'actual')
            if kind == 'wz':
                keys = ('controller', 'nav_fake', 'sim', 'actual', 'rotation')
            for key in keys:
                lines[f'{kind}_{key}'], = ax.plot([], [], color=palette[key], label=labels[key])
        ax.legend(loc='upper left', ncol=3, fontsize=8)
    axes[-1].set_xlabel('采样时间 (s)')
    fig.suptitle('SRM27 仿真导航示波器（命令链 vs 实际反馈）')
    fig.tight_layout(rect=(0, 0, 1, 0.97))

    def redraw(_=None):
        # 在 matplotlib 线程中主动泵 ROS 回调，避免再开一个 ROS 线程。
        for _ in range(8):
            scope.rclpy.spin_once(scope.node, timeout_sec=0.0)
        scope.sample()
        history = list(scope.history)
        if not history:
            return tuple(lines.values())
        end = history[-1]['t']
        begin = max(0.0, end - args.window)
        history = [row for row in history if row['t'] >= begin]
        for kind, component, _ in specs[:-1]:
            for key in ('controller', 'nav_fake', 'nav_body', 'sim', 'actual', 'rotation'):
                line = lines.get(f'{kind}_{key}')
                if line is None:
                    continue
                x, y = (_speed_values(history, key) if kind == 'speed'
                        else _values(history, key, component))
                line.set_data(x, y)
        cmd = history
        x = [row['t'] for row in cmd if row.get('sim') is not None and row.get('actual') is not None]
        evx = [row['sim'][0] - row['actual'][0] for row in cmd if row.get('sim') is not None and row.get('actual') is not None]
        evy = [row['sim'][1] - row['actual'][1] for row in cmd if row.get('sim') is not None and row.get('actual') is not None]
        lines['error_vx'].set_data(x, evx)
        lines['error_vy'].set_data(x, evy)
        for ax in axes:
            ax.relim()
            ax.autoscale_view(scalex=False, scaley=True)
            ax.set_xlim(begin, max(begin + args.window, end))
        fig.canvas.draw_idle()
        if args.duration > 0 and end >= args.duration:
            if args.save is not None and not save_done['value']:
                _save(fig, args.save)
                save_done['value'] = True
            plt.close(fig)
        return tuple(lines.values())

    try:
        if args.headless:
            deadline = time.monotonic() + args.duration
            while time.monotonic() < deadline:
                scope.rclpy.spin_once(scope.node, timeout_sec=0.01)
                redraw()
                time.sleep(max(0.0, 1.0 / args.plot_hz))
            if args.save is not None and not save_done['value']:
                _save(fig, args.save)
                save_done['value'] = True
        else:
            animation = FuncAnimation(fig, redraw, interval=1000.0 / args.plot_hz, cache_frame_data=False)
            plt.show(block=True)
            if args.save is not None and not save_done['value']:
                _save(fig, args.save)
                save_done['value'] = True
    except KeyboardInterrupt:
        if args.save is not None and not save_done['value']:
            _save(fig, args.save)
            save_done['value'] = True
    finally:
        scope.close()
    return 0


def _save(fig, value):
    default_dir = Path(__file__).resolve().parents[1] / 'user_test_log'
    if value:
        path = Path(value).expanduser()
    else:
        path = default_dir / f'sim_nav_scope_{time.strftime("%Y%m%d_%H%M%S")}.png'
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)
    print(f'[仿真示波] 图像已保存: {path}')


if __name__ == '__main__':
    raise SystemExit(main())
