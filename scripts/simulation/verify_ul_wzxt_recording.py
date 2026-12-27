#!/usr/bin/env python3
"""Check a complete ul_wzxt mission without accepting a restarted segment timer."""
import argparse
import json
import math
import re
from pathlib import Path

import yaml


def verify(recording, mission_log, mission, original, limit=17.0):
    data = json.loads(Path(recording).read_text())
    log = Path(mission_log).read_text()
    starts = re.findall(r'\[(\d+\.\d+)\].*\[1\.\.34/34\] 途径点模式', log)
    ends = re.findall(r'\[(\d+\.\d+)\].*\[终点 34/34\] 到达', log)
    failures = []
    if len(starts) != 1 or len(ends) != 1:
        failures.append('Missing unique start and successful completion for all 34 waypoints')
    elapsed = float(ends[-1]) - float(starts[0]) if starts and ends else None
    if elapsed is not None and elapsed >= limit:
        failures.append(f'Complete mission took {elapsed:.6f} s, required < {limit} s')
    if re.search(r'取消当前|重发剩余|检测到折返|任务失败|恢复 [1-9]\d* 次|恢复次数 [1-9]', log):
        failures.append('Mission cancellation, restart, failure, or BT recovery recorded')
    if '全部 34 个航点执行完毕' not in log:
        failures.append('Complete mission confirmation missing')
    recovery = max([int(row[1].get('recovery_enter_count', 0)) for row in data.get('mpc', [])] or [-1])
    if recovery != 0:
        failures.append(f'Controller recovery count {recovery}')
    speed = lambda rows: [math.hypot(float(row[1]), float(row[2])) for row in rows]
    command_speeds = speed(data.get('controller', []))
    truth_speeds = speed(data.get('truthVel', []))
    command_max = max(command_speeds, default=0.0)
    truth_max = max(truth_speeds, default=0.0)
    if not command_speeds or not truth_speeds:
        failures.append('Missing command or truth velocity samples')
    if max(command_max, truth_max) > 4.0 + 1e-6:
        failures.append('4 m/s speed limit exceeded')
    moving = [i for i, speed_value in enumerate(truth_speeds) if speed_value > 0.3]
    minimum_moving_speed = min(truth_speeds[moving[0]:moving[-1]+1]) if moving else 0.0
    if minimum_moving_speed < 0.05:
        failures.append('Intermediate stop detected in truth velocity samples')
    candidate = yaml.safe_load(Path(mission).read_text())['waypoints']
    reference = yaml.safe_load(Path(original).read_text())['waypoints']
    if len(candidate) != 34 or len(reference) != 34:
        failures.append('Waypoint count must remain 34')
    displacement = max((math.hypot(a['x']-b['x'], a['y']-b['y']) for a,b in zip(candidate, reference)), default=math.inf)
    if displacement > 0.3 + 1e-9:
        failures.append('Waypoint displacement exceeds 0.3 m')
    if not data.get('mpc') or not data.get('planner'):
        failures.append('Missing planner or controller diagnostics')
    return dict(passed=not failures, complete_mission_seconds=elapsed,
                controller_recovery_count=recovery, command_max_speed=command_max,
                truth_max_speed=truth_max, minimum_moving_speed=minimum_moving_speed,
                maximum_waypoint_displacement=displacement,
                recording=str(recording), mission_log=str(mission_log), failures=failures,
                limitations=['Velocity and recovery checks use recorded samples. Review runtime logs and collision clearance separately.'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording')
    parser.add_argument('--mission-log', required=True)
    parser.add_argument('--mission', default='missions/ul_wzxt_dongshao_waypoints.yaml')
    parser.add_argument('--original', default='missions/ul_wzxt_waypoints.yaml')
    parser.add_argument('--limit', type=float, default=17.0)
    parser.add_argument('--output')
    args = parser.parse_args()
    report = verify(args.recording, args.mission_log, args.mission, args.original, args.limit)
    result = json.dumps(report, ensure_ascii=False, indent=2)
    print(result)
    if args.output:
        Path(args.output).write_text(result+'\n')
    raise SystemExit(0 if report['passed'] else 1)


if __name__ == '__main__':
    main()
