#!/usr/bin/env python3
"""Run one RMUL centre approach via the local debug console and print a JSON summary.

Run with the console idle. The simulation uses RViz only. No ROS bag or console
recording is started. Truth and contact data are used exclusively for scoring.
"""
import argparse
from collections import defaultdict
import csv
import json
import math
from pathlib import Path
import subprocess
import time
from urllib.request import Request, urlopen

import numpy as np


ROOT = Path(__file__).resolve().parents[2]
CONSOLE = 'http://127.0.0.1:8765'
CONTACTS = ROOT / '.sim_run/obstacles'
POINTS = [[1.05, 4.00], [1.60, 1.85], [4.40, 1.85], [6.25, 1.85], [6.30, 4.30]]
CONFIG = dict(
    mode='sim', task='navigation', world='rmul_2027', map='rmul_2027',
    robot_model='dongshao', dongshao_mode='normal', localization_mode='lio',
    localization_frontend='zlio', localization_backend='zloc_backend',
    backend_enabled=True, backend_optimization='prior_loop', prior_pcd='',
    zloc_prior_map='maps/pcd/map_bundles/rmul_2027_dongshao',
    mapping_frontend='point_lio', mapping_name='rmul_2027',
    planner_frontend='yastar', planner_backend='minimum_snap', controller='minco_mpc',
    behavior_tree='rmul_2027', ul_route='passage', ul_sim_referee=True,
    behavior=True, joy=False, rviz=True, gazebo_gui=False, record_bag=False,
    save_pcd=False, start_chassis=False, disturb_localization_on_start=False)


def api(path, data=None):
    payload = None if data is None else json.dumps(data).encode()
    request = Request(f'{CONSOLE}/api/{path}', payload,
                      {'Origin': CONSOLE, 'Content-Type': 'application/json'})
    with urlopen(request, timeout=55) as response:
        return json.load(response)


def processes():
    return set(subprocess.check_output(['ps', '-eo', 'comm='], text=True).splitlines())


def recording_active():
    # A completed recording stays "stopped" even after it has been saved.
    return api('record/status')['state'] not in ('idle', 'stopped')


def check_idle():
    if (api('launch/status')['state'] != 'stopped' or recording_active()
            or processes().intersection({'rviz2', 'planner_server', 'controller_serv',
                                         'cloud_avoidance', 'ign gazebo', 'gz sim', 'frontend'})):
        raise RuntimeError('Stop the existing simulation and recording before starting the test')


def ordered_waypoints(path):
    if not path:
        return False
    gaps = np.linalg.norm(np.asarray(path)[:, None, :] - np.asarray(POINTS), axis=2)
    return bool(np.all(gaps.min(axis=0) < 1.e-5) and np.all(np.diff(gaps.argmin(axis=0)) > 0))


def contact_stats(files, start, end, finish):
    count = 0
    before, after = set(), set()
    for path in files:
        last = None
        with path.open() as stream:
            for row in csv.DictReader(stream):
                t = float(row['t'])
                if not start <= t <= finish or not int(row['ego_contact']):
                    continue
                if t <= end:
                    if last is None or t - last > .25:
                        count += 1
                    last = t
                    before.add(t)
                else:
                    after.add(t)
    return dict(contacts=count, contact_s=round(.02 * len(before), 3),
                post_goal_contact_s=round(.02 * len(after), 3))


def motion_stats(truth, start, end):
    """Count sustained physical stops before arrival, excluding the terminal dwell."""
    slow = longest = total = distance = 0.
    for a, b in zip(truth, truth[1:]):
        dt = b[7] - a[7]
        if not start <= a[7] < end or not 0. < dt <= .20:
            slow = 0.
            continue
        ds = math.dist(a[1:3], b[1:3])
        distance += ds
        if ds < .15 * dt:
            previous = slow
            slow += dt
            longest = max(longest, slow)
            if slow >= .30 - 1.e-6:
                total += slow if previous < .30 - 1.e-6 else dt
        else:
            slow = 0.
    return dict(path_m=round(distance, 3), stopped_s=round(total, 3),
                longest_low_speed_s=round(longest, 3))


def arrived(status):
    return (status.get('arrived') and status.get('rfid_center') and status.get('motion_permit')
            and not status.get('nav_fault'))


def arrival_times(rows, stamp, start):
    """Use the same event order when stopping a trial and scoring the result."""
    first = stable = None
    nav = 0
    events = sorted([(r[0], 0, r) for r in rows['nav']] +
                    [(r[0], 1, r) for r in rows['decision']], key=lambda q: q[:2])
    for _, kind, row in events:
        t = stamp(row)
        if t < start:
            continue
        if kind == 0:
            nav = row[1]
            if nav != 4:
                stable = None
        elif arrived(row[1]):
            if first is None:
                first = t
            if nav == 4 and stable is None:
                stable = t
        else:
            stable = None
    return first, stable


def collect(launch, phase):
    rows = defaultdict(list)
    start = time.monotonic()
    fired = None
    while time.monotonic() - start < 155:
        time.sleep(.25)
        live = api('live')
        if live.get('launch_generation') != launch['started_at'] or not live.get('truth'):
            continue
        for key in ('truth', 'decision', 'nav', 'loc', 'plan', 'smooth', 'simGameStatus',
                    'avoidance', 'planner', 'mpc', 'processes'):
            for row in live.get(key, []):
                if not rows[key] or row[0] > rows[key][-1][0]:
                    rows[key].append(row)
        if not rows['decision'] or not rows['loc']:
            continue
        now = rows['truth'][-1][7]
        state = rows['decision'][-1][1]
        if (fired is None and now >= phase and state.get('game_progress') == 1
                and rows['loc'][-1][1] == 'NORMAL' and 'rviz2' in processes()):
            if recording_active():
                raise RuntimeError('Unexpected recording')
            api('decision/start-match', {'session': launch['ul_session']})
            fired = now
        if fired is None:
            continue
        if arrived(state) and rows['nav'] and rows['nav'][-1][1] == 4:
            wall, sim = np.asarray([(r[0], r[7]) for r in rows['truth']]).T
            _, stable = arrival_times(rows, lambda r: np.interp(r[0], wall, sim), fired)
            if stable is not None and now - stable >= 1.1:
                break
        if now - fired > 65:
            break
    if fired is None:
        raise RuntimeError('No match start with fresh localisation and RViz')
    return rows


def score(rows, files):
    wall, sim = zip(*((row[0], row[7]) for row in rows['truth']))

    def stamp(row):
        return float(np.interp(row[0], wall, sim))

    start = next(stamp(r) for r in rows['simGameStatus'] if r[1].get('game_progress') == 4)
    goal = next((stamp(r) for r in rows['nav'] if stamp(r) >= start and r[1] == 4), None)
    first, stable = arrival_times(rows, stamp, start)
    if stable is not None and sim[-1] - stable < 1.1:
        stable = None
    end = sim[-1] if goal is None else goal
    samples = [r[1] for r in rows['avoidance'] if start <= r[1]['t'] <= end]
    low = back = upstream = localization = 0.
    for a, b in zip(samples, samples[1:]):
        dt = b['t'] - a['t']
        if not 0. < dt < .101:
            continue
        if a.get('reason') == 'localization':
            localization += dt
        if (a.get('input') or 0.) < .15:
            upstream += dt
        elif a['output'] < .15:
            low += dt
        if (a.get('forward') or 0.) < -.05:
            back += dt

    def duration(t):
        return round(t - start, 3) if t is not None else None

    def percentile(data, p):
        return round(float(np.percentile(data, p)), 3) if data else None

    active = [r[1] for r in rows['planner'] if start <= stamp(r) <= end]
    control = [r[1] for r in rows.get('mpc', ()) if start <= stamp(r) <= end]
    builds = [float(d['esdf_build_ms']) for d in control if float(d.get('esdf_build_ms') or 0.) > 0.]
    cpu = [p[3] for r in rows['processes'] if start <= stamp(r) <= end
           for p in r[1] if 'cloud_avoid' in p[2]]
    routes = [r[1]['waypoints'] for r in rows['decision']
              if stamp(r) >= start and r[1].get('waypoints')]
    attempts = {row[3] for row in rows['nav'] if stamp(row) >= start and len(row) > 3}
    return dict(start_s=round(start, 3), arrived_s=duration(first), goal_s=duration(goal),
                stable_s=duration(stable), guard_s=round(low, 3), reverse_s=round(back, 3),
                upstream_s=round(upstream, 3), localization_hold_s=round(localization, 3),
                nav_attempts=len(attempts) if attempts else None,
                decision_route=(POINTS in routes and
                                all(points == POINTS[-len(points):] for points in routes)),
                **{key: bool(rows[key]) and ordered_waypoints(rows[key][0][1])
                   for key in ('plan', 'smooth')},
                guard_p95_ms=percentile([a['decision_ms'] for a in samples
                                         if a.get('decision_ms') is not None], 95),
                deadline_stops=sum(a.get('reason') == 'deadline' for a in samples),
                guard_native=any(a.get('native') for a in samples),
                cloud_cpu_pct=round(float(np.mean(cpu)), 2) if cpu else None,
                controller_samples=len(control),
                map_timeout_samples=sum(d.get('planning_result') ==
                                        'distance field is older than map_timeout' for d in control),
                control_p95_ms=percentile([float(d['total_control_time_ms']) for d in control
                                           if d.get('total_control_time_ms') is not None], 95),
                esdf_build_samples=len(builds),
                controller_esdf_p95_ms=percentile(builds, 95),
                planner_samples=len(active),
                conflict_samples=sum(float(d.get('reference_conflict', 0)) > 0. for d in active),
                detour_samples=sum(float(d.get('passing_seed', 0)) > 0. for d in active),
                planning_p95_ms=percentile([float(d['planning_time_ms']) for d in active
                                            if d.get('planning_time_ms') is not None], 95),
                min_weight=min((float(d['min_reference_weight']) for d in active
                                if d.get('min_reference_weight') is not None), default=None),
                **motion_stats(rows['truth'], start, end if first is None else first),
                **contact_stats(files, start, end, sim[-1]))


def restore_contacts(previous):
    for path in CONTACTS.glob('random_obstacle_legacy_*.csv'):
        if path not in previous:
            path.unlink()
    for path, data in previous.items():
        if not path.exists() or path.read_bytes() != data:
            path.write_bytes(data)


def run(traffic, phase, obstacle_profile=None, obstacle_seed=None):
    if not traffic and (obstacle_profile is not None or obstacle_seed is not None):
        raise ValueError('Cannot configure obstacle cars in a clear trial')
    config = dict(CONFIG, dynamic_obstacles=traffic)
    if obstacle_profile is not None:
        config['obstacle_profile'] = obstacle_profile
    if obstacle_seed is not None:
        config['obstacle_seed'] = obstacle_seed
    check_idle()
    previous = {p: p.read_bytes() for p in CONTACTS.glob('random_obstacle_legacy_*.csv')}
    modified = {p: p.stat().st_mtime_ns for p in previous}
    launch = api('launch/start', config)
    generation = launch.get('started_at')
    try:
        try:
            if not generation or not launch.get('ul_session') or launch['state'] != 'running':
                raise RuntimeError('Console failed to create a referee session')
            if '--no-gui' not in launch['command'] or '--record' in launch['command']:
                raise RuntimeError('Unexpected Gazebo GUI or recording options')
            rows = collect(launch, phase)
        finally:
            if generation and api('launch/status').get('started_at') == generation:
                api('launch/stop', {})
        check_idle()
        files = []
        if traffic:
            files = [CONTACTS / f'random_obstacle_legacy_{n}.csv' for n in range(1, 6)]
            for path in files:
                if not path.is_file() or path.stat().st_mtime_ns == modified.get(path):
                    raise RuntimeError(f'Missing new contact report for {path.name}')
        result = score(rows, files)
        if traffic:
            for key in ('obstacle_profile', 'obstacle_seed'):
                result[key] = launch['config'][key]
        return result
    finally:
        check_idle()
        restore_contacts(previous)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--phase', type=float, default=12., help='earliest match start in sim seconds')
    parser.add_argument('--clear', action='store_true', help='disable the five moving obstacles')
    parser.add_argument('--obstacle-profile', choices=('classic', 'patrol', 'wander', 'stop_go'))
    parser.add_argument('--obstacle-seed', type=int, help='seed of car 1, other cars use the next four')
    args = parser.parse_args()
    if not 0 <= args.phase <= 60:
        parser.error('phase must be between zero and 60 seconds')
    if args.clear and (args.obstacle_profile is not None or args.obstacle_seed is not None):
        parser.error('cannot combine --clear with an obstacle profile or seed')
    if args.obstacle_seed is not None and not 0 <= args.obstacle_seed <= 2**32 - 5:
        parser.error('obstacle seed must be between 0 and 4294967291')
    result = run(not args.clear, args.phase, args.obstacle_profile, args.obstacle_seed)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if result['stable_s'] is None or not all(result[k] for k in ('decision_route', 'plan', 'smooth')):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
