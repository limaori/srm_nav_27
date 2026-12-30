#!/usr/bin/env python3
"""Audit one red-side RMUL 2027 nav_debug recording offline. No ROS graph is touched."""
import argparse
from bisect import bisect_right
from collections import Counter, defaultdict
import csv
from itertools import groupby
import json
import math
from pathlib import Path

import numpy as np


def series(rows, width):
    samples = np.asarray([r[:width] for r in rows], dtype=float)
    if (samples.ndim != 2 or samples.shape[1] != width or not np.isfinite(samples).all()
            or np.any(np.diff(samples[:, 0]) < 0)):
        raise ValueError('Invalid or unordered telemetry series')
    return samples


def crossings(truth):
    """Interpolate the robot center through each beam plane, also counting west detours."""
    for (t0, x0, y0), (t1, x1, y1) in zip(truth, truth[1:]):
        for x, axis, name in ((3.8, 7.76, 'home'), (8.8, .84, 'away')):
            if (x0 < x) == (x1 < x):
                continue
            u = (x - x0) / (x1 - x0)
            y = y0 + u * (y1 - y0)
            if abs(y - axis) > .35:
                if name == 'away':
                    continue
                name = 'bypass'
            yield dict(s=round((t0 + u * (t1 - t0)) / 1000, 3), y=round(y, 3),
                       direction='east' if x1 > x0 else 'west', lane=name)


def location_errors(data, truth):
    """Receipt time interpolation includes telemetry latency, not sensor-time accuracy."""
    if not data.get('odom') or not data.get('correction'):
        return None
    odom = series(data['odom'], 3)
    tf = series(data['correction'], 4)
    start, end = max(truth[0, 0], tf[0, 0]), min(truth[-1, 0], tf[-1, 0])
    keep = (odom[:, 0] >= start) & (odom[:, 0] <= end)
    if not keep.any():
        return None
    t, x, y = odom[keep].T
    yaw = np.interp(t, tf[:, 0], np.unwrap(tf[:, 3]))
    dx = np.interp(t, tf[:, 0], tf[:, 1]) + x * np.cos(yaw) - y * np.sin(yaw)
    dy = np.interp(t, tf[:, 0], tf[:, 2]) + y * np.cos(yaw) + x * np.sin(yaw)
    err = np.hypot(dx - np.interp(t, truth[:, 0], truth[:, 1]),
                   dy - np.interp(t, truth[:, 0], truth[:, 2]))
    return dict(zip(('p50', 'p95', 'max'), np.percentile(err, [50, 95, 100]).round(3).tolist()))


def contacts(directory, *, clock_range=None):
    """CSV covers the entire Gazebo run. Merge chatter within 0.25 sim seconds per robot."""
    result = {}
    for log in sorted(directory.glob('random_obstacle_*.csv')):
        times, first, last = [], None, None
        with log.open() as stream:
            for r in csv.DictReader(stream):
                t = float(r['t'])
                if (not math.isfinite(t) or (last is not None and t <= last)
                        or r['ego_contact'] not in ('0', '1')):
                    raise ValueError(f'Invalid time or contact flag in {log}')
                if first is None:
                    first = t
                if (clock_range and last is not None and t - last > .03
                        and last < clock_range[1] and t > clock_range[0]):
                    raise ValueError(f'Gap in 50 Hz obstacle log {log}')
                if r['ego_contact'] == '1':
                    times.append(t)
                last = t
        if last is None:
            raise ValueError(f'Empty obstacle log {log}')
        if clock_range and (first > clock_range[0] + .025 or last < clock_range[1] - .025):
            raise ValueError(f'Obstacle log does not cover recording {log}')
        result[log.stem] = dict(frames=len(times), episodes=int(bool(times)) + sum(
            b - a > .25 for a, b in zip(times, times[1:])))
    if not result:
        raise ValueError(f'No random_obstacle_*.csv found in {directory}')
    return result


def defense_authorized(v):
    return (v.get('spin_mode') == 'DEFENSE' and v.get('wz') == 8.
            and v.get('defense_reason') in ('localization', 'recovery', 'planning', 'retry', 'no_translation')
            and v.get('game_type') == 4 and v.get('game_progress') == 4
            and 0 < v.get('remain_time', 0) <= 300 and v.get('hp', 0) > 0
            and all(v.get(key) is True for key in ('status_valid', 'referee_ready', 'chassis_enabled',
                                                   'guard_ready', 'waypoints_calibrated'))
            and v.get('passage_phase') == 0 and all(v.get(key) is False for key in (
                'passage_under_beam', 'passage_lower_gimbal', 'passage_committed', 'dry_run'))
            and (v.get('defense_reason') != 'localization' or v.get('motion_permit') is False))


def untrusted_output(data):
    """Decision permission and the interlocked chassis command are separate signals."""
    samples = []
    decisions = data.get('decision', [])
    times = [r[0] for r in decisions]
    output = series(data['sim'], 4) if data.get('sim') else None
    for trusted, group in groupby(data.get('loc', []), key=lambda r: len(r) < 3 or str(r[2]).lower() != 'false'):
        if trusted:
            continue
        segment = list(group)
        start, end = segment[0][0], segment[-1][0]
        if end - start <= 150:
            continue
        # Allow for transport and the two independent subscriber sampling rates.
        commands = [] if output is None else output[(output[:, 0] >= start + 150) & (output[:, 0] <= end)]
        report = dict(start_ms=start, end_ms=end, n=len(commands), max_abs_cmd=(
            float(np.max(np.abs(commands[:, 1:]))) if len(commands) else None))
        for t, vx, vy, wz in commands:
            if max(abs(vx), abs(vy), abs(wz)) <= .01:
                continue
            i = bisect_right(times, t) - 1
            v = decisions[i][1] if i >= 0 else {}
            # Include the mux angular ramp. Authorization never permits translation here.
            if (i < 0 or t - times[i] >= 200 or not defense_authorized(v)
                    or v.get('motion_permit') is not False or v.get('defense_reason') != 'localization'
                    or math.hypot(vx, vy) > .01 or not 0 <= wz <= 8.):
                report['unsafe'] = True
                break
        samples.append(report)
    return samples


def spin_feedback(data, rows):
    # Gazebo reports the stabilized gimbal in chassis_odometry_gt on this model.
    # Compare actual chassis rate only after 650 ms in a continuous spin mode.
    if not data.get('gimbalRate') or not data.get('truthVel'):
        return {}
    joint = series(data['gimbalRate'], 2)
    series(data['truthVel'], 4)
    samples = defaultdict(list)
    for mode, group in groupby(rows, key=lambda r: r[1]['spin_mode']):
        segment = list(group)
        start, end = segment[0][0] + 650, segment[-1][0]
        for r in data['truthVel']:
            t = r[0]
            if start <= t <= end and len(r) > 5 and r[5].endswith('gimbal_yaw'):
                i = np.searchsorted(joint[:, 0], t)
                if 0 < i < len(joint) and joint[i, 0] - joint[i-1, 0] <= 300:
                    samples[mode].append(r[3] - np.interp(t, joint[:, 0], joint[:, 1]))
    return {mode: dict(n=len(v), median=round(float(np.median(v)), 3)) for mode, v in samples.items()}


def nav_results(rows):
    """Count final status per action goal. Legacy recordings only stored status changes."""
    goals = {}
    results = Counter()
    for row in rows:
        if len(row) >= 4 and row[3]:
            goals[(row[2], row[3])] = row[1]
        else:
            results[row[1]] += 1
    results.update(goals.values())
    by_action = Counter(name for name, uid in goals)
    return dict(succeeded=results[4], canceled=results[5], aborted=results[6],
                through=by_action['navigate_through_poses'], single=by_action['navigate_to_pose'],
                pending=sum(state not in (4, 5, 6) for state in goals.values()))


def route_clearance(data):
    """Sample each polyline by distance, including long simplified YAstar edges.

    Distances are from the centre to occupied cell centres on the *static*
    RMUL simulation grid. No footprint, overhead beam or moving car is implied.
    """
    from PIL import Image
    from scipy.ndimage import distance_transform_edt
    import yaml

    folder = Path(__file__).resolve().parents[2] / 'maps/rmul_2027/simulation'
    info = yaml.safe_load((folder / 'navigation.yaml').read_text())
    scale = info['resolution']
    with Image.open(folder / info['image']) as image:
        free = np.asarray(image)[::-1] >= 250
    distances = distance_transform_edt(free) * scale
    origin = np.array(info['origin'][:2])
    result = {}
    for name in ('plan', 'smooth', 'truth'):
        if name == 'truth':
            lines = [series(data[name], 3)[:, 1:]]
        else:
            lines = [row[1] for row in data.get(name, []) if len(row) > 2 and row[2] == 'map']
        samples = []
        for line in lines:
            if len(line) < 2:
                continue
            points = np.asarray(line, dtype=float)[:, :2]
            if not np.isfinite(points).all():
                raise ValueError('Invalid path coordinates')
            length = np.cumsum(np.r_[0., np.linalg.norm(np.diff(points, axis=0), axis=1)])
            if not 0. < length[-1] < 10000.:
                continue
            steps = np.linspace(0., length[-1], math.ceil(length[-1] / scale) + 1)
            xy = np.column_stack([np.interp(steps, length, col) for col in points.T])
            i, j = np.floor((xy - origin) / scale).astype(int).T
            valid = (0 <= i) & (i < free.shape[1]) & (0 <= j) & (j < free.shape[0])
            values = np.zeros(len(i))
            values[valid] = distances[j[valid], i[valid]]
            samples.append(values)
        if samples:
            values = np.concatenate(samples)
            result[name] = dict(paths=len(samples), minimum=round(float(values.min()), 3),
                                p10=round(float(np.percentile(values, 10)), 3),
                                median=round(float(np.median(values)), 3))
    return result


def audit(data):
    rows = data.get('decision', [])
    if (data.get('mode') != 'sim' or not rows or not data.get('truth')
            or any(v.get('tree') != 'rmul_2027' for _, v in rows)):
        raise ValueError('Expected an RMUL 2027 automatic simulation recording with decision and truth')
    truth = series(data['truth'], 3)
    series(((t, v['hp'], v['max_hp'], v['wz']) for t, v in rows), 4)
    route = rows[-1][1]['route']
    passes = list(crossings(truth))
    speeds = spin_feedback(data, rows)
    issues, changes = [], []
    previous = None
    cycles = []
    for t, v in rows:
        hp, mode, spin = v['hp'], v['mode'], v['spin_mode']
        if spin == 'DEFENSE' and not defense_authorized(v):
            issues.append('invalid defense authorization')
        if v['status_valid'] and not (v['max_hp'] > 0 and 0 <= hp <= v['max_hp']):
            issues.append('invalid HP range')
        if v['route'] != route or route not in ('passage', 'bypass'):
            issues.append('invalid or changing route')
        if v['status_valid'] and v['game_progress'] == 4:
            if 0 < hp * 100 < 30 * v['max_hp'] and not v['returning']:
                issues.append('missing return latch')
            if previous and previous['status_valid'] and not previous['returning'] and v['returning'] and (
                    previous['hp'] > 0 and hp * 100 >= 30 * v['max_hp']):
                issues.append('early return at or above 30%')
            if previous and previous['returning'] and not v['returning'] and hp * 100 < 95 * v['max_hp']:
                issues.append('release below 95%')
        if previous and previous['status_valid'] and v['status_valid'] and hp < previous['hp']:
            changes.append([t / 1000, 'damage', previous['hp'], hp, v['passage_under_beam']])
        # A new return must obtain its own supply card, release and center hold.
        # Repeated damage during the same return does not start another trip.
        if v['returning'] and (not previous or not previous['returning']):
            cycles.append(dict(return_s=t / 1000, supply_s=None, release_s=None, hold_s=None))
        # The referee callback can clear the latch just after the tree has
        # ticked. The next tick owns the goal change, possibly after a cancel.
        if (previous and previous['returning'] and not v['returning']
                and v['status_valid'] and v['game_progress'] == 4):
            changes.append([t / 1000, 'release', previous['hp'], hp])
            if cycles and cycles[-1]['supply_s'] is not None and hp * 100 >= 95 * v['max_hp']:
                cycles[-1]['release_s'] = t / 1000
        if not previous or (previous['mode'], previous['spin_mode']) != (mode, spin):
            changes.append([t / 1000, mode, spin, hp])
        if v['motion_permit']:
            if (not hp or not v['status_valid'] or v['game_progress'] != 4 or v.get('dry_run')
                    or any(not v.get(key, True) for key in (
                        'inputs_ready', 'guard_ready', 'chassis_enabled', 'localization_ready'))):
                issues.append('invalid motion permit')
            expected = {'MOVING_SLOW': 2.5, 'ARRIVED_FAST': 8., 'RETURN_HOME': 5., 'PASSAGE_ALIGN': 0.}
            if spin in expected and abs(v['wz'] - expected[spin]) > .01:
                issues.append(f'{spin} unexpected command')
            if spin == 'SUPPLY_HOLD':
                issues.append('UL supply must keep RETURN_HOME spin')
            if v['passage_under_beam'] and v['wz'] != 0:
                issues.append('spin under beam')
            if cycles:
                current = cycles[-1]
                if v['returning'] and mode == 'recover' and v['rfid_supply'] and current['supply_s'] is None:
                    current['supply_s'] = t / 1000
                if (current['release_s'] is not None and current['hold_s'] is None and mode == 'control'
                        and not v['returning'] and spin == 'ARRIVED_FAST' and v['rfid_center']):
                    current['hold_s'] = t / 1000
        previous = v
    if data.get('truncated') or not cycles or any(c['hold_s'] is None for c in cycles):
        issues.append('incomplete supply and return to center')
    if route == 'passage' and any('active_route' in v for _, v in rows):
        # v2.1 keeps the configured strategy stable. Verify the physical lane
        # against each completed supply release, not the declared route alone.
        releases = [c['release_s'] for c in cycles if c['release_s'] is not None]
        if not releases or [(c['lane'], c['direction']) for c in passes
                            if c['s'] < releases[0]] != [('bypass', 'east'), ('bypass', 'west')]:
            issues.append('expected first detour out and back')
        for i, start in enumerate(releases):
            end = releases[i+1] if i+1 < len(releases) else math.inf
            expected = [('home', 'east')]
            if i+1 < len(releases):
                expected.append(('bypass', 'west'))
            if [(c['lane'], c['direction']) for c in passes if start <= c['s'] < end] != expected:
                issues.append('expected outbound home passage and return detour after first supply')
        for t, v in rows:
            if v['game_progress'] == 4 and v['motion_permit']:
                sortie = 1 + sum(t / 1000 >= release for release in releases)
                # A latched request under the beam is still on the outbound action.
                active = 'bypass' if sortie == 1 or v['mode'] == 'recover' else 'passage'
                if v.get('sortie') != sortie or v.get('active_route') != active:
                    issues.append('inconsistent sortie or active route')
                    break
    elif route == 'passage':
        if {c['direction'] for c in passes if c['lane'] == 'home'} != {'east', 'west'} or any(
                c['lane'] != 'home' for c in passes):
            issues.append('expected both directions through home passage')
    elif {c['direction'] for c in passes} != {'east', 'west'} or any(c['lane'] != 'bypass' for c in passes):
        issues.append('expected detour only')
    for mode, goal in (('MOVING_SLOW', 2.5), ('ARRIVED_FAST', 8.), ('RETURN_HOME', 5.)):
        if mode not in speeds or not math.isclose(speeds[mode]['median'], goal, abs_tol=.25):
            issues.append(f'{mode} feedback missing or outside tolerance')
    nav = nav_results(data.get('nav', []))
    if nav['single']:
        issues.append('unexpected single-pose navigation')
    inhibited = untrusted_output(data)
    if any(s.get('unsafe') for s in inhibited):
        issues.append('nonzero chassis command while localization untrusted')
    return dict(route=route, cycles=cycles, transitions=changes, crossings=passes, spin_rad_s=speeds,
                untrusted_output=inhibited,
                nav=nav,
                localization=Counter(r[1] for r in data.get('loc', [])),
                approximate_position_error_m=location_errors(data, truth), issues=sorted(set(issues)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path)
    parser.add_argument('--obstacles', type=Path, help='matching Gazebo CSV directory, entire run')
    parser.add_argument('--check', action='store_true', help='fail on missing cycle, route, HP or spin issues')
    parser.add_argument('--clearance', action='store_true',
                        help='measure centre-to-static-wall clearance in metres on the RMUL sim grid')
    parser.add_argument('--strict', action='store_true',
                        help='also require five obstacle logs, no contact, no lost localization or aborted goals')
    args = parser.parse_args()
    try:
        data = json.loads(args.recording.read_text())
        report = audit(data)
        if args.clearance:
            report['static_wall_distance_m'] = route_clearance(data)
        if args.obstacles:
            clocks = [r[7] for r in data['truth'] if len(r) > 7]
            if clocks and (len(clocks) != len(data['truth']) or not all(map(math.isfinite, clocks))
                           or any(b < a for a, b in zip(clocks, clocks[1:]))):
                raise ValueError('Invalid Gazebo clock in recording')
            report['gazebo_clock_range'] = [clocks[0], clocks[-1]] if clocks else None
            report['contacts_whole_run'] = contacts(
                args.obstacles, clock_range=report['gazebo_clock_range'] if args.strict else None)
        if args.strict:
            logs = report.get('contacts_whole_run', {})
            if set(logs) != {f'random_obstacle_legacy_{i}' for i in range(1, 6)}:
                report['issues'].append('expected five vehicle logs')
            if any(vehicle['frames'] for vehicle in logs.values()):
                report['issues'].append('dynamic obstacle contact')
            if (not report['localization']['NORMAL'] or report['localization']['LOST']
                    or not report['approximate_position_error_m']):
                report['issues'].append('localization missing or lost')
            if not report['nav']['succeeded'] or report['nav']['aborted']:
                report['issues'].append('no successful navigation or aborted goal')
            if any(not s['n'] for s in report['untrusted_output']):
                report['issues'].append('missing output during localization interlock')
    except (OSError, ValueError, TypeError, KeyError, IndexError, AttributeError) as exc:
        parser.error(str(exc))
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return int((args.check or args.strict) and bool(report['issues']))


if __name__ == '__main__':
    raise SystemExit(main())
