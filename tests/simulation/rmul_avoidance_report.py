#!/usr/bin/env python3
"""Offline encounter scoring. Only this evaluator reads the physics contact logs."""
import argparse
from collections import defaultdict
import json
from pathlib import Path

import numpy as np
from scipy.optimize import linear_sum_assignment
import yaml


def positions(table, times):
    return np.stack([np.interp(times, table[:, 0], table[:, k]) for k in (1, 2)], axis=-1)


def observations(rows, vehicles, start, end):
    """One-to-one match of measured (never extrapolated) points in the map frame."""
    tf = np.asarray(sorted(rows['tf']))
    matches = [[] for _ in vehicles]
    total = good = 0
    seen = set()
    for received, obs in rows['tracks']:
        stamp = obs['t']
        if not start - .6 <= stamp <= end or stamp in seen or obs['frame'] != 'odom':
            continue
        seen.add(stamp)
        xy = np.asarray(obs['xy'])
        if not len(xy):
            continue
        if start <= stamp:
            total += len(xy)
        idx = np.abs(tf[:, 0] - stamp).argmin()
        t, x, y, yaw = tf[idx]
        if abs(t - stamp) > .15 or not -.05 <= received - stamp <= .25:
            continue
        c, s = np.cos(yaw), np.sin(yaw)
        centres = xy @ np.array([[c, s], [-s, c]]) + [x, y]
        truth = np.array([positions(v, stamp) for v in vehicles])
        dist = np.linalg.norm(centres[:, None, :] - truth, axis=-1)
        dist[dist > .40] = 1.e3
        for i, j in zip(*linear_sum_assignment(dist)):
            if dist[i, j] <= .40:
                matches[j].append((stamp, received))
                good += int(stamp >= start)
    return matches, good, total


def field_audit(rows, vehicles, start, end):
    """Match only visible velocity sources. Do not score predicted positions as detections."""
    tf = np.asarray(sorted(rows['tf']))
    seen = set()
    errors = []
    total = predicted = 0
    for received, obs in rows['tracks']:
        stamp = obs['t']
        if not start <= stamp <= end or stamp in seen or obs['frame'] != 'odom':
            continue
        seen.add(stamp)
        sources = [tr for tr in obs['tracks'] if tr.get('moving')]
        measured = [tr for tr in sources if tr['age'] == 0.]
        total += len(measured)
        predicted += len(sources) - len(measured)
        if not measured:
            continue
        t, x, y, yaw = tf[np.abs(tf[:, 0] - stamp).argmin()]
        if abs(t - stamp) > .15 or not -.05 <= received - stamp <= .25:
            continue
        c, s = np.cos(yaw), np.sin(yaw)
        rotation = np.array([[c, s], [-s, c]])
        centres = np.array([tr['p'] for tr in measured]) @ rotation + [x, y]
        samples = np.array([positions(v, [stamp-.05, stamp, stamp+.05]) for v in vehicles])
        dist = np.linalg.norm(centres[:, None, :] - samples[:, 1, :], axis=-1)
        dist[dist > .4] = 1.e3
        for i, j in zip(*linear_sum_assignment(dist)):
            if dist[i, j] <= .4:
                velocity = (samples[j, 2] - samples[j, 0]) / .1
                errors.append(np.linalg.norm(measured[i]['v'] @ rotation - velocity))
    result = dict(visible_sources=total, matched_sources=len(errors), predicted_sources=predicted)
    if errors:
        result.update(velocity_error_median_mps=round(float(np.median(errors)), 3),
                      velocity_error_p95_mps=round(float(np.percentile(errors, 95)), 3))
    return result


def encounters(ego, vehicle, matches, results):
    """Merge brief exits. Include every contact even if poses are misaligned."""
    times = ego[:, 0]
    distances = np.linalg.norm(positions(vehicle, times) - ego[:, 1:3], axis=1)
    hits = vehicle[(vehicle[:, 4] > 0) & (vehicle[:, 0] >= times[0]) &
                   (vehicle[:, 0] <= times[-1] + .02), 0]
    close = distances <= 1.50
    close[np.minimum(len(times)-1, np.searchsorted(times, hits))] = True
    indices = np.where(close)[0]
    if not len(indices):
        return
    for group in np.split(indices, np.where(np.diff(times[indices]) > .70)[0] + 1):
        enter, leave = times[group[[0, -1]]]
        k = group[distances[group].argmin()]
        contact = bool(np.any((hits >= enter - .05) & (hits <= leave + .05)))
        count = sum(t >= enter - .60 and recv <= times[k] and t <= times[k]
                    for t, recv in matches)
        success = next((r[1] == 4 for r in results if r[0] >= times[k]), False)
        yield dict(start=round(enter, 2), closest=round(times[k], 2),
                   minimum_m=round(distances[k], 3), contact=contact, observations=int(count),
                   arrived=success, passed=bool(count >= 2 and success and
                                              not contact and distances[k] >= .65))


def motion_audit(rows, ego):
    """Check speed preservation and actual pitch independently of encounter scoring."""
    audit = {'peak_speed_mps': round(float(ego[:, 4].max()), 3)}
    raw, safe = (np.asarray(rows[k]) for k in ('raw', 'safe'))
    # Twist has no header. Only compare complete, ordered streams with
    # close receipt times. Never shift pairs to hide dropped messages.
    if len(raw) and len(raw) == len(safe) and np.max(abs(raw[:, 0] - safe[:, 0])) <= .045:
        before, after = (np.linalg.norm(a[:, 1:3], axis=1) for a in (raw, safe))
        changed = np.linalg.norm(raw[:, 1:3] - safe[:, 1:3], axis=1) > .01
        moving = after > 1e-6
        audit.update(command_pairs=len(raw), peak_command_mps=round(float(after.max()), 3),
                     steering_commands=int(np.sum(changed & moving)),
                     speed_changes=int(np.sum(moving & (abs(before - after) > 1e-6))),
                     zeroed_commands=int(np.sum(~moving & (before > 1e-6))))
    if not rows['pitch'] or not rows['passage']:
        return audit
    scene = Path(__file__).resolve().parents[2] / 'maps/rmul_2027/simulation/sim.yaml'
    mouths = []
    for lane in yaml.safe_load(scene.read_text())['passage_model']:
        origin = np.array(lane[:2])
        axis = np.array(lane[2:4]) - origin
        mouths.extend(origin + axis / np.linalg.norm(axis) * s for s in lane[5:7])
    pitch = np.array(sorted(rows['pitch']))
    pitch = pitch[(pitch[:, 0] >= ego[0, 0]) & (pitch[:, 0] <= ego[-1, 0])]
    if not len(pitch):
        return audit
    # Gazebo bakes the normal pose into the joint origin. A movement of
    # 0.025 rad is well above the pitch servo's idle noise.
    down = np.max(abs(pitch[:, 1:3]), axis=1) > .025
    starts = pitch[down & ~np.r_[False, down[:-1]], 0]
    xy = positions(ego, starts)
    gaps = np.linalg.norm(xy[:, None, :] - mouths, axis=-1).min(axis=1)
    audit['pitch_start_to_mouth_m'] = gaps.round(3).tolist()
    audit['passage_requests'] = sum(1 for r in rows['passage'] if r[4])
    return audit


def evaluate(directory):
    rows = defaultdict(list)
    with (directory / 'obs.jsonl').open() as stream:
        for line in stream:
            key, *values = json.loads(line)
            if key in ('goal', 'result', 'gt', 'tf', 'tracks', 'raw', 'safe', 'pitch', 'passage'):
                rows[key].append(values)
    goals, results = rows['goal'], rows['result']
    if not goals or len(goals) != len(results):
        raise ValueError('Missing action results')
    start, end = goals[0][0], results[-1][0]
    ego = np.array(sorted(rows['gt']))
    ego = ego[(ego[:, 0] >= start) & (ego[:, 0] <= end)]
    vehicles = [np.loadtxt(directory / f'random_obstacle_legacy_{i}.csv',
                           delimiter=',', skiprows=1) for i in range(1, 6)]
    for series in [ego, *vehicles]:
        within = series[(series[:, 0] >= start) & (series[:, 0] <= end)]
        if not len(within) or np.diff(np.r_[start, within[:, 0], end]).max() > .15:
            raise ValueError('Missing ground truth in the action interval')
    # A successful action can still end at the wrong physical location
    # after an odometry jump. Check the 0.4 m goal window with 5 cm slack.
    errors = np.linalg.norm(positions(ego, [r[0] for r in results]) -
                            np.asarray([g[1:3] for g in goals]), axis=1)
    results = [(r[0], r[1] if err <= .45 else 0) for r, err in zip(results, errors)]
    matches, good, total = observations(rows, vehicles, start, end)
    events = [dict(car=i+1, **event) for i, car in enumerate(vehicles)
              for event in encounters(ego, car, matches[i], results)]
    # A traversal needs both ends of the narrow corridor, not just a mode request.
    tunnels = []
    for name, x, y in [('south', 8.8, .84), ('north', 3.8, 7.76)]:
        ids = np.where((abs(ego[:, 2]-y) < .27) & (abs(ego[:, 1]-x) < 1.35))[0]
        for group in np.split(ids, np.where(np.diff(ids) > 1)[0]+1):
            if len(group) and np.ptp(ego[group, 1]) > 2.25:
                tunnels.append(name)
    return dict(name=directory.name, duration_s=round(end-start, 2),
                goals=len(goals), arrived=sum(r[1] == 4 for r in results),
                max_goal_error_m=round(float(errors.max()), 3),
                tunnels=tunnels, measured=total, matched=good,
                chassis_median=round(float(np.median(ego[:, 6])), 3),
                gimbal_median=round(float(np.median(ego[:, 7])), 3),
                motion=motion_audit(rows, ego), field=field_audit(rows, vehicles, start, end),
                events=events)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', type=Path, nargs='+')
    args = parser.parse_args()
    events = []
    for path in args.runs:
        report = evaluate(path)
        (path / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
        run = report.pop('events')
        events.extend(run)
        print(report, 'passed', sum(e['passed'] for e in run), '/', len(run))
        for event in run:
            if not event['passed']:
                print(' ', event)
    print('encounters', len(events), 'recognized', sum(e['observations'] >= 2 for e in events),
          'contact', sum(e['contact'] for e in events), 'passed', sum(e['passed'] for e in events))


if __name__ == '__main__':
    main()
