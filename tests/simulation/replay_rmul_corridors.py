"""Replay a recorded vehicle in isolation, driving the guard with noisy simulated LiDAR.

The fixed proportional driver and one-tick actuator lag isolate guard decisions.
The vehicle never responds to our motion. Negative circular clearance is a risk
indicator, not a physical contact event. Use dashboard events for the latter.
"""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np

from compare_predictive_guard import lidar, rmul_grid
from cloud_motion import Tracker, detect
from predictive_guard import PredictiveGuard

# Vehicle ID, outbound endpoints, inbound endpoints (map coordinates in metres).
CORRIDORS = {
    'west': (1, ((1.425, 7.225), (1.50, 4.00)), ((1.50, 4.00), (1.65, 7.55))),
    'south': (2, ((1.55, 1.85), (5.65, 2.15)), ((5.65, 2.15), (1.55, 1.85))),
}
STEP = .05
WARMUP = 10
TICKS = 220


def corridor(name, approach=None):
    """Keep both directions tied to the same western approach point."""
    uid, outbound, inbound = CORRIDORS[name]
    if approach is None:
        return uid, outbound, inbound
    if name != 'west' or len(approach) != 2 or not np.isfinite(approach).all():
        raise ValueError('approach requires a finite X Y pair on the west corridor')
    return uid, (outbound[0], tuple(approach)), (tuple(approach), inbound[1])


def vehicle_path(data, uid):
    """Only interpolate paired observations with continuous simulation time."""
    if data.get('truncated') or data.get('launch', {}).get('world') != 'rmul_2027':
        raise ValueError('expected a complete RMUL 2027 recording')
    rows = []
    for truth, cars in zip(data['truth'], data['ulCars'], strict=True):
        if truth[0] != cars[0]:
            raise ValueError('unpaired truth and vehicle frames')
        matches = [car[1:3] for car in cars[1] if car[0] == uid]
        if len(matches) != 1:
            raise ValueError(f'expected one observation for vehicle {uid}')
        rows.append((truth[7], *matches[0]))
    path = np.asarray(rows, dtype=float)
    if len(path) < 2 or not np.isfinite(path).all():
        raise ValueError('invalid vehicle coordinates or timestamps')
    intervals = np.diff(path[:, 0])
    if np.any(intervals <= 0.) or np.any(intervals > .20 + 1.e-6):
        raise ValueError('discontinuous simulation clock')
    if path[-1, 0] - path[0, 0] < (WARMUP + TICKS) * STEP:
        raise ValueError('recording too short for a complete trial')
    return path


def simulate(grid, path, start, endpoints, seed):
    rng = np.random.default_rng(seed)
    guard, tracker = PredictiveGuard(), Tracker()
    position, goal = np.asarray(endpoints, dtype=float).copy()
    velocity = np.zeros(2)
    queued = velocity.copy()
    minimum_gap = minimum_wall = np.inf
    length = 0.
    stops = reverse = 0
    reasons = Counter()

    def vehicle(t):
        return np.array([np.interp(t, path[:, 0], path[:, axis]) for axis in (1, 2)])

    for tick in range(-WARMUP, TICKS):
        now = start + tick * STEP
        cloud = lidar([vehicle(now)], position, rng.normal(0., .006, (1, 24, 2)))
        tracker.update(now, detect(cloud, position, grid))
        guard.observe(tracker.tracks)
        if tick < 0:
            continue
        request = (goal - position) * 2.2
        request *= min(1., 2.65 / max(.1, np.linalg.norm(request)))
        guard.predict(position + np.arange(31)[:, None] * .02 * request, now)
        out, info = guard.choose(request, position, tracker.tracks, grid, now, velocity,
                                 queued, scan_stamp=now, goal=goal, tolerance=.18,
                                 yield_on_turn=True)
        reasons[info['reason']] += 1
        stops += int(info['output'] < .05)
        reverse += int(info['forward'] < -.05)
        delta = queued - velocity
        limit = 4.949 if delta @ velocity < 0. else 10.
        next_velocity = velocity + delta * min(1., limit * STEP / max(.001, np.linalg.norm(delta)))
        step = .5 * (velocity + next_velocity) * STEP
        for fraction in (0., .5, 1.):
            here = position + fraction * step
            minimum_gap = min(minimum_gap, np.linalg.norm(here - vehicle(now + fraction*STEP)) - .708)
            minimum_wall = min(minimum_wall, grid.clearance(here) - .433)
        position += step
        length += np.linalg.norm(step)
        velocity, queued = next_velocity, out
        if np.linalg.norm(goal - position) < .20:
            break
    return dict(arrived=bool(np.linalg.norm(goal - position) < .20), seconds=(tick + 1)*STEP,
                gap_m=float(minimum_gap), wall_m=float(minimum_wall), stops=stops,
                reverse=reverse, path_m=float(length), emergency=reasons['emergency'])


def summarize(rows):
    averages = {key: round(float(np.mean([row[key] for row in rows])), 4)
                for key in ('seconds', 'gap_m', 'wall_m', 'stops', 'reverse', 'path_m', 'emergency')}
    return dict(trials=len(rows), arrived=sum(r['arrived'] for r in rows),
                vehicle_overlap=sum(r['gap_m'] < 0. for r in rows),
                wall_overlap=sum(r['wall_m'] < 0. for r in rows), means=averages)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('files', type=Path, nargs='+')
    parser.add_argument('--corridor', choices=CORRIDORS, default='west')
    parser.add_argument('--approach', type=float, nargs=2, metavar=('X', 'Y'),
                        help='override the western approach point in both directions (map metres)')
    parser.add_argument('--seed', type=int, default=3911)
    parser.add_argument('--phases', type=int, default=12)
    parser.add_argument('--details', action='store_true')
    args = parser.parse_args()
    if args.phases <= 0:
        parser.error('phases must be positive')
    try:
        uid, outbound, inbound = corridor(args.corridor, args.approach)
    except ValueError as exc:
        parser.error(str(exc))
    grid = rmul_grid()
    results = []
    for file in args.files:
        with file.open(encoding='utf-8') as stream:
            path = vehicle_path(json.load(stream), uid)
        starts = np.linspace(path[0, 0] + WARMUP * STEP, path[-1, 0] - TICKS * STEP, args.phases)
        for i, start in enumerate(starts):
            for name, endpoints in [('outbound', outbound), ('inbound', inbound)]:
                row = simulate(grid, path, start, endpoints, args.seed + i)
                if args.details:
                    print(json.dumps(dict(file=file.name, start=start, direction=name, **row)))
                results.append(row)
    print(json.dumps(summarize(results), allow_nan=False))


if __name__ == '__main__':
    main()
