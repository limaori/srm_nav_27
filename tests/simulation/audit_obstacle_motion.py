#!/usr/bin/env python3
"""Measure a five-car Gazebo run from its CSV files, without ROS or a running simulator."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/simulation/srm27_gazebo_simulator'))
from srm27_gazebo_simulator.obstacles import OBSTACLE_PROFILES


def corners(xy):
    """Ramer-Douglas-Peucker with 7 cm tolerance. Keep short sides of narrow loops."""
    pending = [(0, len(xy) - 1)]
    indices = [0]
    while pending:
        a, b = pending.pop()
        if b > a + 1:
            leg = xy[b] - xy[a]
            rel = xy[a + 1:b] - xy[a]
            u = np.clip((rel @ leg) / max(leg @ leg, 1.e-15), 0., 1.)
            errors = np.linalg.norm(rel - u[:, None] * leg, axis=1)
            k = errors.argmax()
            if errors[k] >= .07:
                mid = a + 1 + k
                pending.extend([(mid, b), (a, mid)])
                continue
        indices.append(b)
    return indices


def measure(rows, layout):
    start, lo, hi, cruise = layout
    t, xy, contact = rows[:, 0], rows[:, 1:3], rows[:, 4]
    dt = np.diff(t)
    if (len(t) < 2 or not np.isfinite(rows).all() or not 0 <= t[0] < .02
            or np.any(abs(dt - .02) > .001) or not np.isin(contact, [0, 1]).all()):
        raise ValueError('Expected continuous 50 Hz Gazebo telemetry from spawn')
    if np.linalg.norm(xy[0] - start) > .001:
        raise ValueError('Spawn position does not match this world and profile')
    distance = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    speed = distance / dt
    # Use elapsed time, including the final interval of a stop.
    edges = np.flatnonzero(np.diff(np.r_[False, speed < .03, False]))
    dwell = t[edges[1::2]] - t[edges[::2]]
    stops = np.count_nonzero(dwell >= .5 - 1.e-6)
    ids = corners(xy)
    turns = reversals = 0
    for i, j, k in zip(ids, ids[1:], ids[2:]):
        a, b = xy[j] - xy[i], xy[k] - xy[j]
        left, right = np.linalg.norm(a), np.linalg.norm(b)
        if min(left, right) < .30 or contact[i:k + 1].any():
            continue
        turns += 1
        if a @ b <= -np.sqrt(.75) * left * right:  # change of heading >= 150 degrees
            reversals += 1
    hits = t[contact == 1]
    return dict(end_s=round(float(t[-1]), 3), cruise_mps=cruise,
                path_m=round(float(distance.sum()), 3),
                speed_p95_mps=round(float(np.percentile(speed, 95)), 3),
                outside_m=round(float(max(0., (xy - hi).max(), (lo - xy).max())), 5),
                longest_stop_s=round(float(dwell.max(initial=0.)), 3),
                stops=int(stops), turns=turns, reversals=reversals,
                contacts=int(len(hits) > 0) + int(np.count_nonzero(np.diff(hits) > .25)))


def audit(directory, world, profile, seconds=None):
    cars = []
    for i, layout in enumerate(OBSTACLE_PROFILES[profile][world], 1):
        path = directory / f'random_obstacle_legacy_{i}.csv'
        with path.open() as stream:
            if stream.readline().strip() != 't,x,y,z,ego_contact,field_contact':
                raise ValueError(f'Unexpected telemetry header in {path}')
            rows = np.loadtxt(stream, delimiter=',', ndmin=2)
        if rows.shape[1] != 6 or len(rows) < 2:
            raise ValueError(f'Incomplete telemetry in {path}')
        if seconds is not None:
            if not 0 < seconds <= rows[-1, 0] + .02:
                raise ValueError(f'Invalid or incomplete time window for {path}')
            rows = rows[rows[:, 0] < seconds]
        metrics = measure(rows, layout)
        floor = .02619 * np.minimum(rows[:, 2], 16.003 - rows[:, 2]) if world == 'rmuc_2027' else 0.
        metrics['max_ground_error_m'] = round(float(np.abs(rows[:, 3] - floor).max()), 5)
        cars.append(dict(car=i, **metrics))
    if max(car['end_s'] for car in cars) - min(car['end_s'] for car in cars) > .001:
        raise ValueError('Inconsistent end times across the five telemetry files')
    return dict(world=world, profile=profile, cars=cars,
                **{key: sum(car[key] for car in cars)
                   for key in ('stops', 'turns', 'reversals', 'contacts')})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--world', required=True, choices=OBSTACLE_PROFILES['classic'])
    parser.add_argument('--profile', required=True, choices=OBSTACLE_PROFILES)
    parser.add_argument('--seconds', type=float, help='use only the first N simulation seconds')
    args = parser.parse_args()
    try:
        result = audit(args.directory, args.world, args.profile, args.seconds)
    except (ValueError, OSError) as error:
        parser.error(str(error))
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
