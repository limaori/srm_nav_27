#!/usr/bin/env python3
"""Offline RMUL arrival probe with fixed detections and an independent scorer.

The robot follows a simple goal controller, not a reconstructed Nav2 stack.
Changing the pose cannot change the recorded visibility or obstacle motion.
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np

from compare_predictive_guard import PredictiveGuard, Tracker, rmul_grid

STEP = .05
TOLERANCE = .40
HOLD = 2.


def approach(mode, snapshots, start, position, goal, grid, yielding=False):
    """Return sampled odometry, time of arrival and guard interventions."""
    tracker, guard = Tracker(), PredictiveGuard(mode)
    stamps = np.array([s['t'] for s in snapshots])
    first = int(np.searchsorted(stamps, start))
    if first < 56 or first >= len(stamps) or stamps[first]-start >= STEP:
        raise ValueError('need start time inside capture with 2.8 seconds of prior observations')
    pos = position.copy()
    vel = previous = np.zeros(2)
    arrived = None
    turns = waiting = 0
    trace = []
    for j in range(first-56, min(len(stamps), first+165+int(HOLD/STEP))):
        if (snapshots[j]['epoch'] != snapshots[first]['epoch'] or
                snapshots[j]['frame'] != 'odom' or
                (j > first-56 and abs(stamps[j]-stamps[j-1]-STEP) > .005)):
            raise ValueError('need continuous 20 Hz odom detections in a single epoch')
        now = stamps[j]
        tracker.update(now, [np.asarray(p) for p in snapshots[j]['xy']])
        guard.observe(tracker.tracks)
        if j < first:
            continue
        trace.append([now, *pos])
        if arrived is None and j >= first+165:
            break
        if arrived is not None and now-arrived >= HOLD-1.e-6:
            break
        diff = goal-pos
        distance = np.linalg.norm(diff)
        if arrived is None and distance <= TOLERANCE and np.linalg.norm(vel) < .10:
            arrived = now
        cmd = (diff * min(2.6, 1.25/max(.001, distance))
               if arrived is None and distance > TOLERANCE else np.zeros(2))
        guard.predict(pos+np.arange(31)[:, None]*.02*cmd, now)
        output, info = guard.choose(cmd, pos, tracker.tracks, grid, now, vel, previous,
                                    scan_stamp=now, goal=goal, tolerance=TOLERANCE,
                                    yield_on_turn=yielding)
        turns += int(output @ cmd < math.sqrt(.5)*np.linalg.norm(cmd)*np.linalg.norm(output) - 1.e-8)
        waiting += int(info['reason'] == 'parking')
        # One-cycle command lag, including queued acceleration at the edge of the goal.
        delta = previous - vel
        limit = 4.949 if delta @ vel < 0. else 10.
        after = vel + delta*min(1., STEP*limit/max(.001, np.linalg.norm(delta)))
        pos += (vel+after)*(.5*STEP)
        vel, previous = after, output
    return np.asarray(trace), arrived, turns, waiting


def score(trace, arrival, vehicles, goal):
    """Only this function accesses obstacle truth. Flag truncated evidence."""
    t = trace[:, 0]
    end = t[0]+165*STEP if arrival is None else arrival+HOLD
    complete = bool(t[-1] >= end-1.e-5)
    if any(v[0, 0] > t[0] or v[-1, 0] < t[-1] or not np.isfinite(v).all()
           or np.any(np.diff(v[:, 0]) <= 0.) or np.any(np.diff(v[:, 0]) > STEP+1.e-5) for v in vehicles):
        raise ValueError('incomplete obstacle scoring data')
    # Split each 50 ms segment into four intervals. Include the final instant.
    times = np.linspace(t[0], t[-1], 4*(len(t)-1)+1)
    xy = np.column_stack([np.interp(times, t, axis) for axis in trace[:, 1:].T])
    gap = np.full(len(times), np.inf)
    for vehicle in vehicles:
        car = np.column_stack([np.interp(times, vehicle[:, 0], axis) for axis in vehicle[:, 1:3].T])
        gap = np.minimum(gap, np.linalg.norm(car-xy, axis=1) - .433 - .275)
    parked = times >= arrival-1.e-6 if arrival is not None else np.zeros(len(times), bool)
    inside = parked.any() and np.linalg.norm(xy[parked]-goal, axis=1).max() <= TOLERANCE
    return dict(arrive_s=round(arrival-t[0], 3) if arrival is not None else None,
                approach_gap_m=round(float(gap[~parked].min()), 4) if (~parked).any() else None,
                complete=complete,
                hold_gap_m=round(float(gap[parked].min()), 4) if complete and parked.any() else None,
                held=bool(inside and gap.min() > 0.) if complete else None,
                length_m=round(float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()), 3))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('obstacles', type=Path, help='five CSV files from the same RMUL simulation')
    parser.add_argument('--starts', type=float, nargs='+', required=True, help='ROS seconds')
    parser.add_argument('--goal', type=float, nargs=2, default=[6.30, 4.30], help='map x y')
    parser.add_argument('--yield-on-turn', action='store_true')
    args = parser.parse_args()
    with args.capture.open() as stream:
        rows = list(map(json.loads, stream))
    samples = [row[2] for row in rows if row[0] == 'tracks']
    poses = [row[2:5] for row in rows if row[0] == 'pose']
    transforms = [row[2:] for row in rows if row[0] == 'map']
    if not poses or not transforms or not samples:
        parser.error('capture requires odometry, map transform and tracked detections')
    tf = np.median(transforms, axis=0)
    grid = rmul_grid()
    grid.set_transform(*tf[:2], 2*math.atan2(*tf[2:]))
    goal = (np.asarray(args.goal)-tf[:2]) @ grid.rotation.T
    # Only load the time window under test, even during a long live run.
    def window(path):
        with path.open() as stream:
            next(stream)
            for row in stream:
                t = float(row.partition(',')[0])
                if t > max(args.starts)+11.:
                    break
                if t >= min(args.starts)-.1:
                    yield row

    vehicles = [np.loadtxt(window(args.obstacles / f'random_obstacle_legacy_{i}.csv'),
                           delimiter=',', usecols=(0, 1, 2), ndmin=2) for i in range(1, 6)]
    if any(len(v) < 2 for v in vehicles):
        parser.error('missing scoring data in the requested time window')
    for start in args.starts:
        stamp, x, y = min(poses, key=lambda p: abs(p[0]-start))
        if abs(stamp-start) > STEP:
            parser.error('missing start pose')
        for mode in ('legacy', 'predictive'):
            trace, arrival, turns, waits = approach(mode, samples, start, np.array([x, y]),
                                                    goal, grid, args.yield_on_turn)
            trace[:, 1:] = trace[:, 1:] @ grid.rotation + tf[:2]
            result = score(trace, arrival, vehicles, np.asarray(args.goal))
            print(json.dumps(dict(mode=mode, start=start, turns=turns, parking_frames=waits,
                                  **result), allow_nan=False), flush=True)


if __name__ == '__main__':
    main()
