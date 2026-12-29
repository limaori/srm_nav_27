"""Reproducible field-free closed-loop comparison and optional same-frame audit.

No ROS, Gazebo, reference truth topic, or chassis commands. Synthetic ground
truth is used to generate noisy LiDAR arcs and score the run, never as a track.
"""
import argparse
from collections import Counter, deque
import json
import math
from pathlib import Path
import sys
import time

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/bringup/srm27_nav_tools/scripts'))
from cloud_motion import FloorMap, Tracker, detect
from predictive_guard import PredictiveGuard


def command_metrics(commands, outputs):
    mag = np.linalg.norm(commands, axis=1)
    speed = np.linalg.norm(outputs, axis=1)
    forward = (outputs * commands).sum(axis=1) / np.maximum(.001, mag)
    active = mag >= .05
    return dict(samples=int(active.sum()), forward_mps=float(forward[active].mean()) if active.any() else None,
                turn_over_45=int((active & (speed >= .05) &
                                  (forward < speed * math.cos(math.radians(45)) - 1.e-8)).sum()),
                stops=int((active & (speed < .05)).sum()))


def rmul_grid():
    image = Image.open(ROOT / 'maps/rmul_2027/simulation/navigation.pgm')
    return FloorMap(np.asarray(image)[::-1] < 250, .05, [-.5, -.5])


def replay(path, yield_on_turn=False):
    """Use receipt order for state and pair Twist streams by index after validating timing."""
    with open(path) as stream:
        rows = list(map(json.loads, stream))
    ins, outs = [np.array([r[1:] for r in rows if r[0] == key]) for key in ('in', 'out')]
    if len(outs) != len(ins) or not len(ins) or np.max(np.abs(ins[:, 0]-outs[:, 0])) > .025:
        raise ValueError('unpaired command streams')
    pose_times = np.array([r[1:3] for r in rows if r[0] == 'pose'])
    if not len(pose_times) or np.any(np.diff(pose_times[:, 1]) < 0.):
        raise ValueError('missing or discontinuous odometry clock')
    grid = rmul_grid()
    origin = plan = None
    goal_frames = 0
    tracker = Tracker()
    guard = PredictiveGuard('predictive')
    previous = np.zeros(2)
    beam = False
    pos = None
    epoch = None
    output, runtime, reasons = [], [], Counter()
    used = 0
    for key, receipt, *values in rows:
        if key == 'beam':
            if beam != values[0]:
                guard.release()
                guard.predict(None, 0.)
            beam = values[0]
        elif key == 'map':
            x, y, z, w = values
            grid.set_transform(x, y, 2*math.atan2(z, w))
            origin = np.array([x, y])
        elif key == 'plan':
            plan = values
        elif key == 'pose':
            stamp, x, y, z, w, vx, vy = values
            pos = np.array([x, y])
            c, s = 1.-2*z*z, 2*z*w
            vel = np.array([c*vx-s*vy, s*vx+c*vy])
        elif key == 'tracks':
            snap = values[0]
            if snap['epoch'] != epoch:
                guard.reset()
                tracker = Tracker()
                if epoch is not None:
                    plan = None
                epoch = snap['epoch']
            tracker.update(snap['t'], [np.array(p) for p in snap['xy']])
            guard.observe(tracker.tracks)
        elif key == 'mpc':
            at, frame, points = values
            if not beam:
                guard.predict(np.array(points)[:, 1:] if frame == 'odom' and 4 <= len(points) <= 300
                              else None, at)
        elif key == 'in':
            now = np.interp(receipt, *pose_times.T)
            cmd = np.array(values)
            start = time.perf_counter()
            if pos is None or origin is None or not -.05 <= now-stamp <= .25 or not -.05 <= now-tracker.stamp <= .25:
                guard.release()
                previous = np.zeros(2)
                reasons['stale'] += 1
            elif beam:
                previous = cmd
                reasons['passage'] += 1
            else:
                goal = None
                if plan and plan[2] is not None and -.05 <= now-plan[0] <= 2.:
                    if plan[1] == 'map':
                        goal = (np.asarray(plan[2]) - origin) @ grid.rotation.T
                    elif plan[1] == 'odom':
                        goal = np.asarray(plan[2])
                goal_frames += int(goal is not None)
                # This audit uses the recorded chassis state. Use the actual
                # previous output for lag and independent proposal history for scoring.
                applied = outs[len(output)-1, 1:] if output else vel
                previous, status = guard.choose(cmd, pos + vel*max(0., now-stamp), tracker.tracks,
                                                grid, now, vel, applied, scan_stamp=tracker.stamp,
                                                goal=goal, yield_on_turn=yield_on_turn)
                reasons[status['reason']] += 1
                used += int(status['mpc'])
            runtime.append((time.perf_counter() - start)*1000)
            output.append(previous)
    return dict(pairs=len(ins), receipt_p50_ms=float(np.median(outs[:, 0]-ins[:, 0])*1000),
                upstream_low=int((np.linalg.norm(ins[:, 1:], axis=1) < .05).sum()),
                recorded=command_metrics(ins[:, 1:], outs[:, 1:]),
                predictive=command_metrics(ins[:, 1:], np.array(output)),
                reasons=reasons, mpc=used, goal_frames=goal_frames,
                p95_ms=float(np.percentile(runtime, 95)), over_20ms=int((np.array(runtime) > 20.).sum()))


def scenarios(t):
    # Drive along +x from (0,0) to (6,0). Each case has an independent scene.
    return {
        'clear': [],
        'offset': [(2.6, -1.1 + 2.7*t)],
        'crossing': [(2.6, -2.6 + 1.9*t)],
        'oncoming': [(5.1 - 1.8*t, .05)],
        'parallel': [(1.2 + 1.8*t, 1.)],
        'slow': [(1.8 + .85*t, .03)],
        'reverse': [(2.8, 1.8 - 2.4*abs(t-.68))],
        'braking': [(1.8 + min(.82, 1.1*t), -.05)],
        'blind': [(3.1, -3.3 + 2.2*t)],
        'shuttle': [(3., 1.65*math.sin(1.9*t))],
        'narrow': [(3., -3.+2.*t)],
        'multiple': [(2.1, -1.8 + 1.7*t), (4.6, 4.8 - 1.85*t)],
    }


def lidar(cars, pos, noise):
    arcs = []
    for centre, perturb in zip(cars, noise):
        delta = centre - pos
        if np.linalg.norm(delta) < 5.3:
            angles = math.atan2(delta[1], delta[0]) + np.linspace(-1., 1., 24)
            arc = centre - .274*np.column_stack((np.cos(angles), np.sin(angles))) + perturb
            arcs.append(np.column_stack((arc, np.full(len(arc), .18))))
    return np.concatenate(arcs) if arcs else np.empty((0, 3))


def trial(name, mode, seed=2700, yield_on_turn=False):
    data = np.zeros((280, 400))
    data[[0, -1]] = data[:, [0, -1]] = 1
    if name == 'narrow':
        data[[127, 153], :123] = 1
        data[[127, 153], 157:] = 1
    grid = FloorMap(data, .05, [-4., -7.])
    rng = np.random.default_rng(seed)
    tracker, guard = Tracker(), PredictiveGuard(mode)
    pos, vel, previous = np.zeros(2), np.array([1.9, 0.]), np.array([1.9, 0.])
    # The guard is evaluated on commands only. It may slow or sidestep,
    # while the plant below applies a one-cycle lag to that chosen command.
    dt = .05
    queue = deque([vel.copy()])
    closest, max_offset, length, stops, turns, elapsed = math.inf, 0., 0., 0, 0, []
    for k in range(180):
        now = k*dt
        cars = np.array(scenarios(now)[name]).reshape(-1, 2)
        noise = rng.normal(0., .006, (len(cars), 24, 2))
        cloud = lidar(cars, pos, noise)
        if name == 'blind' and 15 <= k < 21:
            cloud = cloud[:0]
        tracker.update(now, detect(cloud, pos, grid))
        guard.observe(tracker.tracks)
        cmd = np.array([min(1.9, 2.8*(6.-pos[0])), -2.1*pos[1]])
        cmd *= min(1., 1.9/max(.01, np.linalg.norm(cmd)))
        guard.predict(pos + np.arange(31)[:, None]*.02*cmd, now)
        start = time.perf_counter()
        previous, status = guard.choose(cmd, pos, tracker.tracks, grid, now, vel, previous,
                                        scan_stamp=tracker.stamp, yield_on_turn=yield_on_turn,
                                        goal=np.array([6., 0.]), tolerance=.10)
        elapsed.append(1000*(time.perf_counter()-start))
        queue.append(previous)
        applied = queue.popleft()
        stops += int(np.linalg.norm(previous) < .05 and np.linalg.norm(cmd) >= .05)
        turns += int(previous @ cmd < .70710678*np.linalg.norm(cmd)*np.linalg.norm(previous) - 1.e-8)
        delta = applied - vel
        limit = 4.949 if delta @ vel < 0. else 10.
        next_vel = vel + delta * min(1., limit*dt/max(.001, np.linalg.norm(delta)))
        step = .5*(vel+next_vel)*dt
        # Score intermediate positions as well as scan timestamps.
        for u in (0., .25, .5, .75, 1.):
            future = np.array(scenarios(now+u*dt)[name]).reshape(-1, 2)
            here = pos + step*u
            if len(future):
                closest = min(closest, np.linalg.norm(future-here, axis=1).min() - .433 - .275)
            closest = min(closest, float(grid.clearance(here)) - .433)
        pos += step
        vel = next_vel
        length += np.linalg.norm(step)
        max_offset = max(max_offset, abs(pos[1]))
        if np.linalg.norm(pos - [6., 0.]) < .10:
            break
    return dict(arrived=bool(np.linalg.norm(pos-[6., 0.]) < .10), seconds=round(now+dt, 3),
                gap=round(float(closest), 3), offset=round(float(max_offset), 3),
                length=round(float(length), 3), stops=stops, turns=turns,
                p95_ms=round(float(np.percentile(elapsed, 95)), 3))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--replay', type=Path)
    parser.add_argument('--seed', type=int, default=2700)
    parser.add_argument('--yield-on-turn', action='store_true', help='UL detour and simulated referee')
    args = parser.parse_args()
    if args.replay:
        print(json.dumps(replay(args.replay, args.yield_on_turn), allow_nan=False))
        return
    for name in scenarios(0.):
        print(json.dumps(dict(case=name, **{m: trial(name, m, args.seed, args.yield_on_turn)
                                           for m in ('legacy', 'predictive')})), flush=True)


if __name__ == '__main__':
    main()
