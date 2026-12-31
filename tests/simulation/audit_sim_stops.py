#!/usr/bin/env python3
"""Check physical motion during sustained zero-translation commands in a saved sim run."""
import argparse
import json
from pathlib import Path

import numpy as np

from audit_rmul_decision import series


def contact_frames(data, truth):
    """The recorder latches Gazebo contacts onto the nearest truth sample."""
    cars = data.get('ulCars', [])
    if data.get('launch', {}).get('dynamic_obstacles') is False:
        if cars:
            raise ValueError('Unexpected obstacle replay in a run without cars')
        return [[] for _ in truth]
    if (len(cars) != len(truth) or
            any(row[1] in ('动态车回放截断', '缺少动态车回放') for row in data.get('events', []))):
        raise ValueError('Missing or truncated obstacle replay')
    hits = []
    for (ms, frame), pose in zip(cars, truth):
        if (ms != pose[0] or len(frame) != 5 or {c[0] for c in frame} != {1, 2, 3, 4, 5}
                or not all(len(c) >= 4 and isinstance(c[3], bool) for c in frame)):
            raise ValueError('Incomplete or misaligned obstacle replay')
        hits.append([c[0] for c in frame if c[3]])
    return hits


def stopped_motion(data, start=None, end=None):
    """Measure peak XY excursion after allowing 0.30 sim seconds for braking.

    The debug recorder uses wall milliseconds for command receipt, and stores
    the simulation clock on truth rows. Do not bridge missing commands or poses.
    Body spin is independent of a request to stop translating.
    """
    if data.get('mode') != 'sim' or data.get('truncated'):
        raise ValueError('Expected a complete simulation recording')
    truth = data.get('truth', [])
    if len(truth) < 2 or any(len(r) < 8 for r in truth):
        raise ValueError('Missing simulation clock')
    ms, x, y, clock = series([[r[0], r[1], r[2], r[7]] for r in truth], 4).T
    if np.any(np.diff(clock) < 0) or clock[-1] <= clock[0]:
        raise ValueError('Invalid simulation clock')
    start = clock[0] if start is None else start
    end = clock[-1] if end is None else end
    if not clock[0] <= start < end <= clock[-1]:
        raise ValueError('Time window outside recorded truth')
    hits = contact_frames(data, truth)
    stamp, vx, vy = series(data.get('sim', []), 3).T
    sim = np.interp(stamp, ms, clock)
    ids = np.flatnonzero((np.hypot(vx, vy) <= .01) & (sim >= start) & (sim <= end)
                         & (stamp >= ms[0]) & (stamp <= ms[-1]))
    if not len(ids):
        return []
    # Require observed commands throughout a stop. Break at gaps over 150 ms.
    breaks = np.flatnonzero((np.diff(ids) > 1) | (np.diff(stamp[ids]) > 150)) + 1
    periods = []
    for run in np.split(ids, breaks):
        a, b = sim[run[0]], sim[run[-1]]
        if len(run) < 4 or b - a < .5 - 1.e-6:
            continue
        after = a + .30
        left, right = np.searchsorted(clock, [after, b])
        # Even a missing interval straddling a window edge must not be
        # turned into a plausible-looking trajectory by interpolation.
        if clock[left] > after:
            left -= 1
        if np.any(np.diff(clock[left:right + 1]) > .15 + 1.e-6):
            continue
        keep = np.arange(np.searchsorted(clock, after), np.searchsorted(clock, b, side='right'))
        times = np.r_[after, clock[keep], b]
        if len(keep) < 2:
            continue
        px = np.interp(times, clock, x)
        py = np.interp(times, clock, y)
        distance = np.hypot(px - px[0], py - py[0])
        peak = int(distance.argmax())
        periods.append(dict(start_s=round(float(a), 4), end_s=round(float(b), 4),
                            n=len(run), observed_s=round(float(b - after), 4),
                            peak_s=round(float(times[peak]), 4),
                            peak_ms=int(np.interp(times[peak], clock, ms)),
                            max_move_m=round(float(distance[peak]), 5),
                            contact_cars=sorted({car for i in keep for car in hits[i]}),
                            over_5cm=bool(distance[peak] > .05)))
    return periods


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path)
    parser.add_argument('--start', type=float, help='first simulation second to inspect')
    parser.add_argument('--end', type=float, help='last simulation second to inspect')
    args = parser.parse_args()
    try:
        periods = stopped_motion(json.loads(args.recording.read_text()), args.start, args.end)
    except (OSError, ValueError, IndexError, KeyError, TypeError) as exc:
        parser.error(str(exc))
    print(json.dumps(dict(stops=len(periods), over_5cm=sum(r['over_5cm'] for r in periods),
                          periods=periods), indent=2))


if __name__ == '__main__':
    main()
