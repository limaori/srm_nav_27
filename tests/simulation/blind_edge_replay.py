#!/usr/bin/env python3
"""Static synthetic scan replay. No ROS, no real map updates, no driving commands."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

CELL = .05
STEP = .033
FRONT = .30  # Synthetic footprint, NOT a calibration of the robot.


def evidence(scan, age):
    """Adjacent measured supports in the travel frame. No map, ground truth or hole filling."""
    if not 0 <= age <= .15:
        return 'stale', None
    # Each row is a separate ray strip; require two smooth cells on BOTH sides.
    dz = np.diff(scan, axis=1)
    support = (abs(dz[:, :-2]) < .02) & (abs(dz[:, 2:]) < .02)
    jump = dz[:, 1:-1]
    for sign in (-1, 1):
        rows, cols = np.nonzero(support & (sign * jump > STEP))
        for col in np.unique(cols):
            near = np.abs(cols - col) <= 1
            if len(np.unique(rows[near])) >= 6:
                return ('drop' if sign < 0 else 'rise'), float(np.median(cols[near]) + 2) * CELL
    if np.any(np.isfinite(scan).sum(axis=0) < 6):
        return 'unknown', None
    return 'continuous', None


def prior_check(group, sign, edge):
    # Known edge at x=2; an alternate ramp across the last four rows joins both decks.
    from step_field_navigation import reachable_surface
    x = (np.arange(80) + .5) * CELL
    field = np.zeros((20, len(x)))
    if group != 'T1':
        field[:16] = sign * .05 * (x >= 2.)
        field[16:] = sign * np.clip((x - 1.75) * .1, 0, .05)
    free = reachable_surface(field, [(5, 0)], STEP)
    ix = round(edge / CELL)
    return {'prior_blocks_here': not bool(free[5, ix-1:ix+1].all()),
            'prior_far_side_reachable': bool(free[5, -1])}


def ground(probe, t, x, y, z):
    valid = np.isfinite(z)
    points = np.column_stack((x[valid], y[valid], z[valid]))
    probe.stdin.write(f'{t} {len(points)}\n')
    np.savetxt(probe.stdin, points, fmt='%.6f')
    probe.stdin.flush()
    output = np.fromstring(probe.stdout.readline(), sep=' ')
    if len(output) != len(points):
        raise RuntimeError('ground probe dropped a sample')
    height = np.full_like(z, np.nan)
    height[valid] = output
    return height


def scenario(probe, group, seed, sign, dump):
    # Paired T0/T1 scans are identical. T2 moves only the physical edge to prior free space.
    edge = 1.50 if group == 'T2' else 2.
    positive = group in ('T0', 'T1', 'T2')
    rng = np.random.default_rng(seed)
    skew = (seed - 3) * .08
    x, y = np.meshgrid((np.arange(24) + .5) * CELL, np.arange(-6, 7) * CELL)
    result = dict(group=group, seed=seed, sign=sign, candidate_m=None, baseline_m=None,
                  false_marks=0, unknown_scans=0, scans=0)
    if positive:
        result.update(prior_check(group, sign, edge))
    for i in range(1 + round((edge - .40) / .10)):
        t = 1 + i * .1
        distance = edge - i * .10
        dx = x - distance - skew * y
        if group == 'ramp':
            z = sign * .18 * np.clip(dx + .2, 0, .4)
        else:
            z = sign * (.05 if positive else .012) * (dx >= 0)
        z += rng.normal(0, .002, z.shape)
        z[rng.random(z.shape) < .06] = np.nan
        if group == 'occlusion':
            z[abs(dx) < .15] = np.nan
        h = ground(probe, t, x, y, z)
        mark = (h >= .10) & (h < .50)
        label, estimate = evidence(z, 0.)
        remaining = round(distance - FRONT - .30 * abs(skew), 5)
        result['scans'] += 1
        result['unknown_scans'] += int(label == 'unknown')
        if result['baseline_m'] is None and np.any(mark & (abs(dx) <= .075)):
            result['baseline_m'] = remaining
        if estimate is not None:
            if positive and abs(estimate - distance) <= .075 and label == ('rise' if sign > 0 else 'drop'):
                if result['candidate_m'] is None:
                    result['candidate_m'] = remaining
            else:
                result['false_marks'] += 1
        if dump is not None:
            np.savez_compressed(dump / f'{group}_{seed}_{sign}_{i}.npz',
                                x=x, y=y, z=z, height=h, marked=mark, stamp=t, truth_dx=dx,
                                robot_x=i * .1, edge_x=edge,
                                label=label, candidate=np.nan if estimate is None else estimate)
    result['ok'] = not result['false_marks'] and (not positive or (
        result['prior_blocks_here'] == (group == 'T0') and result['prior_far_side_reachable']
        and result['candidate_m'] is not None)) and (group != 'occlusion' or result['unknown_scans'] > 0)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('probe', type=Path)
    parser.add_argument('--dump', type=Path)
    args = parser.parse_args()
    if args.dump:
        args.dump.mkdir(exist_ok=True, parents=True)
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'scripts/mapping'))
    rows = []
    with subprocess.Popen([str(args.probe.resolve())], text=True, stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE) as probe:
        for group in ('T0', 'T1', 'T2', 'ramp', 'seam', 'occlusion'):
            for sign in (-1, 1):
                for seed in range(1, 6):
                    rows.append(scenario(probe, group, seed, sign, args.dump))
        probe.stdin.close()
        if probe.wait(timeout=5):
            raise RuntimeError('ground probe failed')
    print(json.dumps({'scope': 'synthetic_evidence_only', 'runs': rows,
                      'crossing': None, 'braking_margin_m': None}, indent=2))
    return int(not all(row['ok'] for row in rows))


if __name__ == '__main__':
    raise SystemExit(main())
