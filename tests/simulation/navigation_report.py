#!/usr/bin/env python3
"""Offline navigation reports. Does not import ROS or modify the steady-state verdict."""
import argparse
from collections import defaultdict
import csv
import gzip
import hashlib
import heapq
import json
import math
import os
from pathlib import Path
import subprocess

import numpy as np


def manifest(args):
    root = Path(__file__).resolve().parents[2]
    def git(*command):
        return subprocess.check_output(['git', *command], cwd=root, text=True).strip()
    files = [args.scene / 'sim.yaml', args.scene / 'goals.json', *args.snapshot]
    hashes = {}
    for path in files:
        digest = hashlib.sha256()
        with path.open('rb') as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b''):
                digest.update(chunk)
        hashes[str(path.resolve())] = digest.hexdigest()
    return dict(commit=git('rev-parse', 'HEAD'), dirty=bool(git('status', '--porcelain')),
                prefixes=os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep),
                sha256=hashes, evaluator=vars(args), clock='sim',
                run=json.loads(args.run_metadata.read_text()) if args.run_metadata else None)


def stats(values):
    a = np.asarray(values, dtype=float)
    if not len(a):
        return {'n': 0}
    if not np.isfinite(a).all():
        raise ValueError('nonfinite timing or coordinate')
    return dict(n=len(a), **{f'p{q}': float(np.percentile(a, q)) for q in (50, 95, 99)},
                maximum=float(a.max()))


def benchmark(path):
    groups = defaultdict(list)
    with path.open() as stream:
        for row in csv.DictReader(stream):
            groups[int(row['hz']), row['stage']].append(row)
    report = {}
    for stage, count in [('plan', 40), ('mpc', 400)]:
        paired = {}
        for hz in (50, 100):
            rows = groups[hz, stage]
            by_key = {(int(r['seed']), int(r['index'])): float(r['ms']) for r in rows}
            if len(by_key) != len(rows) or set(by_key) != {
                    (s, i) for s in range(1, 6) for i in range(count)}:
                raise ValueError(f'incomplete or duplicate {stage}/{hz} pairs')
            budget = 100 if stage == 'plan' else 1000 / hz
            paired[hz] = by_key
            summary = dict(ms=stats(list(by_key.values())), budget_ms=budget,
                           over_budget=sum(t > budget for t in by_key.values()),
                           deadline_flags=sum(int(r['deadline']) for r in rows),
                           failed=sum(r['ok'] != '1' for r in rows),
                           by_seed={s: stats([t for (seed, _), t in by_key.items() if seed == s])
                                    for s in range(1, 6)})
            if stage == 'plan':
                for metric in ('grid_ms', 'esdf_ms', 'frontend_ms', 'validation_ms'):
                    summary[metric] = stats([r[metric] for r in rows])
            report[f'{stage}/{hz}'] = summary
        report[f'{stage}/paired_100_minus_50_ms'] = stats(
            [paired[100][key] - value for key, value in paired[50].items()])
    return report


def error_metrics(truth, poses):
    """Interpolate in a fixed field frame, never align each side of a reset independently."""
    def sample(series, time):
        times, xy = series
        i = int(np.searchsorted(times, time))
        if i < len(times) and times[i] == time:
            return xy[i]
        if not 0 < i < len(times) or times[i] - times[i-1] > .25:
            return None
        alpha = (time - times[i-1]) / (times[i] - times[i-1])
        return xy[i-1] * (1 - alpha) + xy[i] * alpha

    def series(data):
        times = sorted(data)
        return np.array(times), np.array([data[t] for t in times])

    reference = series(truth)
    estimate = series(poses)
    residuals, relative = [], []
    for t in estimate[0]:
        actual = sample(reference, t)
        if actual is None:
            continue
        err = poses[t] - actual
        residuals.append(float(np.linalg.norm(err)))
        prior, target = sample(estimate, t - 1), sample(reference, t - 1)
        if prior is not None and target is not None:
            relative.append(float(np.linalg.norm(err - (prior - target))))
    return dict(xy_m=stats(residuals), relative_1s_m=stats(relative),
                coverage=len(residuals) / max(1, len(poses)),
                rmse_m=math.sqrt(np.mean(np.square(residuals))) if residuals else None,
                final_m=residuals[-1] if residuals else None)


def fault_score(events, injected, automatic):
    """Single fault window. Require actual evidence rather than inferring a stop from silence."""
    times = {'injected': injected}
    unsafe = []
    old = None
    cancelled = False
    stop_start = last_truth = None
    for e in events:
        t, kind = e['sim'], e['event']
        v = e.get('values', {})
        phase = v.get('localization_gate')
        if t < injected:
            if phase == 'running':
                old = int(v['execution_epoch'])
            continue
        if kind == 'localization_state':
            if e.get('status') in ('SUSPECT', 'LOST', 'INITIALIZING'):
                if 'commit' in times:
                    unsafe.append('repeated_loss_after_commit')
                times.setdefault('untrusted', t)
            elif (e.get('status') == 'NORMAL' and e.get('pose_trusted') == 'true'
                  and e.get('tf_published') == 'true' and e.get('tf_frozen') == 'false'
                  and 0 <= t - int(e['stamp_ns']) * 1e-9 <= .25 and 'untrusted' in times):
                times.setdefault('trusted', t)
        if kind == 'status' and e['action'] in ('navigate_to_pose', 'navigate_through_poses'):
            cancelled |= e['state'] in (5, 6)
        if phase and phase != 'running' and v.get('planning_result') == 'localization_hold':
            times.setdefault('untrusted', t)  # stream timeout may have no LOST packet
            times.setdefault('stop_request', t)
        if 'stop_request' not in times:
            continue
        if phase in ('await_new_path', 'await_validated_trajectory'):
            times.setdefault('stable', t)
        if phase == 'running':
            if (old is None or int(v['execution_epoch']) <= old or cancelled or not automatic
                    or not {'stable', 'trusted', 'stopped'} <= times.keys()):
                unsafe.append('unauthorized_commit')
            times.setdefault('commit', t)
        if kind == 'command' and e['topic'] == 'cmd_vel_sim':
            if math.hypot(*e['velocity'][:2]) <= .001:
                times.setdefault('zero', t)
            elif 'zero' in times and ('commit' not in times or cancelled):
                unsafe.append('motion_while_held')
        if kind == 'truth' and 'zero' in times:
            if last_truth is not None and (t < last_truth or t - last_truth > .25):
                unsafe.append('truth_gap_during_hold')
            last_truth = t
            if e['speed'] <= .03:
                if stop_start is None:
                    stop_start = t
                if t - stop_start >= .1:
                    times.setdefault('stopped', t)
            else:
                stop_start = None
                if 'stopped' in times:
                    if 'commit' not in times or cancelled:
                        unsafe.append('unauthorized_restart')
                    times.setdefault('resumed', t)
    required = {'untrusted', 'stop_request', 'zero', 'stopped'}
    if automatic:
        required |= {'trusted', 'stable', 'commit', 'resumed'}
    missing = sorted(required - times.keys())
    return dict(times=times, missing=missing, violations=sorted(set(unsafe)),
                sequence_ok=not missing and not unsafe and old is not None,
                resume_s=times['resumed'] - injected if 'resumed' in times else None)


class CloudAges:
    """A cloud may precede the truth packet advancing Trace.now past its source stamp."""
    def __init__(self):
        self.pending = []
        self.latest = {}

    def add(self, event):
        if event['points'] and event['t'] > 0:
            heapq.heappush(self.pending, (event['t'], event['name']))

    def at(self, t):
        while self.pending and self.pending[0][0] <= t:
            stamp, name = heapq.heappop(self.pending)
            self.latest[name] = max(stamp, self.latest.get(name, 0))
        return {name: t - stamp for name, stamp in self.latest.items()}


def telemetry(events, hz, require_backend=False):
    truth, poses, clouds, requests = {}, {}, CloudAges(), {}
    metrics = defaultdict(list)
    errors = []
    states = []
    last = None
    counters = defaultdict(int)
    wall_start = sim_start = wall_end = sim_end = None
    for e in events:
        t, kind = e['sim'], e['event']
        # Trace.now is zero until the first truth packet, even in a running world.
        if 'wall' in e and t > 0:
            if wall_start is None:
                wall_start, sim_start = e['wall'], t
            wall_end, sim_end = e['wall'], t
        if last is not None and t < last:
            errors.append('clock_rewind')
        last = t
        if kind == 'truth':
            truth[e['stamp']] = np.array([e['x'], e['y']])
        elif kind == 'map_pose':
            poses[e['stamp']] = np.asarray(e['xy'])
        elif kind == 'localization_state':
            states.append(e['status'])
        elif kind == 'cloud':
            clouds.add(e)
        elif kind == 'request':
            requests[e['epoch'], e['version']] = t
        elif kind == 'trajectory':
            start = requests.pop((e['epoch'], e['version']), None)
            if start is not None:
                metrics['request_to_topic_ms'].append(1000 * (t - start))
        elif kind in ('controller', 'planner'):
            for key, value in e['values'].items():
                if key in ('missed_deadline_count', 'rejected_stale_result_count'):
                    counters[f'{kind}/{key}'] += int(value)
                if key == 'esdf_reused':
                    counters[f'{kind}/esdf_reused_samples'] += int(value == 'true')
                if key.endswith('_ms') and float(value) > 0:
                    metrics[f'{kind}/{key}'].append(float(value))
            if kind == 'controller':
                for name, age in clouds.at(t).items():
                    metrics[f'age/{name}_s'].append(age)
    position = error_metrics(truth, poses)
    control = metrics['controller/total_control_time_ms']
    if not control or not position['xy_m']['n'] or not metrics['age/raw_s']:
        errors.append('missing_control_truth_pose_or_raw_cloud')
    if require_backend and not states:
        errors.append('missing_backend')
    rtf = ((sim_end - sim_start) / (wall_end - wall_start)
           if wall_end is not None and wall_end > wall_start else None)
    return dict(errors=sorted(set(errors)), position=position, sampled_counts=dict(counters), rtf=rtf,
                samples={key: stats(val) for key, val in metrics.items()},
                sampled_control_overruns=sum(ms > 1000 / hz for ms in control),
                backend_samples=len(states), unmatched_requests=len(requests))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path, help='benchmark CSV or telemetry.jsonl.gz')
    parser.add_argument('--hz', type=int, choices=[50, 100], default=50)
    parser.add_argument('--require-backend', action='store_true')
    parser.add_argument('--injected', type=float, help='fault injection sim timestamp')
    parser.add_argument('--automatic', action='store_true')
    args = parser.parse_args()
    if args.automatic and args.injected is None:
        parser.error('--automatic requires --injected')
    if args.input.suffix == '.csv':
        result = benchmark(args.input)
        ok = not any(row.get('failed') for row in result.values())
    else:
        with gzip.open(args.input, 'rt') as stream:
            result = telemetry((json.loads(line) for line in stream), args.hz, args.require_backend)
        ok = not result['errors']
        if args.injected is not None:
            with gzip.open(args.input, 'rt') as stream:
                score = fault_score((json.loads(line) for line in stream), args.injected, args.automatic)
            result['fault'] = score
            ok &= score['sequence_ok']
    print(json.dumps(result, indent=2, allow_nan=False))
    return int(not ok)


if __name__ == '__main__':
    raise SystemExit(main())
