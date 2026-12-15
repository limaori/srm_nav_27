#!/usr/bin/env python3
"""Aggregate independent slalom traces; never bridge idle gaps or pool route percentiles."""
import argparse
from collections import Counter, defaultdict
import gzip
import json
import math
from pathlib import Path
from statistics import mean

from navigation_report import CloudAges, stats, telemetry


def resource_samples(rows, start, end):
    prev = None
    for t, children in rows:
        if not start <= t <= end:
            continue
        if prev is not None:
            t0, last = prev
            if 0 < t - t0 < 1.5 and children.keys() == last.keys():
                cpu = {pid: (v[1] - last[pid][1]) / (t - t0) for pid, v in children.items()}
                yield dict(cores=sum(cpu.values()), rss_mib=sum(v[2] for v in children.values()) / 2**20,
                           threads=sum(v[3] for v in children.values()),
                           **{name + '_cores': sum(cpu[p] for p, v in children.items() if v[0] == name)
                              for name in ('controller_server', 'planner_server')})
        prev = t, children


def measurements(events, rows, origin):
    samples = defaultdict(list)
    counts = Counter()
    previous = request = start = end = None
    first_request = False
    sent_goal = first_control = None
    clouds = CloudAges()
    pending = {}
    for e in events:
        kind, t = e['event'], e['wall']
        if kind == 'cloud':
            clouds.add(e)
        if kind == 'goal_sent':
            sent_goal = t
            first_control = None
            first_request = True
            previous = request = None
            if start is None:
                start = t
        if start is None:
            continue  # Ignore latched statuses and pre-action warmup.
        if kind == 'status' and e['action'] == 'navigate_to_pose' and e['state'] in (4, 5, 6):
            end = t
        if (sent_goal is not None and e.get('topic') == 'cmd_vel_sim'
                and math.hypot(*e['velocity'][:2]) > .03):
            samples['goal_to_motion_command_wall_ms'].append(1000 * (t - sent_goal))
            sent_goal = None
        if kind == 'request':
            pending[e['epoch'], e['version']] = t
            if first_request:
                request = t
                first_request = False
        if kind == 'trajectory':
            sent = pending.pop((e['epoch'], e['version']), None)
            if sent is not None:
                samples['first_reply_wall_ms'].append(1000 * (t - sent))
        if kind not in ('controller', 'planner'):
            continue
        v = e['values']
        for key in ('planning_time_ms', 'costmap_snapshot_ms', 'esdf_build_ms',
                    'mpc_solve_time_pass1_ms', 'total_control_time_ms'):
            if float(v.get(key, 0)) > 0:
                samples[kind + '/' + key].append(float(v[key]))
        counts[kind + '/esdf_reused'] += int(v['esdf_reused'] == 'true')
        if kind == 'planner':
            counts['planner/' + v['planning_result']] += 1
            continue
        for key in ('missed_deadline_count', 'rejected_stale_result_count'):
            counts[key] += int(v[key])
        if float(v.get('planning_time_ms', 0)) > 0:
            counts['internal/' + v['planning_result']] += 1
        if 'expired' in v['planning_result']:
            counts['expired_callbacks'] += 1
        reason = v.get('external_validation_result', 'none')
        if v['planning_result'].startswith('external_trajectory_rejected:'):
            counts['rejected_callbacks'] += 1
        if reason not in ('accepted', 'none'):
            counts['validation/' + reason] += 1
        if previous and previous['values']['goal_epoch'] == v['goal_epoch']:
            samples['period_ms'].append(1000 * (e['stamp'] - previous['stamp']))
            samples['receipt_gap_wall_ms'].append(1000 * (t - previous['wall']))
        if not previous and v.get('replan_type') == 'full':
            first_control = t, v['trajectory_id']
        if first_control is not None and v['trajectory_id'] != first_control[1]:
            samples['initial_plan_to_switch_wall_ms'].append(1000 * (t - first_control[0]))
            first_control = None
        previous = e
        if request is not None and v['planning_result'] == 'external_trajectory' and reason == 'accepted':
            samples['first_accept_wall_ms'].append(1000 * (t - request))
            request = None  # Only first request-to-acceptance of each goal.
        for name, age in clouds.at(e['sim']).items():
            samples['age_ms/' + name].append(1000 * age)
    counts['unmatched_requests'] += len(pending)
    if start is not None and end is not None and end > start:
        for key in ('cmd_vel_sim', 'cmd_vel_nav_fake'):
            times = [e['wall'] for e in events if e.get('topic') == key and start <= e['wall'] <= end]
            if len(times) > 1:
                samples[key + '_hz'].append((len(times) - 1) / (times[-1] - times[0]))
        for row in resource_samples(rows, origin + start, origin + end):
            for key, value in row.items():
                samples[key].append(value)
    return samples, counts


def group(root):
    with (root / 'resources.jsonl').open() as stream:
        rows = [json.loads(line) for line in stream]
    pooled = defaultdict(list)
    counts = Counter()
    runs = []
    settings = None
    for seed in range(1, 6):
        path = root / f'seed{seed}'
        result = json.loads((path / 'result.json').read_text())
        manifest = json.loads((path / 'manifest.json').read_text())
        meta = manifest['run'].copy()
        if meta.pop('route_seed') != seed or (settings and settings != meta):
            raise ValueError(f'unpaired run: {path}')
        settings = meta
        hz = meta['hz']
        with gzip.open(path / 'telemetry.jsonl.gz', 'rt') as f:
            events = [json.loads(line) for line in f]
        report = telemetry(events, hz, require_backend=True)
        sample, count = measurements(events, rows, result['trace_start_monotonic'])
        for key, values in sample.items():
            pooled[key].extend(values)
        counts.update(count)
        legs = result.get('legs', [])
        position = report['position']
        required = ['controller/total_control_time_ms', 'period_ms', 'cmd_vel_sim_hz', 'cores',
                    'planner/planning_time_ms' if meta['source'] == 'topic' else 'controller/planning_time_ms']
        if meta['source'] == 'topic':
            required.extend(['first_reply_wall_ms', 'first_accept_wall_ms'])
        errors = report['errors'] + ['missing ' + k for k in required if not sample[k]]
        ok = bool(result['checks']) and all(result['checks'].values()) and len(legs) == 2 and not errors
        runs.append(dict(seed=seed, ok=ok, checks=result['checks'], errors=errors, error=result.get('error'),
                         goals=manifest['evaluator']['goal'], start=result.get('initial'),
                         seconds=sum(l['nav_seconds'] for l in legs) if len(legs) == 2 else None,
                         endpoints=[l['goal_error_m'] for l in legs],
                         parked=[l['post_result_peak_speed_mps'] for l in legs],
                         recoveries=sum(l['recoveries'] for l in legs), position=position,
                         rtf=result.get('rtf'), p95_ms=stats(sample['controller/total_control_time_ms']).get('p95'),
                         cores=mean(sample['cores']) if sample['cores'] else None,
                         over=report['sampled_control_overruns'], backend=report['backend_samples']))
    periods = pooled['period_ms']
    counts['period_over_1.5T'] = sum(ms > 1500 / hz + 1e-6 for ms in periods)
    counts['plan_over_100ms'] = sum(ms > 100 for key, values in pooled.items()
                                    if key.endswith('/planning_time_ms') for ms in values)
    counts['receipt_over_1.5T'] = sum(ms > 1500 / hz for ms in pooled['receipt_gap_wall_ms'])
    counts['period_nonpositive'] = sum(ms <= 0 for ms in periods)
    counts['over_budget'] = sum(r['over'] for r in runs)
    counts['qp_over_5ms'] = sum(ms > 5 for ms in pooled['controller/mpc_solve_time_pass1_ms'])
    with (root / 'nav.log').open(errors='replace') as stream:
        counts['nav2_loop_warnings_including_smoke'] = sum('Control loop missed' in line for line in stream)
    n = sum(r['position']['xy_m']['n'] for r in runs)
    summed_squared = sum(r['position']['xy_m']['n'] * (r['position']['rmse_m'] or 0)**2 for r in runs)
    rmse = math.sqrt(summed_squared / n) if n else None
    return dict(settings=settings, runs=runs, counts=counts, rmse_m=rmse,
                samples={key: stats(v) for key, v in pooled.items()},
                observed_hz=1000 / mean(periods) if periods and mean(periods) > 0 else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directories', type=Path, nargs='+')
    args = parser.parse_args()
    groups = {path.name: group(path) for path in args.directories}
    reference = groups[args.directories[0].name]['runs']
    if len(groups) != len(args.directories):
        parser.error('duplicate group names')
    for data in groups.values():
        runs = data['runs']
        if [r['goals'] for r in reference] != [r['goals'] for r in runs]:
            parser.error('different goal sequences')
        data['delta_vs_' + args.directories[0].name] = {
            k: [r[k] - b[k] if r['ok'] and b['ok'] else None for b, r in zip(reference, runs)]
            for k in ('seconds', 'p95_ms', 'cores', 'rtf')}
    print(json.dumps(groups, indent=2, allow_nan=False))
    return int(any(not r['ok'] for g in groups.values() for r in g['runs']))


if __name__ == '__main__':
    raise SystemExit(main())
