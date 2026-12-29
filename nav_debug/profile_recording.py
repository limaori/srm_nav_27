"""Summarize one or more dashboard recordings offline using only the standard library."""
import argparse
import json
import math
from collections import Counter, defaultdict
from pathlib import Path
from statistics import fmean


def distribution(values):
    numbers = []
    for value in values:
        if isinstance(value, bool):
            continue
        try:
            value = float(value)
        except (TypeError, ValueError):
            continue
        if math.isfinite(value):
            numbers.append(value)
    if not numbers:
        return {'n': 0}
    numbers.sort()

    def percentile(p):
        pos = (len(numbers) - 1) * p
        base = int(pos)
        return numbers[base] + (pos - base) * (numbers[math.ceil(pos)] - numbers[base])

    return dict(n=len(numbers), mean=round(fmean(numbers), 3), p50=round(percentile(.50), 3),
                p95=round(percentile(.95), 3), p99=round(percentile(.99), 3),
                maximum=round(numbers[-1], 3))


def profile(data):
    # A recording can copy the last sample from before it started to t = 0.
    def frames(key):
        return [row for row in data.get(key, []) if row[0] > 0]

    host = frames('resources')
    samples = frames('processes')
    result = dict(title=data.get('title'), duration_ms=data.get('end'),
                  truncated=data.get('truncated'), launch=data.get('launch', {}))
    result['host'] = {
        name: distribution(row[index] for row in host if index < len(row))
        for index, name in [(1, 'cpu_percent'), (3, 'used_GiB'), (5, 'temperature_C'), (6, 'simulation_rate')]
    }
    result['sample_cost_ms'] = distribution(row[3] for row in samples)
    result['interval_ms'] = distribution(row[2] for row in samples)
    processes = defaultdict(list)
    for _, rows, *_ in samples:
        for pid, start, name, *values in rows:
            processes[pid, start, name].append(values)
    totals = []
    for (pid, start, name), rows in processes.items():
        totals.append(dict(name=name, pid=pid, start_ticks=start,
                           cpu_percent_one_core=distribution(row[0] for row in rows),
                           peak_rss_MiB=max(row[1] for row in rows), peak_threads=max(row[2] for row in rows)))
    result['processes'] = sorted(totals, key=lambda p: -p['cpu_percent_one_core'].get('mean', -1))
    for key, fields in [('avoidance', ['elapsed_ms']),
                        ('mpc', ['total_control_time_ms', 'mpc_solve_time_pass1_ms', 'mpc_solve_time_pass2_ms']),
                        ('planner', ['planning_time_ms', 'costmap_snapshot_ms', 'esdf_build_ms',
                                     'frontend_time_ms', 'pre_time_ms', 'finely_time_ms', 'validation_time_ms'])]:
        result[key] = {field: distribution(row[1].get(field) for row in frames(key)) for field in fields}
    result['planner']['esdf_reused'] = Counter(str(row[1].get('esdf_reused')).lower() for row in frames('planner'))
    avoidance = frames('avoidance')
    result['avoidance']['reasons'] = Counter(row[1].get('reason', 'unknown') for row in avoidance)
    result['avoidance']['slow_or_deadline'] = [
        dict(ms=t, reason=item.get('reason'), elapsed_ms=item.get('elapsed_ms'),
             input=item.get('input'), output=item.get('output'))
        for t, item, *_ in avoidance if item.get('reason') == 'deadline' or (item.get('elapsed_ms') or 0) > 20
    ]
    result['localization'] = Counter(row[1] for row in frames('loc'))
    result['passage_phases'] = Counter(row[1].get('phase') for row in frames('passage'))
    result['contact_events_ms'] = [row[0] for row in frames('events') if row[1] == '动态车接触']
    return result


def main():
    parser = argparse.ArgumentParser(description='离线统计调试台 JSON 录制，排除零时刻的快照')
    parser.add_argument('files', type=Path, nargs='+')
    args = parser.parse_args()
    for path in args.files:
        try:
            with path.open(encoding='utf-8') as stream:
                data = json.load(stream)
            if data.get('kind') != 'srm27_nav_debug_recording':
                parser.error(f'{path} 不是调试台 JSON 录制')
            print(json.dumps(profile(data), ensure_ascii=False, indent=2))
        except (OSError, ValueError, KeyError, TypeError, AttributeError, IndexError) as exc:
            parser.error(f'{path} 读取失败。{exc}')


if __name__ == '__main__':
    main()
