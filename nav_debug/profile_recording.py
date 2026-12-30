"""Summarize one or more dashboard recordings offline using only the standard library."""
import argparse
import json
import math
from collections import Counter, defaultdict
from bisect import bisect_right
from pathlib import Path
from statistics import fmean


def command_interval(current, following):
    """Only integrate consecutive samples on one continuous simulation clock."""
    if current.get('epoch') != following.get('epoch'):
        return None
    before, after = current.get('t'), following.get('t')
    if not all(isinstance(t, (int, float)) and not isinstance(t, bool) for t in (before, after)):
        return None
    dt = after - before
    return dt if 0 < dt <= .1 + 1.e-8 else None


def encounter_motion(distance, duration, *, covered):
    """Pool path length and time before dividing, even across unequal runs."""
    if not covered:
        return dict(near_vehicle_m=None, near_vehicle_s=None, near_vehicle_mps=None)
    return dict(near_vehicle_m=round(distance, 3), near_vehicle_s=round(duration, 3),
                near_vehicle_mps=round(distance / duration, 3) if duration else None)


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


def round_trip(data):
    """Use true chassis positions and the last decision at each capture time."""
    decisions = data.get('decision', [])
    truth = [row for row in data.get('truth', []) if len(row) >= 8 and row[7] is not None]
    if not decisions or len(truth) < 2:
        return {}
    if not any(r[1].get('tree') == 'rmul_2027' for r in decisions):
        return {}
    if any(b[7] < a[7] for a, b in zip(truth, truth[1:])):
        return {'error': 'nonmonotonic truth clock'}

    def latest(series, ms):
        i = bisect_right(series, ms, key=lambda r: r[0])
        return series[i-1] if i else None

    def state(ms):
        row = latest(decisions, ms)
        return row[1] if row else {}

    def active(v):
        return (v.get('game_progress') == 4 and v.get('mode') in ('control', 'recover')
                and not v.get('arrived') and not (v.get('mode') == 'recover' and v.get('rfid_supply'))
                and not (v.get('mode') == 'control' and v.get('rfid_center')))

    marks = []
    for ms, v, *_ in decisions:
        if v.get('game_progress') != 4:
            continue
        home = v.get('mode') == 'recover'
        if ((not marks and v.get('mode') == 'control')
                or (len(marks) == 1 and v.get('rfid_center') and v.get('mode') == 'control')
                or (len(marks) == 2 and home)
                or (len(marks) == 3 and home and v.get('rfid_supply'))
                or (len(marks) == 4 and v.get('mode') == 'control' and v.get('hp', 0) >= 380)
                or (len(marks) == 5 and v.get('rfid_center') and v.get('mode') == 'control')):
            marks.append(ms)
    if not marks:
        return {}
    finish = marks[5] if len(marks) == 6 else truth[-1][0]
    # Recording can end as soon as the card is read, even during a timeout.
    # Keep that endpoint for comparisons and report the later confirmation separately.
    confirmed = next((ms for ms, v, *_ in decisions
                      if ms >= finish and v.get('game_progress') == 4
                      and v.get('mode') == 'control' and v.get('rfid_center')
                      and v.get('arrived') and v.get('motion_permit')
                      and not v.get('nav_fault') and v.get('hp', 0) >= 380), None
                     ) if len(marks) == 6 else None
    segment = [r for r in truth if marks[0] <= r[0] <= finish]
    if len(segment) < 2:
        return {}
    avoidance = data.get('avoidance', [])
    cars = data.get('ulCars', [])
    causes = Counter()
    regions = Counter()
    moving = 0.
    length = 0.
    nearest = []
    near_length = near_time = 0.
    observed_s = contact_s = west_contact_s = west_backtrack = 0.
    episodes = []
    stationary = []
    missed = 0.
    returns = 0
    last_supply = True

    def close():
        duration = sum(t for t, _, _ in stationary)
        if duration >= .30 - 1.e-8:
            episodes.append(duration)
            for dt, cause, region in stationary:
                causes[cause] += dt
                regions[region] += dt
        stationary.clear()

    for a, b in zip(segment, segment[1:]):
        ms, x, y = a[:3]
        dt = b[7] - a[7]
        if dt <= 0:
            continue
        distance = math.hypot(b[1]-x, b[2]-y)
        length += distance
        # Fixed red-side RMUL 2027 diagnostic window, in map metres.
        west = x < 2.8 and y > 4.2
        v = state(ms)
        obs = latest(cars, ms)
        if (obs and obs[0] == ms and len(obs[1]) == 5 and all(len(c) >= 3 for c in obs[1])
                and {c[0] for c in obs[1]} == {1, 2, 3, 4, 5}):
            nearest.append(min(math.hypot(x-p, y-q) for _, p, q, *_ in obs[1]))
            # The recorder latches even a single 50 Hz hit onto the nearest
            # truth frame. Count an interval once even for simultaneous hits.
            if dt <= .20 + 1.e-8 and all(len(car) >= 4 and isinstance(car[3], bool) for car in obs[1]):
                observed_s += dt
                if any(car[3] for car in obs[1]):
                    contact_s += dt
                    if west:
                        west_contact_s += dt
                elif nearest[-1] <= 1.5 and active(v):
                    # Contact can push a stationary robot. Keep these frames
                    # out of the measured speed during close encounters.
                    near_length += distance
                    near_time += dt
        if v.get('mode') == 'control':
            here = bool(v.get('rfid_supply'))
            returns += int(here and not last_supply)
            last_supply = here
        elif v.get('mode') == 'recover':
            last_supply = True
        if dt > .20 + 1.e-8:
            missed += dt
            close()
            continue
        if not active(v):
            close()
            continue
        if west and v.get('active_route', v.get('route')) == 'bypass':
            # Positive y leads back to supply, negative y towards the first bend.
            west_backtrack += max(0., (b[2]-y) * (1 if v['mode'] == 'control' else -1))
        moving += dt
        if distance/dt >= .15:
            close()
            continue
        cmd = latest(avoidance, ms)
        if not v.get('localization_ready', True):
            cause = 'localization'
        elif not cmd or ms-cmd[0] > 150:
            cause = 'no_command'
        else:
            info = cmd[1]
            if info.get('reason') in ('localization', 'pose', 'scan', 'deadline', 'error', 'invalid'):
                cause = info['reason']
            elif (info.get('input') or 0.) < .15:
                cause = 'upstream'
            elif (info.get('output') or 0.) < .15:
                cause = info.get('reason', 'unknown')
            else:
                cause = 'nonzero_command'
        region = 'west' if west else ('south' if y < 3. else 'other')
        stationary.append((dt, cause, region))
    close()
    stops = Counter()
    for a, b in zip(avoidance, avoidance[1:]):
        ms, info = a[:2]
        if not marks[0] <= ms < finish or not active(state(ms)):
            continue
        if (info.get('input') or 0.) >= .05 and info.get('output') is not None and info['output'] < .05:
            dt = command_interval(info, b[1])
            if dt is not None:
                stops[info.get('reason', 'unknown')] += dt
    stamps = [(latest(truth, t) or truth[0])[7] for t in marks]
    elapsed_s = segment[-1][7] - segment[0][7]
    covered = observed_s > 0 and math.isclose(observed_s, elapsed_s, abs_tol=1.e-8)
    return dict(complete=len(marks) == 6, milestones_s=[round(t-stamps[0], 3) for t in stamps],
                arrival_confirmed=confirmed is not None, arrival_ms=confirmed,
                navigation_timeout=any(v.get('nav_fault') == 'navigation_timeout'
                                       for t, v, *_ in decisions if t >= marks[0]),
                elapsed_s=round(elapsed_s, 3), travel_s=round(moving, 3),
                path_m=round(length, 3), stop_count=len(episodes), stopped_s=round(sum(episodes), 3),
                longest_stop_s=round(max(episodes, default=0.), 3),
                stopped_by_state_s={k: round(v, 3) for k, v in causes.items()},
                stopped_by_region_s={k: round(v, 3) for k, v in regions.items()},
                command_stop_s=round(sum(stops.values()), 3),
                command_by_reason_s={k: round(v, 3) for k, v in stops.items()},
                exit_reentries=returns, missing_s=round(missed, 3),
                nearest_center_m=round(min(nearest), 3) if nearest else None,
                contact_frame_s=round(contact_s, 3) if observed_s else None,
                west_contact_frame_s=round(west_contact_s, 3) if observed_s else None,
                west_backtrack_m=round(west_backtrack, 3),
                contact_observed_s=round(observed_s, 3), contact_covered=covered,
                matched_truth=len(nearest), truth_intervals=len(segment)-1,
                **encounter_motion(near_length, near_time, covered=covered),
                contacts=sum(marks[0] <= r[0] <= finish and r[1] == '动态车接触'
                             for r in data.get('events', [])))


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
    for key, fields in [('avoidance', ['elapsed_ms', 'decision_ms', 'rollout_ms', 'predict_ms',
                                      'sweep_ms', 'preference_ms', 'parking_ms', 'static_ms',
                                      'nearby', 'blind', 'rollouts', 'prediction_points']),
                        ('mpc', ['total_control_time_ms', 'mpc_solve_time_pass1_ms', 'mpc_solve_time_pass2_ms',
                                 'qp_iterations', 'max_constraint_violation', 'missed_deadline_count']),
                        ('planner', ['planning_time_ms', 'costmap_snapshot_ms', 'esdf_build_ms',
                                     'frontend_time_ms', 'pre_time_ms', 'finely_time_ms', 'validation_time_ms'])]:
        result[key] = {field: distribution(row[1].get(field) for row in frames(key)) for field in fields}
    result['planner']['esdf_reused'] = Counter(str(row[1].get('esdf_reused')).lower() for row in frames('planner'))
    avoidance = frames('avoidance')
    # A scan may be reused by several commands. Only count it once per epoch.
    seen = {(a.get('epoch'), a['scan_t']): a for _, a, *_ in avoidance if 'scan_t' in a}
    result['avoidance']['scans'] = {
        key: distribution(a.get(key) for a in seen.values())
        for key in ('scan_points', 'detections', 'tracking_ms', 'detection_ms')}
    floor = [a for a in seen.values() if 'floor_matched' in a]
    result['avoidance']['floor'] = dict(
        reported=len(floor), matched=sum(bool(a['floor_matched']) for a in floor),
        corrected=sum(a.get('floor_support', 0) > 0 for a in floor),
        removed_points=sum(a.get('floor_removed', 0) for a in floor),
        recovered_points=sum(a.get('floor_recovered', 0) for a in floor))
    result['round_trip'] = round_trip(data)
    result['avoidance']['reasons'] = Counter(row[1].get('reason', 'unknown') for row in avoidance)

    def next_interval(i, item):
        if i + 1 == len(avoidance):
            return None
        dt = command_interval(item, avoidance[i+1][1])
        return round(dt, 6) if dt is not None else None

    result['avoidance']['slow_or_deadline'] = [
        dict(ms=t, reason=item.get('reason'), elapsed_ms=item.get('elapsed_ms'),
             next_command_s=next_interval(i, item),
             input=item.get('input'), output=item.get('output'),
             details={key: value for key, value in item.items()
                      if key.endswith('_ms') or key in ('target', 'tracks', 'nearby', 'blind', 'scan_points',
                                                       'rollouts', 'prediction_points', 'map_cells',
                                                       'trajectory_points', 'selected_gap', 'brake_gap')})
        for i, (t, item, *_) in enumerate(avoidance)
        if item.get('reason') == 'deadline' or (item.get('elapsed_ms') or 0) > 20
    ]
    result['localization'] = Counter(row[1] for row in frames('loc'))
    result['passage_phases'] = Counter(row[1].get('phase') for row in frames('passage'))
    result['contact_events_ms'] = [row[0] for row in frames('events') if row[1] == '动态车接触']
    return result


def summarize_trips(recordings):
    """Pool raw samples for timing and count each recording once for mission metrics."""
    runs, clocks = [], set()
    reasons, causes, commands, regions = Counter(), Counter(), Counter(), Counter()
    timing, decisions, cpu, rate = [], [], [], []
    launch = None
    for name, data in recordings:
        config = data.get('launch', {})
        if (config.get('world') != 'rmul_2027' or config.get('mode') != 'sim'
                or config.get('ul_route') not in ('bypass', 'passage')):
            raise ValueError(f'{name} 不是 RMUL 2027 仿真往返录制')
        if launch is not None and config != launch:
            raise ValueError(f'{name} 启动配置不同，请分组统计')
        launch = config
        stamp = data.get('started_at')
        if (isinstance(stamp, bool) or not isinstance(stamp, (float, int))
                or not math.isfinite(stamp) or stamp in clocks):
            raise ValueError(f'{name} 缺少起录时间或重复录制')
        clocks.add(stamp)
        try:
            trip = round_trip(data)
        except (KeyError, TypeError, AttributeError, IndexError, ValueError) as exc:
            raise ValueError(f'{name} 往返记录格式错误。{exc}') from exc
        if 'elapsed_s' not in trip:
            raise ValueError(f'{name} 缺少有效往返片段或真值时钟异常')
        runs.append(dict(file=name, truncated=bool(data.get('truncated')), **trip))
        causes.update(trip['stopped_by_state_s'])
        regions.update(trip['stopped_by_region_s'])
        commands.update(trip['command_by_reason_s'])
        for ms, info, *_ in data.get('avoidance', []):
            if ms > 0:
                reasons[info.get('reason', 'unknown')] += 1
                timing.append(info.get('elapsed_ms'))
                decisions.append(info.get('decision_ms'))
        for sample in data.get('resources', []):
            if len(sample) > 1 and sample[0] > 0:
                cpu.append(sample[1])
                if len(sample) > 6:
                    rate.append(sample[6])

    if not runs:
        raise ValueError('至少需要一场录制')

    def totals(values):
        return {key: round(value, 3) for key, value in values.items()}

    summed = ('complete', 'arrival_confirmed', 'navigation_timeout', 'truncated', 'elapsed_s',
              'travel_s', 'path_m', 'stop_count', 'stopped_s', 'command_stop_s', 'exit_reentries',
              'missing_s', 'west_backtrack_m', 'contact_observed_s', 'truth_intervals', 'matched_truth')
    total = totals({key: sum(run[key] for run in runs) for key in summed})
    # Do not turn absent or incomplete vehicle telemetry into a zero-contact run.
    covered = [r for r in runs if r['contact_covered']]
    total['contact_runs'] = len(covered)
    full_coverage = len(covered) == len(runs)
    for key in ('contacts', 'contact_frame_s', 'west_contact_frame_s'):
        total[key] = round(sum(r[key] for r in covered), 3) if full_coverage else None
    total['nearest_center_m'] = min(r['nearest_center_m'] for r in runs) if full_coverage else None
    total.update(encounter_motion(sum(r['near_vehicle_m'] for r in covered),
                                  sum(r['near_vehicle_s'] for r in covered), covered=full_coverage))
    total['longest_stop_s'] = max(r['longest_stop_s'] for r in runs)
    total['stopped_by_state_s'] = totals(causes)
    total['stopped_by_region_s'] = totals(regions)
    total['command_by_reason_s'] = totals(commands)
    return dict(launch=launch, count=len(runs), totals=total, runs=runs,
                avoidance=dict(reasons=reasons, elapsed_ms=distribution(timing),
                               decision_ms=distribution(decisions)),
                host=dict(cpu_percent=distribution(cpu), simulation_rate=distribution(rate)))


def read_recordings(paths):
    for path in paths:
        try:
            with path.open(encoding='utf-8') as stream:
                data = json.load(stream)
        except ValueError as exc:
            raise ValueError(f'{path} 无法解析 JSON。{exc}') from exc
        if not isinstance(data, dict) or data.get('kind') != 'srm27_nav_debug_recording':
            raise ValueError(f'{path} 不是调试台 JSON 录制')
        yield str(path), data
        del data


def main():
    parser = argparse.ArgumentParser(description='离线统计调试台 JSON 录制，排除零时刻的快照')
    parser.add_argument('files', type=Path, nargs='+')
    parser.add_argument('--summary', action='store_true', help='汇总启动配置相同的 RMUL 2027 往返录制')
    args = parser.parse_args()
    try:
        recordings = read_recordings(args.files)
        if args.summary:
            print(json.dumps(summarize_trips(recordings), ensure_ascii=False, indent=2))
        else:
            for name, data in recordings:
                try:
                    print(json.dumps(profile(data), ensure_ascii=False, indent=2))
                except (KeyError, TypeError, AttributeError, IndexError, ValueError) as exc:
                    raise ValueError(f'{name} 录制格式错误。{exc}') from exc
    except (OSError, ValueError, KeyError, TypeError, AttributeError, IndexError) as exc:
        parser.error(f'录制读取失败。{exc}')


if __name__ == '__main__':
    main()
