#!/usr/bin/env python3
"""Offline encounter scoring. Only this evaluator reads the physics contact logs."""
import argparse
from collections import defaultdict
import json
import math
from pathlib import Path

import numpy as np
from scipy.optimize import linear_sum_assignment
import yaml

from rmul_recovery_report import aligned, trusted_projection


def positions(table, times):
    return np.stack([np.interp(times, table[:, 0], table[:, k]) for k in (1, 2)], axis=-1)


def observations(rows, vehicles, start, end):
    """One-to-one match of measured (never extrapolated) points in the map frame."""
    tf = np.asarray(sorted(rows['tf']))
    matches = [[] for _ in vehicles]
    total = good = 0
    seen = set()
    for received, obs in rows['tracks']:
        stamp = obs['t']
        if not start - .6 <= stamp <= end or stamp in seen or obs['frame'] != 'odom':
            continue
        seen.add(stamp)
        xy = np.asarray(obs['xy'])
        if not len(xy):
            continue
        if start <= stamp:
            total += len(xy)
        idx = np.abs(tf[:, 0] - stamp).argmin()
        t, x, y, yaw = tf[idx]
        if abs(t - stamp) > .15 or not -.05 <= received - stamp <= .25:
            continue
        c, s = np.cos(yaw), np.sin(yaw)
        centres = xy @ np.array([[c, s], [-s, c]]) + [x, y]
        truth = np.array([positions(v, stamp) for v in vehicles])
        dist = np.linalg.norm(centres[:, None, :] - truth, axis=-1)
        dist[dist > .40] = 1.e3
        for i, j in zip(*linear_sum_assignment(dist)):
            if dist[i, j] <= .40:
                matches[j].append((stamp, received))
                good += int(stamp >= start)
    return matches, good, total


def field_audit(rows, vehicles, start, end):
    """Match only visible velocity sources. Do not score predicted positions as detections."""
    tf = np.asarray(sorted(rows['tf']))
    seen = set()
    errors = []
    total = predicted = 0
    for received, obs in rows['tracks']:
        stamp = obs['t']
        if not start <= stamp <= end or stamp in seen or obs['frame'] != 'odom':
            continue
        seen.add(stamp)
        sources = [tr for tr in obs['tracks'] if tr.get('moving')]
        measured = [tr for tr in sources if tr['age'] == 0.]
        total += len(measured)
        predicted += len(sources) - len(measured)
        if not measured:
            continue
        t, x, y, yaw = tf[np.abs(tf[:, 0] - stamp).argmin()]
        if abs(t - stamp) > .15 or not -.05 <= received - stamp <= .25:
            continue
        c, s = np.cos(yaw), np.sin(yaw)
        rotation = np.array([[c, s], [-s, c]])
        centres = np.array([tr['p'] for tr in measured]) @ rotation + [x, y]
        samples = np.array([positions(v, [stamp-.05, stamp, stamp+.05]) for v in vehicles])
        dist = np.linalg.norm(centres[:, None, :] - samples[:, 1, :], axis=-1)
        dist[dist > .4] = 1.e3
        for i, j in zip(*linear_sum_assignment(dist)):
            if dist[i, j] <= .4:
                velocity = (samples[j, 2] - samples[j, 0]) / .1
                errors.append(np.linalg.norm(measured[i]['v'] @ rotation - velocity))
    result = dict(visible_sources=total, matched_sources=len(errors), predicted_sources=predicted)
    if errors:
        result.update(velocity_error_median_mps=round(float(np.median(errors)), 3),
                      velocity_error_p95_mps=round(float(np.percentile(errors, 95)), 3))
    return result


def encounters(ego, vehicle, matches, results):
    """Merge brief exits. Include every contact even if poses are misaligned."""
    times = ego[:, 0]
    distances = np.linalg.norm(positions(vehicle, times) - ego[:, 1:3], axis=1)
    hits = vehicle[(vehicle[:, 4] > 0) & (vehicle[:, 0] >= times[0]) &
                   (vehicle[:, 0] <= times[-1] + .02), 0]
    close = distances <= 1.50
    close[np.minimum(len(times)-1, np.searchsorted(times, hits))] = True
    indices = np.where(close)[0]
    if not len(indices):
        return
    for group in np.split(indices, np.where(np.diff(times[indices]) > .70)[0] + 1):
        enter, leave = times[group[[0, -1]]]
        k = group[distances[group].argmin()]
        contact = bool(np.any((hits >= enter - .05) & (hits <= leave + .05)))
        count = sum(t >= enter - .60 and recv <= times[k] and t <= times[k]
                    for t, recv in matches)
        success = next((r[1] == 4 for r in results if r[0] >= times[k]), False)
        yield dict(start=round(enter, 2), closest=round(times[k], 2),
                   minimum_m=round(distances[k], 3), contact=contact, observations=int(count),
                   arrived=success, passed=bool(count >= 2 and success and
                                              not contact and distances[k] >= .65))


def localization_audit(rows, start, end):
    """Audit the circuit, including errors while the backend still reports a trusted pose."""
    if not rows.get('odom'):  # Older circuit recordings did not include odometry.
        return None
    try:
        poses = aligned(rows)
    except ValueError:
        return {'samples': 0}
    poses = poses[(poses[:, 0] >= start) & (poses[:, 0] <= end)]
    # Match the projection stamp, never the diagnostic's (delayed) receipt time.
    states = {round(s[6], 6): s for s in rows['state'] if len(s) >= 7 and s[6] > 0.}
    status = [states.get(round(t, 6)) for t in poses[:, 0]]
    # OBS_DEGRADED still supplies a trusted pose. Keep its samples in the
    # navigation audit, but separate them from continuous NORMAL tracking.
    trusted = np.array([s is not None and s[4:6] == ['true', 'false'] for s in status], dtype=bool)
    normal = np.array([s is not None and trusted_projection(s) for s in status], dtype=bool)

    def summary(samples):
        if not len(samples):
            return {'samples': 0}
        p95, peak = np.percentile(samples[:, 1:3], [95, 100], axis=0).round(4).tolist()
        return dict(samples=len(samples), p95_m=p95[0], max_m=peak[0],
                    p95_deg=p95[1], max_deg=peak[1],
                    over_15cm=int(np.sum(samples[:, 1] > .15)))

    audit = summary(poses)
    audit['trusted'] = summary(poses[trusted])
    audit['normal'] = summary(poses[normal])
    audit['missing_state'] = status.count(None)
    bad = np.flatnonzero(poses[:, 1] > .15)
    if len(bad):
        i = bad[0]
        audit['first_over_15cm'] = dict(
            elapsed_s=round(float(poses[i, 0]-start), 3),
            status=status[i][1] if status[i] is not None else None, trusted=bool(trusted[i]))
    return audit


def scene_description(world):
    if world not in ('rmul_2027', 'rmuc_2027'):
        raise ValueError(f'Unknown circuit world {world}')
    scene = Path(__file__).resolve().parents[2] / 'maps' / world / 'simulation/sim.yaml'
    return yaml.safe_load(scene.read_text())


def rmul_forbidden_zones():
    """Snapshot the same red-team no-go areas that are painted on the launch map."""
    root = Path(__file__).resolve().parents[2] / 'maps/rmul_2027'
    path = root / 'simulation/semantic_map.yaml'
    if not path.exists():
        path = root / 'semantic_map.yaml'
    zones = yaml.safe_load(path.read_text())['zones']
    polygons = {z['code'].lower(): z['polygon'] for z in zones
                if z['code'].lower() == 'enemy_supply_zone'
                or z.get('type', '').strip().lower() == 'forbidden'}
    if 'enemy_supply_zone' not in polygons:
        raise ValueError('RMUL red circuit needs the enemy supply zone')
    return polygons


def forbidden_samples(xy, polygons):
    """Count centre positions inside or on any forbidden polygon, in map metres."""
    x, y = np.asarray(xy).T
    blocked = np.zeros(len(x), dtype=bool)
    for polygon in polygons.values():
        inside = np.zeros_like(blocked)
        for a, b in zip(polygon, polygon[1:] + polygon[:1]):
            dx, dy = b[0] - a[0], b[1] - a[1]
            # Include the boundary, even on horizontal edges.
            cross = (x - a[0]) * dy - (y - a[1]) * dx
            dot = (x - a[0]) * (x - b[0]) + (y - a[1]) * (y - b[1])
            blocked |= (abs(cross) < 1.e-9) & (dot <= 0.)
            if dy:
                inside ^= ((a[1] > y) != (b[1] > y)) & (x < a[0] + (y - a[1]) * dx / dy)
        blocked |= inside
    return int(blocked.sum())


def rmuc_traversals(ego, lanes):
    """Report chronological crossings and directions from the physical track."""
    traversals = []
    for index, lane in enumerate(lanes):
        a = np.array(lane[:2])
        axis = np.array(lane[2:4]) - a
        axis /= np.linalg.norm(axis)
        along = (ego[:, 1:3] - a) @ axis
        across = (ego[:, 1:3] - a) @ [-axis[1], axis[0]]
        lo, hi, beam_lo, beam_hi = lane[5:9]
        ids = np.flatnonzero((np.abs(across) < .27) & (along > lo - .65) & (along < hi + .65))
        # A short ramp portal needs the full chassis to clear the beam too.
        low, high = min(lo + .18, beam_lo - .30), max(hi - .18, beam_hi + .30)
        for group in np.split(ids, np.flatnonzero(np.diff(ids) > 1) + 1):
            # Entering only part of a lane and backing out does not count.
            # A full out-and-back within the strip counts both directions.
            ends = group[(along[group] <= low) | (along[group] >= high)]
            side = along[ends] >= high
            for k in np.flatnonzero(side[1:] != side[:-1]) + 1:
                traversals.append((ego[ends[k], 0], f'lane{index}', 1 if side[k] else -1))
    return [(name, direction) for _, name, direction in sorted(traversals)]


def passage_timing(rows):
    """Check each turn authorization, including retries after a blocked sweep."""
    requests, feedback = defaultdict(list), defaultdict(list)
    for row in rows.get('request', []):
        if row[2] and row[3]:
            requests[row[1]].append(row)
    for row in rows.get('feedback', []):
        feedback[row[1]].append(row)
    # The executor publishes request and phase using the same ROS stamp.
    entries = {r[0]: r[2:4] for r in rows['passage'] if r[1] == 3}
    events = []
    for ident, commands in requests.items():
        replies = feedback[ident]
        fold = next((r[0] for r in replies if r[3]), None)
        starts = []
        holding_since = None
        for stamp, _, _, _, _, aligning in commands:
            if not aligning and holding_since is None:
                holding_since = stamp
            elif aligning and holding_since is not None:
                starts.append((holding_since, stamp))
                holding_since = None
        align = starts[0][1] if starts else None
        turn = next((r[0] for r in replies if abs(r[5]) > 1.e-6), None)
        ready = next((r[0] for r in replies if all(r[2:5])), None)
        entry_command = next((r for r in commands if r[0] in entries), None)
        entry = entry_command[0] if entry_command else None
        # Gazebo feedback is stamped at the physics step. The controller's /clock
        # may lag by up to the same 50 ms allowed by its feedback freshness check.
        early = any((r[2] or r[4] or abs(r[5]) > 1.e-6) and
                    (fold is None or r[0] <= fold or align is None or r[0] < align)
                    for r in replies)
        confirmations = [t for t, _, aligned, lowered, done, wz in replies
                         if lowered and not aligned and not done and abs(wz) <= 1.e-6]
        fold_confirmed = all(any(max(hold, start - .18) <= t <= start + .05
                                 for t in confirmations) for hold, start in starts)
        entry_confirmed = True
        if entry is not None:
            # A blocked sweep can withdraw and reissue ALIGN under the same ID.
            # A READY from before that withdrawal cannot authorize this entry.
            last_start = max((start for _, start in starts if start <= entry), default=None)
            entry_confirmed = entry_command[5] and last_start is not None and any(
                max(last_start, entry - .18) <= r[0] <= entry + .05 and all(r[2:5])
                for r in replies)
        ordered = not early and not commands[0][5] and fold_confirmed and entry_confirmed
        lane, direction = entries.get(entry, (None, None))
        events.append(dict(request_id=ident, lane=lane, direction=direction, fold_s=fold,
                           turn_authorizations=len(starts),
                           align_s=align, turn_s=turn, ready_s=ready, entry_s=entry, ordered=ordered))
    return events


def goal_audit(ego, plans, goals, results):
    """Score the requested map point even when the last plan ends at a snapped cell."""
    actual = positions(ego, [r[0] for r in results])
    errors = np.linalg.norm(actual - np.asarray([g[1:3] for g in goals]), axis=1)
    rows = []
    for i, (goal, result, xy, error) in enumerate(zip(goals, results, actual, errors), 1):
        start, x, y = goal[:3]
        end, status = result[:2]
        # A newer empty path or a different frame invalidates the older endpoint.
        plan = max((p for p in plans if start <= p[0] <= end), key=lambda p: p[0], default=None)
        endpoint = None
        if plan and plan[1] == 'map' and plan[2]:
            point = plan[2][-1]
            if len(point) == 2 and all(math.isfinite(v) for v in point):
                endpoint = point
        rows.append(dict(index=i, result_s=end, status=status, requested_xy=[x, y],
                         actual_xy=xy.round(4).tolist(), error_m=round(float(error), 4),
                         plan_end_xy=endpoint,
                         plan_offset_m=round(math.dist(endpoint, (x, y)), 4) if endpoint else None,
                         distance_to_plan_end_m=round(math.dist(endpoint, xy), 4) if endpoint else None,
                         arrived=bool(status == 4 and error <= .45)))
    return rows, round(float(errors.max()), 3)


def path_audit(plans, goals, results):
    """Compare each new two-metre prefix with the preceding path of the same action."""
    changes = []
    valid = 0
    previous = None
    for stamp, frame, points in plans:
        goal = next((i for i, (g, r) in enumerate(zip(goals, results))
                     if g[0] <= stamp <= r[0]), None)
        path = np.asarray(points, dtype=float)
        if (goal is None or frame not in ('map', 'odom') or path.ndim != 2
                or path.shape[1] != 2 or len(path) < 2 or not np.isfinite(path).all()):
            previous = None
            continue
        valid += 1
        if previous is not None and previous[:2] == (goal, frame) and stamp > previous[2]:
            # Omitting the old prefix prevents normal progress along a
            # trimmed path from being counted as a large route change.
            old = previous[3]
            lengths = np.r_[0., np.linalg.norm(np.diff(path, axis=0), axis=1).cumsum()]
            end = min(2., lengths[-1])
            s = np.linspace(0., end, int(math.ceil(end / .05))+1)
            samples = np.column_stack([np.interp(s, lengths, a) for a in path.T])
            segment = np.diff(old, axis=0)
            offset = samples[:, None, :] - old[:-1]
            squared = np.einsum('ij,ij->i', segment, segment)
            u = np.clip(np.einsum('cni,ni->cn', offset, segment) /
                        np.maximum(squared, 1.e-12), 0., 1.)
            distance = np.linalg.norm(offset - u[:, :, None]*segment, axis=2)
            changes.append(float(distance.min(axis=1).max()))
        previous = (goal, frame, stamp, path)
    return dict(messages=valid, pairs=len(changes),
                p95_shift_m=round(float(np.percentile(changes, 95)), 3) if changes else None,
                shifts_over_40cm=sum(d > .40 for d in changes) if changes else None)


def motion_audit(rows, ego, world='rmul_2027', *, lanes=None):
    """Check speed preservation and actual pitch independently of encounter scoring."""
    audit = {'peak_speed_mps': round(float(ego[:, 4].max()), 3)}
    if rows.get('plan'):
        audit['plan'] = path_audit(rows['plan'], rows['goal'], rows['result'])
    if rows.get('avoidance'):
        frames = [row[1] for row in rows['avoidance']]
        audit['avoidance'] = dict(
            frames=len(frames), modes=sorted({frame['mode'] for frame in frames}),
            reasons={reason: sum(f['reason'] == reason for f in frames)
                     for reason in sorted({f['reason'] for f in frames})},
            p95_ms=round(float(np.percentile([f['elapsed_ms'] for f in frames], 95)), 3))
    if rows.get('request'):
        audit['passage_timing'] = passage_timing(rows)
    if ego.shape[1] > 5:
        audit['peak_world_yaw_rad_s'] = round(float(np.max(abs(ego[:, 5]))), 3)
    raw, safe = (np.asarray(rows[k]) for k in ('raw', 'safe'))
    if len(safe):
        audit['peak_command_mps'] = round(float(np.linalg.norm(safe[:, 1:3], axis=1).max()), 3)
    # Twist has no header. Only compare complete, ordered streams with
    # close receipt times. Never shift pairs to hide dropped messages.
    if len(raw) and len(raw) == len(safe) and np.max(abs(raw[:, 0] - safe[:, 0])) <= .045:
        before, after = (np.linalg.norm(a[:, 1:3], axis=1) for a in (raw, safe))
        changed = np.linalg.norm(raw[:, 1:3] - safe[:, 1:3], axis=1) > .01
        moving = after > 1e-6
        # Include right-angle sidesteps despite floating-point sin/cos noise.
        dot = (raw[:, 1:3] * safe[:, 1:3]).sum(axis=1)
        reverse = moving & (before > 1e-6) & (dot <= 1e-8 * before * after)
        active = before >= .05
        if active.any():
            audit.update(forward_mps=round(float(np.mean(dot[active] / before[active])), 3),
                         turns_over_45=int(np.sum(active & (after >= .05) &
                                                  (dot < before * after / math.sqrt(2.) - 1.e-8))))
        audit.update(command_pairs=len(raw),
                     steering_commands=int(np.sum(changed & moving)),
                     moving_commands=int(moving.sum()),
                     reverse_commands=int(reverse.sum()),
                     speed_changes=int(np.sum(moving & (abs(before - after) > 1e-6))),
                     zeroed_commands=int(np.sum(~moving & (before > 1e-6))))
    if not rows['pitch'] or not rows['passage']:
        return audit
    mouths = []
    if lanes is None:
        lanes = scene_description(world)['passage_model']
    for lane in lanes:
        origin = np.array(lane[:2])
        axis = np.array(lane[2:4]) - origin
        mouths.extend(origin + axis / np.linalg.norm(axis) * s for s in lane[5:7])
    pitch = np.array(sorted(rows['pitch']))
    pitch = pitch[(pitch[:, 0] >= ego[0, 0]) & (pitch[:, 0] <= ego[-1, 0])]
    if not len(pitch):
        return audit
    # Gazebo bakes the normal pose into the joint origin. A movement of
    # 0.025 rad is well above the pitch servo's idle noise.
    down = np.max(abs(pitch[:, 1:3]), axis=1) > .025
    starts = pitch[down & ~np.r_[False, down[:-1]], 0]
    xy = positions(ego, starts)
    gaps = np.linalg.norm(xy[:, None, :] - mouths, axis=-1).min(axis=1)
    audit['pitch_start_to_mouth_m'] = gaps.round(3).tolist()
    # Keep ALL physical excursions above the fixed threshold, including
    # impact vibrations. Independently verify the lower-gimbal request.
    requests = np.array([r[0] for r in rows['passage'] if r[4]])
    ends = pitch[down & ~np.r_[down[1:], False], 0]
    audit['pitch_episodes'] = [
        dict(start_s=round(float(t), 3), duration_s=round(float(end-t), 3),
             distance_m=round(float(gap), 3),
             peak_rad=round(float(np.max(abs(pitch[(pitch[:, 0] >= t) &
                                                   (pitch[:, 0] <= end), 1:3]))), 4),
             requested=bool(np.any((requests >= t-.25) & (requests <= t+.05))))
        for t, end, gap in zip(starts, ends, gaps)]
    audit['passage_requests'] = sum(1 for r in rows['passage'] if r[4])
    return audit


def mobility_audit(ego, vehicles, goals, results, spawn):
    """Time-weighted physical motion over a circuit, including failed actions."""
    start, end = goals[0][0], results[-1][0]
    # Split at exact action boundaries. Midpoints avoid crediting inter-goal
    # dwell to an adjacent action or counting two nearby vehicles twice.
    actions = np.asarray(goals)
    finishes = np.asarray(results)
    edges = np.unique(np.r_[ego[:, 0], actions[:, 0], finishes[:, 0]])
    edges = edges[(edges >= start) & (edges <= end)]
    dt = np.diff(edges)
    t = edges[:-1] + dt / 2
    index = np.searchsorted(actions[:, 0], t, side='right') - 1
    active = t < finishes[index, 0]
    xy = positions(ego, t)
    speed = np.interp(t, ego[:, 0], ego[:, 4])
    distance = np.linalg.norm(np.diff(positions(ego, edges), axis=0), axis=1)
    close = np.zeros(len(t), dtype=bool)
    for car in vehicles:
        close |= np.linalg.norm(positions(car, t) - xy, axis=1) <= 1.50
    # Keep docking and tunnel alignment in the end-to-end score. Report
    # stalls outside the arrival window separately to explain slow runs.
    enroute = active & (np.linalg.norm(xy - actions[index, 1:3], axis=1) > .45)
    planned = np.linalg.norm(np.diff(actions[:, 1:3], axis=0,
                                     prepend=[spawn]), axis=1)
    completed = planned[finishes[:, 1] == 4].sum()

    def stats(mask):
        slow = mask & (speed < .30)
        changes = np.flatnonzero(np.diff(np.r_[False, slow, False]))
        stalls = edges[changes[1::2]] - edges[changes[::2]]
        return dict(seconds=round(float(dt[mask].sum()), 4),
                    travel_m=round(float(distance[mask].sum()), 4),
                    fast_s=round(float(dt[mask & (speed >= 2.)].sum()), 4),
                    sprint_s=round(float(dt[mask & (speed >= 2.5)].sum()), 4),
                    slow_s=round(float(dt[slow].sum()), 4),
                    longest_slow_s=round(float(stalls.max(initial=0.)), 4))

    return dict(planned_m=round(float(planned.sum()), 4),
                completed_m=round(float(completed), 4),
                progress_mps=round(float(completed / (end - start)), 4),
                circuit=stats(np.ones(len(t), dtype=bool)), active=stats(active),
                enroute=stats(enroute), nearby=stats(close & enroute),
                legs=[dict(leg=i + 1, start=round(float(goal[0]), 3),
                           planned_m=round(float(planned[i]), 4),
                           arrived=bool(finishes[i, 1] == 4), **stats(active & (index == i)))
                      for i, goal in enumerate(goals)])


def mobility_summary(reports):
    """Pool durations and distances instead of averaging per-run percentages."""
    runs = [r['mobility'] for r in reports]
    legs = [leg for r in runs for leg in r['legs']]
    total_time = sum(r['circuit']['seconds'] for r in runs)
    completed = sum(r['completed_m'] for r in runs)
    travel = sum(r['circuit']['travel_m'] for r in runs)
    # An early cancellation must never count as a fast circuit.
    finished = [r['mobility']['circuit']['seconds'] for r in reports if r.get(
        'complete', r.get('arrived') == 9 and set(r.get('tunnels', ())) == {'north', 'south'})]
    summary = dict(runs=len(runs), complete_runs=len(finished),
                   mean_complete_s=round(sum(finished) / len(finished), 2) if finished else None,
                   progress_mps=round(completed / total_time, 3),
                   detour_ratio=round(travel / completed, 3) if completed else None,
                   longest_leg_s=max(leg['seconds'] for leg in legs),
                   leg_p95_s=round(float(np.percentile([leg['seconds'] for leg in legs], 95)), 2))
    paired = [r['motion'] for r in reports if 'moving_commands' in r.get('motion', {})]
    moving = sum(m['moving_commands'] for m in paired)
    if moving:
        summary.update(paired_runs=len(paired), reverse_pct=round(
            100 * sum(m['reverse_commands'] for m in paired) / moving, 2))
    for key in ('circuit', 'active', 'enroute', 'nearby'):
        windows = [r[key] for r in runs]
        duration = sum(w['seconds'] for w in windows)
        stats = dict(seconds=round(duration, 2), slow_s=round(sum(w['slow_s'] for w in windows), 2),
                     longest_slow_s=max(w['longest_slow_s'] for w in windows))
        if duration:
            stats.update(mean_mps=round(sum(w['travel_m'] for w in windows) / duration, 3),
                         fast_pct=round(100 * sum(w['fast_s'] for w in windows) / duration, 2),
                         sprint_pct=round(100 * sum(w['sprint_s'] for w in windows) / duration, 2))
        summary[key] = stats
    return summary


def evaluate(directory):
    config_path, route_path = directory / 'config.json', directory / 'route.json'
    config = json.loads(config_path.read_text()) if config_path.exists() else {}
    route = json.loads(route_path.read_text()) if route_path.exists() else {}
    world = config.get('world', 'rmul_2027')
    scene = scene_description(world)
    # Use one geometry for pitch and crossings even after a map recalibration.
    lanes = route.get('passage_model', scene['passage_model'])
    spawn = [scene['robot'][k] for k in ('x', 'y')]
    rows = defaultdict(list)
    with (directory / 'obs.jsonl').open() as stream:
        for line in stream:
            key, *values = json.loads(line)
            if key in ('goal', 'result', 'gt', 'tf', 'odom', 'state', 'tracks',
                       'raw', 'safe', 'pitch', 'passage', 'request', 'feedback', 'avoidance', 'plan'):
                rows[key].append(values)
    goals, results = rows['goal'], rows['result']
    if not goals or len(goals) != len(results):
        raise ValueError('Missing action results')
    start, end = goals[0][0], results[-1][0]
    ego = np.array(sorted(rows['gt']))
    ego = ego[(ego[:, 0] >= start) & (ego[:, 0] <= end)]
    # Only an explicitly recorded empty scenario can omit vehicle logs.
    clear = config.get('dynamic_obstacles') is False
    if clear and any(directory.glob('random_obstacle_*.csv')):
        raise ValueError('Unexpected vehicle logs for an empty circuit')
    vehicles = [] if clear else [
        np.loadtxt(directory / f'random_obstacle_legacy_{i}.csv', delimiter=',', skiprows=1)
        for i in range(1, 6)]
    for series in [ego, *vehicles]:
        within = series[(series[:, 0] >= start) & (series[:, 0] <= end)]
        if not len(within) or np.diff(np.r_[start, within[:, 0], end]).max() > .15:
            raise ValueError('Missing ground truth in the action interval')
    # A successful action can still end at the wrong physical location
    # after an odometry jump. Check the 0.4 m goal window with 5 cm slack.
    goal_results, max_error = goal_audit(ego, rows['plan'], goals, results)
    results = [(r['result_s'], 4 if r['arrived'] else 0) for r in goal_results]
    matches, good, total = ([], None, None) if clear else observations(rows, vehicles, start, end)
    events = [dict(car=i+1, **event) for i, car in enumerate(vehicles)
              for event in encounters(ego, car, matches[i], results)]
    # A traversal needs both ends of the narrow corridor, not just a mode request.
    directions = []
    extra = {}
    if world == 'rmuc_2027':
        crossings = rmuc_traversals(ego, lanes)
        tunnels = [name for name, _ in crossings]
        directions = [direction for _, direction in crossings]
        required = route['required_tunnels']
    else:
        tunnels = []
        for name, x, y in [('south', 8.8, .84), ('north', 3.8, 7.76)]:
            ids = np.where((abs(ego[:, 2]-y) < .27) & (abs(ego[:, 1]-x) < 1.35))[0]
            for group in np.split(ids, np.where(np.diff(ids) > 1)[0]+1):
                if len(group) and np.ptp(ego[group, 1]) > 2.25:
                    tunnels.append(name)
        # Historic circuits predate the enemy supply mask. Never reinterpret
        # them as the new legal red-team circuit when rescoring old data.
        if 'forbidden_zones' in route:
            polygons = route['forbidden_zones']
            if 'enemy_supply_zone' not in polygons or route.get('required_tunnels') != ['north']:
                raise ValueError('Invalid RMUL red circuit constraints')
            required = ['north']
            extra['forbidden_samples'] = forbidden_samples(ego[:, 1:3], polygons)
        else:
            required = ['north', 'south']
    planned = len(route['points']) if 'points' in route else 9
    arrived = sum(r[1] == 4 for r in results)
    return dict(name=directory.name, duration_s=round(end-start, 2), world=world,
                planned_goals=planned, required_tunnels=required,
                complete=(arrived == len(goals) == planned and set(required) <= set(tunnels)
                          and not extra.get('forbidden_samples')),
                goals=len(goals), arrived=arrived, goal_results=goal_results,
                max_goal_error_m=max_error,
                tunnels=tunnels, tunnel_directions=directions, measured=total, matched=good,
                chassis_median=round(float(np.median(ego[:, 6])), 3),
                gimbal_median=round(float(np.median(ego[:, 7])), 3),
                localization=localization_audit(rows, start, end),
                motion=motion_audit(rows, ego, world, lanes=lanes),
                field=None if clear else field_audit(rows, vehicles, start, end),
                mobility=mobility_audit(ego, vehicles, goals, results, spawn),
                events=events, **extra)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', type=Path, nargs='+')
    args = parser.parse_args()
    events = []
    reports = []
    for path in args.runs:
        report = evaluate(path)
        (path / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
        reports.append(report)
        run = report.pop('events')
        missed = [r for r in report.pop('goal_results') if not r['arrived']]
        for result in missed:
            print('Missed goal', result)
        events.extend(run)
        print({k: v for k, v in report.items() if k != 'mobility'},
              'passed', sum(e['passed'] for e in run), '/', len(run))
        for event in run:
            if not event['passed']:
                print(' ', event)
    print('encounters', len(events), 'recognized', sum(e['observations'] >= 2 for e in events),
          'contact', sum(e['contact'] for e in events), 'passed', sum(e['passed'] for e in events))
    print('mobility', mobility_summary(reports))


if __name__ == '__main__':
    main()
