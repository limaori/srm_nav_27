"""Score arena recovery from recorded messages, independently of the estimator."""
from collections import defaultdict
import json
from math import degrees, hypot, remainder, tau
from pathlib import Path

import numpy as np


def read(directory):
    rows = defaultdict(list)
    with (Path(directory) / 'obs.jsonl').open() as stream:
        for line in stream:
            key, *values = json.loads(line)
            rows[key].append(values)
    return rows


def aligned(rows):
    """Join equal-stamp map→odom and odom→gimbal_yaw, then interpolate GT at that stamp."""
    truth = np.asarray(sorted(rows['gt']))
    transforms = {stamp: (x, y, yaw) for stamp, x, y, yaw in rows['tf']}
    odom = np.asarray(sorted((t, x, y, yaw, *transforms[t]) for t, x, y, yaw in rows['odom']
                             if t in transforms and truth[0, 0] <= t <= truth[-1, 0]))
    if len(odom) < 2:
        raise ValueError('No synchronized TF/odometry/ground truth')
    t, x, y, yaw, dx, dy, angle = odom.T
    px = dx + x*np.cos(angle) - y*np.sin(angle)
    py = dy + x*np.sin(angle) + y*np.cos(angle)
    gx, gy, heading = (np.interp(t, truth[:, 0], v) for v in
                       (truth[:, 1], truth[:, 2], np.unwrap(truth[:, 3])))
    d = yaw + angle - heading
    return np.column_stack((t, np.hypot(px-gx, py-gy),
                            np.abs(np.degrees(np.arctan2(np.sin(d), np.cos(d)))),
                            px, py, gx, gy))


def odometry_step(rows):
    """Measure an input jump independent of backend TF. Remove actual motion using GT."""
    start, dx, dy, yaw = rows['inject'][0]
    truth = np.asarray(sorted(rows['gt']))
    odom = np.asarray(sorted(v for v in rows['odom'] if start-.35 <= v[0] <= start+.35
                             and truth[0, 0] <= v[0] <= truth[-1, 0]))
    if len(odom) < 3:
        raise ValueError('Missing pre/post-injection odometry')
    t, x, y, angle = odom.T
    gx, gy, heading = (np.interp(t, truth[:, 0], v) for v in
                       (truth[:, 1], truth[:, 2], np.unwrap(truth[:, 3])))
    rotation = (angle - heading)[:-1]
    u = np.diff(x) - np.cos(rotation)*np.diff(gx) + np.sin(rotation)*np.diff(gy)
    v = np.diff(y) - np.sin(rotation)*np.diff(gx) - np.cos(rotation)*np.diff(gy)
    i = int(np.argmax(np.hypot(u, v)))
    turn = degrees(remainder(np.diff(angle-heading)[i], tau))
    applied = (hypot(u[i]-dx, v[i]-dy) <= .075 and abs(remainder(turn-yaw, 360.)) <= 2.
               and 0 < t[i+1]-t[i] < .15 and abs(t[i+1]-start) <= .20)
    return start, hypot(u[i], v[i]), turn, bool(applied)


def nominal_imu_rate(samples):
    """Allow the 4/6 ms tick alternation of a 200 Hz sensor on a 2 ms simulator."""
    if len(samples) < 40:
        return False
    dt = np.diff(samples)
    return bool(np.all(dt > 0) and dt.max() < .035 and .0045 <= dt.mean() <= .0055)


def imu_interruption(rows):
    """Measure the first actual missing input interval and check the return to 200 Hz."""
    request = rows['imu_gap'][0][0]
    restored = rows['imu_restore'][0][0] if rows['imu_restore'] else None
    stamps = np.array([s[0] for s in rows['input_imu']])
    intervals = np.diff(stamps)
    gaps = np.flatnonzero((stamps[:-1] >= request-.02) & (intervals > .10)
                          & (stamps[:-1] <= (restored or request+6.)))
    begin = float(stamps[gaps[0]]) if len(gaps) else request
    before = stamps[(stamps >= request-.45) & (stamps < request)]
    after = stamps[stamps >= restored] if restored is not None else np.array([])

    # The 200 Hz IMU can have up to three newer samples than the 50 Hz truth.
    resumed = bool(nominal_imu_rate(after[-100:]) and abs(rows['gt'][-1][0]-after[-1]) < .15)
    valid = bool(len(gaps) and nominal_imu_rate(before) and resumed and not rows['reset'])
    return begin, valid, dict(imu_gap_count=len(gaps), imu_restored=resumed,
                              max_imu_gap_s=round(float(intervals[gaps].max()), 4)
                              if len(gaps) else None)


def disturbance(rows):
    """Measure the actual step while compensating for ongoing velocity and yaw rate."""
    if rows.get('imu_gap'):
        start, applied, _ = imu_interruption(rows)
        return start, 0., 0., applied
    if rows.get('console'):
        return odometry_step(rows)
    start, dx, dy, yaw = rows['inject'][0]
    if not (dx or dy or yaw):
        return start, 0., 0., True
    measurements = []
    for a, b in zip(rows['gt'], rows['gt'][1:]):
        dt = b[0]-a[0]
        if not (start <= b[0] <= start + 1.2 and 0 < dt <= .06):
            continue
        moved = hypot(b[1]-a[1], b[2]-a[2])
        turned = degrees(remainder(b[3]-a[3]-a[5]*dt, tau))
        err = hypot(b[1]-a[1]-dx, b[2]-a[2]-dy)
        # Detect the step from GT alone. Do not select the sample closest to the request.
        magnitude = moved if dx or dy else abs(turned)
        measurements.append((magnitude, b[0], moved, turned, err))
    if not measurements:
        raise ValueError('Ground truth missing during disturbance')
    _, stamp, moved, turned, err = max(measurements)
    applied = (err <= .10 and moved >= .70*hypot(dx, dy) if dx or dy
               else abs(remainder(turned-yaw, 360.)) <= 2. and abs(turned) >= .7*abs(yaw))
    return stamp, moved, turned, applied


def trusted_projection(state):
    return state[1] == 'NORMAL' and state[4:6] == ['true', 'false'] and state[6] > 0.


def motion_after_freeze(rows, start, end):
    """Compare request versions, solver output and actual command ordering."""
    prior = max((r[2] for r in rows['request'] if r[0] < start), default=None)
    requests = {}
    for stamp, epoch, version in rows['request']:
        if stamp >= end and prior is not None and version > prior:
            requests.setdefault((epoch, version), stamp)
    new_plan = next((r[0] for r in rows['traj'] if len(r) >= 4 and r[3] >= end-.05
                     and requests.get((r[1], r[2]), float('inf')) <= r[0]), None)
    command = next((t for t, u, v in rows['safe'] if t >= end and hypot(u, v) > .001), None)
    held = any(d.get('planning_result') == 'localization_hold'
               for t, d in rows['control'] if start-.05 <= t <= end)
    ok = command is None or (held and new_plan is not None and new_plan <= command)
    return new_plan, command, ok


def evaluate(rows):
    t0, moved, turned, applied = disturbance(rows)
    poses = aligned(rows)
    states = [v for v in rows['state'] if v[0] >= t0-.05]
    frozen = [v for v in states if v[1] in ('LOST', 'SUSPECT')]
    lost = next((v[0] for v in frozen if v[1] == 'LOST'), None)
    start = frozen[0][0] if frozen else None
    intervals = []
    for v in states:
        if v[1] in ('LOST', 'SUSPECT') and (not intervals or intervals[-1][1] is not None):
            intervals.append([v[0], None])
        if intervals and intervals[-1][1] is None and trusted_projection(v):
            intervals[-1][1] = v[0]
    trusted = intervals[0][1] if intervals else None
    # Require a continuous, accurately localized tail. A momentary NORMAL does not pass.
    stable = None
    last = None
    trusted_stamps = {round(v[6], 6) for v in states
                      if v[1] == 'NORMAL' and v[4:6] == ['true', 'false']}
    for t, err, yaw, *_ in poses[::-1]:
        if (t < t0 or err > .15 or yaw > 3. or (last is not None and last-t > .20)
                or round(t, 6) not in trusted_stamps):
            break
        stable = last = float(t)
    tail = poses[poses[:, 0] >= poses[-1, 0]-2.]
    good_tail = (stable is not None and poses[-1, 0]-stable >= 2.
                 and rows['gt'][-1][0]-poses[-1, 0] < .25 and states[-1][1] == 'NORMAL')
    resolved = bool(intervals) and all(end is not None for _, end in intervals)
    need_epoch = rows['reset'] or rows.get('imu_gap')
    reset_ok = not need_epoch or (lost is not None and states[-1][2] > rows['state'][0][2])
    safe_hold = (all(v[4:6] == ['false', 'true'] for v in frozen)
                 and not any(hypot(u, v) > .001 for t, u, v in rows['safe']
                             for begin, end in intervals if begin+.08 < t < (end or float('inf'))))
    goal = rows['goal']
    goal_error = final_error = result_time = None
    arrived = plan_ok = True
    new_plan = command = None
    if goal:
        target = goal[-1][1:3]
        final_error = round(hypot(*(np.subtract(target, rows['gt'][-1][1:3]))), 4)
        arrived = False
        if rows['result']:
            result_time, status = rows['result'][-1]
            truth = min(rows['gt'], key=lambda row: abs(row[0]-result_time))
            goal_error = round(hypot(*np.subtract(target, truth[1:3])), 4)
            last_state = next((v for v in reversed(states) if v[0] <= result_time), None)
            arrived = (status == 4 and abs(truth[0]-result_time) < .06 and goal_error <= .25
                       and last_state is not None and last_state[1] == 'NORMAL'
                       and last_state[4:6] == ['true', 'false'] and result_time-last_state[0] < .25)
        if resolved:
            for begin, end in intervals:
                plan, first, valid = motion_after_freeze(rows, begin, end)
                plan_ok &= valid
                if begin == start:
                    new_plan, command = plan, first

    def relative(t):
        return None if t is None else round(float(t-t0), 3)
    resumed = next((t for t, x, y, a, speed, *_ in rows['gt'] if command is not None
                    and command < t <= (result_time or float('inf')) and speed > .25), None)
    # A successful action alone does not demonstrate closed-loop recovery.
    # The original goal must remain active until we observe motion on a new plan.
    if goal:
        plan_ok &= (len(goal) == 1 and new_plan is not None and command is not None
                    and resumed is not None and result_time is not None
                    and new_plan <= command < resumed <= result_time)
    recovered = bool(applied and resolved and good_tail and reset_ok and safe_hold)
    source = 'odometry' if rows.get('console') else 'model'
    details = {}
    if rows.get('imu_gap'):
        source = 'imu_gap'
        details = imu_interruption(rows)[2]
    return dict(passed=bool(recovered and arrived and plan_ok), recovered=recovered,
                disturbance_source=source, **details,
                requested_delta=rows['inject'][0][1:],
                turn_within_tolerance=abs(remainder(turned-rows['inject'][0][3], 360.)) <= 2.,
                measured_step_m=round(moved, 3), measured_turn_deg=round(turned, 2),
                injected=applied, epochs=sorted({v[2] for v in states}),
                first_frozen_s=relative(start), first_lost_s=relative(lost),
                first_trusted_s=relative(trusted), stable_from_s=relative(stable),
                first_new_trajectory_s=relative(new_plan), moving_again_s=relative(resumed),
                first_command_s=relative(command),
                plan_before_command=plan_ok if command is not None else None,
                final_status=states[-1][1], safe_hold=safe_hold, freezes=len(intervals),
                last_2s_max_m=round(float(tail[:, 1].max()), 4),
                last_2s_max_deg=round(float(tail[:, 2].max()), 3),
                goal_error_m=goal_error, final_goal_error_m=final_error,
                goal_result_s=relative(result_time), received_goals=len(goal))


if __name__ == '__main__':
    import sys
    for name in sys.argv[1:]:
        print(name, json.dumps(evaluate(read(name))))
