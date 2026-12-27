"""Regression tests for time alignment, physical disturbance and closed-loop scoring."""
from collections import defaultdict
import math

import pytest

from arena_geometry import displacement_pose
from rmul_recovery_report import aligned, evaluate


def test_rmuc_displacement_stays_on_carpet_and_preserves_yaw_on_slope():
    # Start just north of the ridge, then move south or farther north.
    pose = (3.825, 8.025, .02619 * (16.003-8.025) + .002, -.026, 0., .7)
    for dy, sign in ((-.45, 1), (.45, -1)):
        x, y, z, qx, qy, qz, qw = displacement_pose('rmuc_2027', pose, .45, dy, 8.)
        assert (x, y) == pytest.approx((4.275, 8.025 + dy))
        assert z == pytest.approx(.02619 * min(y, 16.003-y) + .002)
        assert math.hypot(qx, qy, qz, qw) == pytest.approx(1.)
        assert 2*math.atan2(qx, qw) == pytest.approx(sign * math.atan(.02619))
        assert 2*math.atan2(qz, qw) == pytest.approx(.7 + math.radians(8.))


def test_displacement_rejects_steps_unsafe_starts_and_other_maps():
    spawn = (3.825, 8.025, .21, -.026, 0., 0.)
    for start, dx, dy in ((spawn, 2., 0.), (spawn, .1, -3.),
                          ((3.5, *spawn[1:]), .5, 0.), ((*spawn[:2], .41, 0., 0., 0.), .2, 0.),
                          ((*spawn[:3], .1, 0., 0.), .2, 0.)):
        with pytest.raises(RuntimeError):
            displacement_pose('rmuc_2027', start, dx, dy, 0.)
    with pytest.raises(RuntimeError):
        displacement_pose('unknown', spawn, .5, 0., 0.)


def recording():
    rows = defaultdict(list)
    rows['inject'] = [[1., .5, -.4, 8.]]
    for i in range(101):
        t = i*.05
        before = i < 22
        frozen = 27 <= i < 42
        ox, oy = (.0, .0) if before else (.5, -.4)
        turn = 0. if before else math.radians(8.)
        yaw = 1.-math.radians(150.)*t
        rows['gt'].append([t, 1+ox, 2+oy, math.remainder(yaw+turn, math.tau),
                           0., -math.radians(150.)])
        rows['odom'].append([t, 0., 0., math.remainder(yaw, math.tau)])
        rows['tf'].append([t, 1.+(ox if i >= 42 else 0.), 2.+(oy if i >= 42 else 0.),
                           turn if i >= 42 else 0.])
        rows['state'].append([t, 'LOST' if frozen else 'NORMAL', int(i >= 31), 0,
                              str(not frozen).lower(), str(frozen).lower(), t])
    return rows


def test_yaw_wrap_and_recovery():
    rows = recording()
    assert aligned(rows)[-1, 2] < 1.e-9
    report = evaluate(rows)
    assert report['passed'] and report['measured_turn_deg'] == 8.
    assert report['first_lost_s'] == .25 and report['first_trusted_s'] == 1.


def test_reject_false_normal_and_wrong_navigation_success():
    rows = recording()
    rows['gt'][-5][1] += 1.
    assert not evaluate(rows)['passed']
    rows = recording()
    rows['goal'] = [[.5, 3., 4.]]
    rows['result'] = [[4., 4]]
    assert not evaluate(rows)['passed']


def test_require_applied_disturbance_stopped_output_and_fresh_tf():
    rows = recording()
    rows['inject'][0][1] = 1.5
    assert not evaluate(rows)['passed']
    rows = recording()
    rows['safe'] = [[1.6, .8, .6]]
    assert not evaluate(rows)['passed']
    rows = recording()
    del rows['tf'][-10:]
    assert not evaluate(rows)['passed']


def test_moving_action_requires_replanned_version_before_motion_and_trusted_arrival():
    rows = recording()
    rows['goal'] = [[.2, 1.5, 1.6]]
    rows['result'] = [[4., 4]]
    rows['request'] = [[1., 1, 100], [2.15, 1, 101]]
    rows['control'] = [[1.36, {'planning_result': 'localization_hold'}]]
    rows['traj'] = [[2.20, 1, 101, 2.19]]
    rows['safe'] = [[2.21, 1., 0.]]
    assert not evaluate(rows)['passed']  # success without physical movement
    rows['gt'][46][4] = .4
    assert not evaluate(rows | {'safe': []})['passed']
    assert not evaluate(rows | {'goal': rows['goal'] * 2})['passed']
    report = evaluate(rows)
    assert report['passed'] and report['goal_error_m'] == 0.
    rows['safe'][0][0] = 2.18
    assert not evaluate(rows)['passed']
    rows['safe'][0][0] = 2.25
    rows['traj'][0][2] = 100
    assert not evaluate(rows)['passed']
    rows['traj'][0][2] = 101
    rows['result'][0][0] = 1.85
    assert not evaluate(rows)['passed']


def test_detection_uses_observed_step_and_scores_every_freeze():
    rows = recording()
    rows['inject'][0][3] = 3.
    result = evaluate(rows)
    assert result['injected'] and not result['turn_within_tolerance']
    assert result['measured_turn_deg'] == 8.
    rows['state'][45][1:6] = ['LOST', 1, 1, 'false', 'true']
    rows['state'][46][1:6] = ['LOST', 1, 1, 'false', 'true']
    rows['safe'] = [[2.34, .6, .3]]
    assert not evaluate(rows)['safe_hold']


def test_normal_tracking_does_not_count_as_recovery():
    rows = recording()
    for v in rows['state']:
        v[1:6] = ['NORMAL', 0, 0, 'true', 'false']
    assert not evaluate(rows)['passed']


def test_imu_interruption_requires_actual_gap_automatic_epoch_and_rate_restoration():
    rows = recording()
    rows['inject'] = [[1., 0., 0., 0.]]
    rows['imu_gap'] = [[1.]]
    rows['imu_restore'] = [[1.5]]
    rows['input_imu'] = [[i*.005] for i in range(1004) if not 210 < i < 260]
    report = evaluate(rows)
    assert report['passed'] and report['imu_restored']
    assert report['first_lost_s'] == .3
    assert report['max_imu_gap_s'] == .25 and report['imu_gap_count'] == 1
    assert report['disturbance_source'] == 'imu_gap'
    assert not evaluate(rows | {'reset': [[1.4]]})['passed']
    assert not evaluate(rows | {'input_imu': rows['input_imu'][:300]})['passed']
    assert not evaluate(rows | {'input_imu': [[i*.005] for i in range(1001)]})['passed']
    for state in rows['state']:
        state[2] = 0
    assert not evaluate(rows)['passed']


def test_console_disturbance_is_measured_in_odometry_not_truth():
    rows = recording()
    rows['console'] = [[1., {'sequence': 1}]]
    for i, (gt, odom, tf) in enumerate(zip(rows['gt'], rows['odom'], rows['tf'])):
        gt[1:4] = [1., 2., odom[3]]
        if i >= 22:
            odom[1:4] = [.5, -.4, math.remainder(odom[3]+math.radians(8.), math.tau)]
        if i >= 42:
            tf[3] = -math.radians(8.)
            tf[1] = 1. - .5*math.cos(tf[3]) - .4*math.sin(tf[3])
            tf[2] = 2. - .5*math.sin(tf[3]) + .4*math.cos(tf[3])
    report = evaluate(rows)
    assert report['passed'] and report['disturbance_source'] == 'odometry'
    assert report['measured_step_m'] == .64 and report['measured_turn_deg'] == 8.
    rows['inject'][0][1] = -.5
    assert not evaluate(rows)['injected']
