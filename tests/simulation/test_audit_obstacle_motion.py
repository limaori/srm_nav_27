"""Small 50 Hz fixtures for the independent five-car motion report."""
import numpy as np
import pytest

from audit_obstacle_motion import OBSTACLE_PROFILES, audit, measure


def sample(points):
    rows = np.zeros((len(points), 6))
    rows[:, 0] = np.arange(len(points)) * .02 + .003
    rows[:, 1:3] = points
    rows[:, 5] = 1  # Wheel contact with the field must not count as an ego contact.
    return rows


def test_narrow_loop_counts_corners_instead_of_reversals():
    route = [(0., 0.), (.5, 0.), (.5, 2.), (0., 2.), (0., 0.)]
    rows = sample(np.vstack([np.linspace(a, b, 51) for a, b in zip(route, route[1:])]))
    result = measure(rows, (route[0], (0., 0.), (.5, 2.), 3.))
    assert (result['turns'], result['reversals'], result['contacts']) == (3, 0, 0)
    assert result['outside_m'] == result['stops'] == 0


def test_dwell_and_reversal_and_contact_filter():
    x = np.r_[np.arange(50) * .02, np.ones(25), np.arange(50, -1, -1) * .02]
    rows = sample(np.column_stack((x, np.zeros(len(x)))))
    layout = ((0., 0.), (0., 0.), (.95, .5), 1.)
    result = measure(rows, layout)
    assert result['speed_p95_mps'] == 1.
    assert result['path_m'] == 2.
    assert result['longest_stop_s'] == .5
    assert result['outside_m'] == .05
    assert result['reversals'] == result['turns'] == result['stops'] == 1
    rows[[1, 3, 26], 4] = 1
    result = measure(rows, layout)
    assert result['turns'] == result['reversals'] == 0
    assert result['contacts'] == 2


def test_reject_wrong_layout_gaps_and_truncated_windows(tmp_path):
    for i, (start, *_) in enumerate(OBSTACLE_PROFILES['wander']['rmul_2027'], 1):
        path = tmp_path / f'random_obstacle_legacy_{i}.csv'
        rows = sample([start] * 60)
        np.savetxt(path, rows, delimiter=',', header='t,x,y,z,ego_contact,field_contact', comments='')
    report = audit(tmp_path, 'rmul_2027', 'wander', 1.)
    assert len(report['cars']) == report['stops'] == 5
    assert report['cars'][0]['end_s'] == .983
    with pytest.raises(ValueError, match='Spawn'):
        audit(tmp_path, 'rmul_2027', 'classic')
    with pytest.raises(ValueError, match='window'):
        audit(tmp_path, 'rmul_2027', 'wander', 2.)
    with pytest.raises(ValueError, match='continuous'):
        measure(np.delete(rows, 13, axis=0), OBSTACLE_PROFILES['wander']['rmul_2027'][-1])
    path.unlink()
    with pytest.raises(FileNotFoundError):
        audit(tmp_path, 'rmul_2027', 'wander')


def test_detect_stuck_car_on_sloped_carpet_and_inconsistent_end_times(tmp_path):
    for i, (start, *_) in enumerate(OBSTACLE_PROFILES['stop_go']['rmuc_2027'], 1):
        path = tmp_path / f'random_obstacle_legacy_{i}.csv'
        rows = sample([start] * 601)
        rows[:, 3] = .02619 * min(start[1], 16.003 - start[1]) + .002
        np.savetxt(path, rows, delimiter=',', header='t,x,y,z,ego_contact,field_contact', comments='')
    report = audit(tmp_path, 'rmuc_2027', 'stop_go')
    for car in report['cars']:
        assert car['speed_p95_mps'] == car['path_m'] == 0.
        assert car['longest_stop_s'] == 12.
        assert car['max_ground_error_m'] == .002
    np.savetxt(path, rows[:-1], delimiter=',', header='t,x,y,z,ego_contact,field_contact', comments='')
    with pytest.raises(ValueError, match='end times'):
        audit(tmp_path, 'rmuc_2027', 'stop_go')
    assert len(audit(tmp_path, 'rmuc_2027', 'stop_go', 10.)['cars']) == 5
