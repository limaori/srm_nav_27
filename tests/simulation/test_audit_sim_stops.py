"""Synthetic simulator clocks and contact flags for the offline stop audit."""
import pytest

from audit_sim_stops import stopped_motion


def recording(traffic=True):
    # At 0.5x real time, the first 6 frames account for 0.30 sim seconds.
    truth = [[i * 100, min(i, 6) * .05, 1., 0, '', [], .09, 10 + i / 20.] for i in range(15)]
    sim = [[r[0], 0., 0., 8.] for r in truth]
    data = dict(mode='sim', truth=truth, sim=sim, launch=dict(dynamic_obstacles=traffic))
    if traffic:
        data['ulCars'] = [[r[0], [[car, 0., 1., False] for car in range(1, 6)]] for r in truth]
    return data


def test_waits_for_braking_and_counts_peak_displacement_during_spin():
    data = recording()
    data['ulCars'][2][1][4][3] = True  # braking window
    data['ulCars'][10][1][1][3] = True
    data['truth'][10][2] += .16  # moves, then comes back
    row, = stopped_motion(data)
    assert row == dict(start_s=10., end_s=10.7, n=15, observed_s=.4, peak_s=10.5, peak_ms=1000,
                       max_move_m=.16, contact_cars=[2], over_5cm=True)
    quiet, = stopped_motion(recording(False))
    assert quiet['max_move_m'] == 0. and not quiet['over_5cm'] and quiet['contact_cars'] == []


def test_rejects_incomplete_evidence_instead_of_reporting_no_contact():
    data = recording()
    data['ulCars'][7][1].pop()
    with pytest.raises(ValueError, match='replay'):
        stopped_motion(data)
    data = recording()
    data['launch']['dynamic_obstacles'] = False
    with pytest.raises(ValueError, match='Unexpected'):
        stopped_motion(data)
    data = recording()
    data['events'] = [[1400, '动态车回放截断']]
    with pytest.raises(ValueError, match='replay'):
        stopped_motion(data)
    for update in (dict(mode='real'), dict(truncated=True), dict(sim=[]), dict(truth=[])):
        with pytest.raises(ValueError):
            stopped_motion(dict(recording(), **update))


def test_splits_on_missing_or_moving_commands_and_respects_simulation_window():
    data = recording(False)
    assert stopped_motion(data, 10., 10.45) == []
    assert len(stopped_motion(data, 10.2, 10.7)) == 1
    with pytest.raises(ValueError, match='window'):
        stopped_motion(data, 10.2, 12.)
    data['sim'][7][1:3] = [.008, .008]
    assert stopped_motion(data) == []
    data['sim'].pop(7)
    assert stopped_motion(data) == []


def test_missing_truth_and_clock_reset_do_not_look_stationary():
    data = recording(False)
    del data['truth'][8:12]
    assert stopped_motion(data) == []
    edge = recording(False)
    del edge['truth'][4:7]  # a 200 ms gap across the end of braking
    assert stopped_motion(edge) == []
    data['truth'][2][7] = 0.
    with pytest.raises(ValueError, match='clock'):
        stopped_motion(data)
