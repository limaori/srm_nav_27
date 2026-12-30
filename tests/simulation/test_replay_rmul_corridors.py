"""Offline coverage of paired simulation clocks and fixed-traffic driver."""
import numpy as np
import pytest

from compare_predictive_guard import rmul_grid
from replay_rmul_corridors import CORRIDORS, corridor, simulate, summarize, vehicle_path


def recording():
    data = dict(launch={'world': 'rmul_2027'}, truth=[], ulCars=[])
    for i in range(121):
        data['truth'].append([i*110, 0., 0., 0., None, None, None, i*.1])
        data['ulCars'].append([i*110, [[2, 3., 1.5], [1, 1.8, 5.1]]])
    return data


def test_approach_override_preserves_endpoints_and_default_route():
    assert corridor('west') == CORRIDORS['west']
    uid, outbound, inbound = corridor('west', [1.05, 4.])
    assert uid == 1
    assert outbound == ((1.425, 7.225), (1.05, 4.))
    assert inbound == ((1.05, 4.), (1.65, 7.55))
    assert corridor('west')[1][1] == (1.50, 4.)
    with pytest.raises(ValueError, match='west'):
        corridor('south', [1., 4.])
    with pytest.raises(ValueError, match='finite'):
        corridor('west', [np.nan, 4.])


def test_vehicle_path_uses_simulation_stamps_and_vehicle_identity():
    data = recording()
    a = vehicle_path(data, 1)
    np.testing.assert_allclose(a[-1], [12., 1.8, 5.1])
    np.testing.assert_allclose(vehicle_path(data, 2)[1], [.1, 3., 1.5])
    with pytest.raises(ValueError, match='observation'):
        vehicle_path(data, 3)
    data['truth'][4][7] = .0
    with pytest.raises(ValueError, match='discontinuous'):
        vehicle_path(data, 1)
    data['truth'][4][0] += 5
    with pytest.raises(ValueError, match='unpaired'):
        vehicle_path(data, 1)
    data['truncated'] = True
    with pytest.raises(ValueError, match='complete'):
        vehicle_path(data, 1)


def test_simulated_clear_lane_and_scoring():
    data = recording()
    # Keep the only object beyond sensing range to exercise the clear path.
    path = vehicle_path(data, 1)
    path[:, 1] = 10.
    row = simulate(rmul_grid(), path, .5, CORRIDORS['west'][1], 3900)
    assert row['arrived'] and not row['stops'] and row['wall_m'] > 0.
    failed = dict(row, wall_m=-.001, gap_m=-.002, arrived=False, stops=12)
    summary = summarize([row, failed])
    assert summary['trials'] == 2 and summary['arrived'] == 1
    assert summary['wall_overlap'] == summary['vehicle_overlap'] == 1
    assert summary['means']['stops'] == 6.
