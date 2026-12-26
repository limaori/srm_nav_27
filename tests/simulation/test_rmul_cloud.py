"""Offline LiDAR, field and motion-profile tests. No running simulator required."""
import itertools
from pathlib import Path
import sys

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/bringup/srm27_nav_tools/scripts'))
sys.path.insert(0, str(ROOT / 'src/simulation/srm27_gazebo_simulator'))
sys.path.insert(0, str(ROOT / 'src/simulation/srm27_robot_description'))
from cloud_motion import FloorMap, detect, protect
from srm27_gazebo_simulator.obstacles import PROFILES


def field():
    pgm = ROOT / 'maps/rmul_2027/simulation/navigation.pgm'
    return FloorMap(np.asarray(Image.open(pgm))[::-1] < 250, .05, [-.5, -.5])


def test_ground_only():
    grid = field()
    vehicles = PROFILES['rmul_2027']
    assert [v[3] for v in vehicles] == [1., 3., 3., 3., 1.]
    for index, (start, low, high, _) in enumerate(vehicles):
        assert all(a <= x <= b for a, x, b in zip(low, start, high))
        assert high[0] < 6.3 if index < 2 else low[0] > 6.3
        xy = np.array(list(itertools.product(*[np.arange(a, b+.025, .025)
                                               for a, b in zip(low, high)])))
        assert grid.clearance(xy).min() >= .38
        assert np.linalg.norm(xy - [1.275, 4.425], axis=1).min() > .8


def test_frame_and_floor():
    grid = field()
    grid.set_transform(1.275, 4.425, -np.pi/2)
    assert grid.clearance(np.array([[0., 0.], [0., 2.5], [12., 13.]])).tolist()[1:] == [0., 0.]
    a = np.linspace(-1.2, 1.2, 22)
    xyz = np.stack((1.8 - .274*np.cos(a), .274*np.sin(a), np.full_like(a, .18)), axis=1)
    obstacles = detect(xyz, np.zeros(2), grid)
    np.testing.assert_allclose(obstacles, [[1.8, 0]], atol=.025)
    xyz[:, 2] = .01
    assert not detect(xyz, np.zeros(2), grid)


def test_guard():
    grid = field()
    p = np.array([2., 1.7])
    v = np.array([2., 0.])
    np.testing.assert_array_equal(protect(v, p, [], grid), v)
    front = [p + [1.25, .0]]
    assert protect(v, p, front, grid)[0] < v[0]
    np.testing.assert_array_equal(protect(v*0, p, front, grid), v*0)
