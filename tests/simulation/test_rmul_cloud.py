"""Offline LiDAR, field and motion-profile tests. No running simulator required."""
import itertools
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/bringup/srm27_nav_tools/scripts'))
sys.path.insert(0, str(ROOT / 'src/simulation/srm27_gazebo_simulator'))
sys.path.insert(0, str(ROOT / 'src/simulation/srm27_robot_description'))
from cloud_motion import FloorMap, Tracker, Track, detect
from srm27_gazebo_simulator.obstacles import OBSTACLE_PROFILES, PROFILES, world_with_obstacles


def field(world='rmul_2027'):
    pgm = ROOT / 'maps' / world / 'simulation/navigation.pgm'
    return FloorMap(np.asarray(Image.open(pgm))[::-1] < 250, .05, [-.5, -.5])


@pytest.mark.parametrize('world, midline', [('rmul_2027', 6.3), ('rmuc_2027', 14.)])
def test_ground_only(world, midline):
    scene = yaml.safe_load((ROOT / 'maps' / world / 'simulation/sim.yaml').read_text())
    spawn = [scene['robot']['x'], scene['robot']['y']]
    assert OBSTACLE_PROFILES['classic'] == PROFILES
    assert set(OBSTACLE_PROFILES) == {'classic', 'patrol', 'wander', 'stop_go'}
    starts = set()
    grid = field(world)
    for name, layouts in OBSTACLE_PROFILES.items():
        vehicles = layouts[world]
        _check_drive_regions(grid, world, midline, spawn, vehicles)
        for start, *_ in vehicles:
            assert start not in starts
            starts.add(start)
        if name != 'classic':
            for (_, lo, hi, _), (_, lo2, hi2, _) in itertools.combinations(vehicles, 2):
                gap = np.maximum(0, np.maximum(np.subtract(lo, hi2), np.subtract(lo2, hi)))
                assert np.linalg.norm(gap) > .8


def _check_drive_regions(grid, world, midline, spawn, vehicles):
    assert [v[3] for v in vehicles] == [1., 3., 3., 3., 1.]
    for index, (start, low, high, _) in enumerate(vehicles):
        assert all(a <= x <= b for a, x, b in zip(low, start, high))
        assert high[0] < midline if index < 2 else low[0] > midline
        if world == 'rmuc_2027':
            assert high[1] < 8.0015 or low[1] > 8.0015
        xy = np.array(list(itertools.product(*[np.arange(a, b+.025, .025)
                                               for a, b in zip(low, high)])))
        assert grid.clearance(xy).min() >= .38
        assert np.linalg.norm(xy - spawn, axis=1).min() > .8


@pytest.mark.parametrize('world', ['rmul_2027', 'rmuc_2027'])
@pytest.mark.parametrize('name', list(OBSTACLE_PROFILES))
def test_obstacle_world(world, name, monkeypatch, tmp_path):
    monkeypatch.setenv('SRM27_OBSTACLE_SEED', '4200')
    monkeypatch.setenv('SRM27_OBSTACLE_LOG_DIR', str(tmp_path))
    source = ROOT / 'maps' / world / 'simulation/world.sdf'
    args = [] if name == 'classic' else [name]
    path = world_with_obstacles(source, world, *args)
    try:
        scene = ET.parse(path).getroot().find('world')
    finally:
        path.unlink()
    plugins = [p for p in scene.findall('plugin') if p.get('name').endswith('RandomObstacleSystem')]
    assert len(plugins) == 5
    for i, (plugin, car) in enumerate(zip(plugins, OBSTACLE_PROFILES[name][world])):
        start, lo, hi, speed = car
        model = f'random_obstacle_legacy_{i+1}'
        assert plugin.findtext('model') == model
        assert plugin.findtext('motion') == name
        assert int(plugin.findtext('seed')) == 4200 + i
        assert float(plugin.findtext('speed')) == speed
        assert plugin.findtext('telemetry') == str(tmp_path / f'{model}.csv')
        assert tuple(map(float, plugin.findtext('lower').split())) == lo
        assert tuple(map(float, plugin.findtext('upper').split())) == hi
        body = scene.find(f"model[@name='{model}']")
        assert not list(body.iter('sensor')) and not list(body.iter('plugin'))
        assert tuple(map(float, body.findtext('pose').split()[:2])) == start
        slope = float(plugin.findtext('ground_slope_y'))
        assert slope == (0. if world == 'rmul_2027' else .02619 if start[1] < 8.0015 else -.02619)


def test_unknown_obstacle_config_rejected_before_generating_world():
    with pytest.raises(ValueError):
        world_with_obstacles('unused', 'rmul_2027', 'typo')
    with pytest.raises(ValueError):
        world_with_obstacles('unused', 'unknown', 'wander')


@pytest.mark.parametrize('seed', ['-1', '3.5', str(2**32 - 4)])
def test_invalid_obstacle_seed_rejected_before_generating_world(monkeypatch, seed):
    monkeypatch.setenv('SRM27_OBSTACLE_SEED', seed)
    with pytest.raises(ValueError):
        world_with_obstacles('unused', 'rmul_2027', 'wander')


def rmuc_collision_mesh():
    arena = ROOT / 'maps/rmuc_2027'
    triangle = np.dtype([('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attr', '<u2')])
    return np.fromfile(arena / 'simulation/field_collision.stl', dtype=triangle, offset=84)


def test_rmuc_wander_clears_the_ridge_side_seam():
    # With seeds 2700 and 3071 the third car used to lift and slide off the
    # lane when crossing a 1 mm mesh seam near (19.6, 9.4) at 3 m/s.
    _, lo, hi, _ = OBSTACLE_PROFILES['wander']['rmuc_2027'][2]
    points = rmuc_collision_mesh()['vertices']
    y = points[:, :, 1]
    dz = points[:, :, 2] - .02619 * np.minimum(y, 16.003 - y)
    seams = points[(dz.max(axis=1) > .0005) & (dz.max(axis=1) <= .005)]
    # Cover the full lane width and the 35 cm chassis margin toward the ridge.
    near = seams[(seams[:, :, 0].max(axis=1) >= lo[0] - .35)
                 & (seams[:, :, 0].min(axis=1) <= hi[0] + .35)
                 & (seams[:, :, 1].min(axis=1) < 9.5)]
    assert not len(near) or near[:, :, 1].max() + .35 < lo[1]


def test_rmuc_cars_clear_steps_in_the_collision_mesh():
    # The navigation grid allows traversable platforms 20 cm above the carpet.
    # An obstacle car only follows the carpet slope. Keep its full 66 cm footprint
    # plus a 2 cm margin on that slope, including when passing a diagonal wall.
    points = rmuc_collision_mesh()['vertices']
    y = points[:, :, 1]
    dz = points[:, :, 2] - .02619 * np.minimum(y, 16.003 - y)
    obstacles = points[dz.max(axis=1) > .005, :, :2]
    lower, upper = obstacles.min(axis=1), obstacles.max(axis=1)
    for profile, worlds in OBSTACLE_PROFILES.items():
        for i, (_, lo, hi, _) in enumerate(worlds['rmuc_2027'], 1):
            lo, hi = np.array(lo) - .35, np.array(hi) + .35
            # Separating axes for a rectangle and a projected triangle are X, Y
            # and the normals to the triangle's three edges.
            overlap = ((upper >= lo) & (lower <= hi)).all(axis=1)
            vertices = obstacles[overlap] - (lo + hi) / 2
            edges = np.roll(vertices, -1, axis=1) - vertices
            axes = edges[:, :, ::-1] * [1, -1]
            projections = axes @ vertices.transpose(0, 2, 1)
            radius = np.abs(axes) @ ((hi - lo) / 2)
            separated = (projections.max(axis=2) < -radius) | (projections.min(axis=2) > radius)
            assert separated.any(axis=1).all(), (profile, i)


def test_rmuc_inner_passage_slope_sidewalls_match_collision_mesh():
    arena = ROOT / 'maps/rmuc_2027'
    source = yaml.safe_load((arena / 'step_scene.yaml').read_text())
    scene = yaml.safe_load((arena / 'simulation/sim.yaml').read_text())
    assert scene['passage_model'] == source['passage_model']
    assert scene['passage_static_half_width'] == source['passage_static_half_width'] == .385
    mesh = rmuc_collision_mesh()
    x, y = mesh['vertices'][:, :, 0], mesh['vertices'][:, :, 1]
    # Select the long, inward-facing sidewalls. Their upper corners extend
    # beyond the points where the sloped floor meets the lower edge.
    for index, sign, endpoint in [(2, -1, 5), (3, 1, 6)]:
        lane = scene['passage_model'][index]
        offset = sign * (lane[1] - y)
        wall = ((mesh['normal'][:, 1] * sign > .995) & (np.ptp(x, axis=1) > 1.) &
                (x.min(axis=1) > 9.) & (x.max(axis=1) < 19.) &
                (offset.min(axis=1) > .385) & (offset.max(axis=1) < .42))
        assert wall.any()
        tip = sign * np.max(sign * x[wall])
        assert abs(lane[0] + lane[endpoint] - tip) < .001


def test_rmuc_traversals_require_wall_ends_and_short_beam_clearance():
    from rmul_avoidance_report import rmuc_traversals, scene_description
    lanes = scene_description('rmuc_2027')['passage_model']
    for index, lane in enumerate(lanes):
        origin = np.array(lane[:2])
        unit = np.array(lane[2:4]) - origin
        unit /= np.linalg.norm(unit)
        s = np.arange(lane[5]-.6, lane[6]+.6, .02)
        ego = np.column_stack([s, origin + s[:, None]*unit])
        reverse = ego[::-1].copy()
        reverse[:, 0] = s
        forward_trip, return_trip = (f'lane{index}', 1), (f'lane{index}', -1)
        assert rmuc_traversals(ego, lanes) == [forward_trip]
        assert rmuc_traversals(reverse, lanes) == [return_trip]
        reverse[:, 0] += np.ptp(s) + .02
        assert rmuc_traversals(np.vstack([ego, reverse]), lanes) == [forward_trip, return_trip]
        assert not rmuc_traversals(ego[s < lane[8]], lanes)
        ego[abs(s-lane[7]) < .05, 1:] += [.40, .40]
        assert not rmuc_traversals(ego, lanes)


def test_rmuc_random_circuits_cover_six_tunnels_and_both_directions():
    from arena_geometry import rmuc_circuit
    grid = field('rmuc_2027')
    coverage = set()
    for seed in range(804, 904):
        points, required = rmuc_circuit(seed)
        assert len(points) == 17 and points[-1] == (3.825, 8.025)
        assert grid.clearance(np.array(points)).min() >= .4
        assert len(required) == 4
        coverage.update((name, points[0][1] > 8) for name in required)
    assert len(coverage) == 12


def test_rmul_red_circuits_keep_both_directions_clear_of_enemy_supply():
    from arena_geometry import circuit
    from rmul_avoidance_report import forbidden_samples, rmul_forbidden_zones
    zones = rmul_forbidden_zones()
    grid = field()
    # Both historical goal positions and every cell in the 40 cm recovery
    # window fell inside the painted enemy supply zone.
    for point in [(10.86, 1.09), (11.12, .96)]:
        square = np.array(point) + np.array(list(itertools.product([-.4, .4], repeat=2)))
        assert forbidden_samples(square, zones) == 4
    assert circuit(604)[4] == (10.86, 3.28)
    assert circuit(606)[3] == (11.12, 3.05)
    starts = set()
    for seed in range(600, 800):
        points = np.asarray(circuit(seed))
        assert points.shape == (9, 2) and tuple(points[-1]) == (1.425, 7.225)
        assert grid.clearance(points).min() >= .4
        assert not forbidden_samples(points, zones)
        assert np.all((points[:, 0] < 9.4) | (points[:, 1] > 2.7))
        starts.add(points[0, 1] > 6.)
    assert len(starts) == 2


def test_forbidden_samples_count_polygon_edges_and_overlap_once():
    from rmul_avoidance_report import forbidden_samples
    polygons = {'a': [[0, 0], [2, 0], [2, 2]], 'b': [[1, 0], [2, 0], [2, 1]]}
    assert forbidden_samples([[0, 0], [1, 0], [1, 1], [1.75, .5], [2, 1.5]], polygons) == 5
    assert forbidden_samples([[-1, 0], [.5, .6], [2.1, 1], [3, 3]], polygons) == 0


def test_empty_circuit_still_checks_passage_and_no_go_and_preserves_old_rules(tmp_path):
    import json
    from rmul_avoidance_report import evaluate
    config = tmp_path / 'config.json'
    config.write_text(json.dumps(dict(world='rmul_2027', dynamic_obstacles=False)))
    route = tmp_path / 'route.json'
    points = [[5.05, 7.76]]
    zones = {'enemy_supply_zone': [[10., 0.], [12., 0.], [12., 2.], [10., 2.]]}
    data = dict(points=points, required_tunnels=['north'], forbidden_zones=zones)
    route.write_text(json.dumps(data))
    rows = [['goal', 0., *points[0]]]
    rows += [['gt', i / 10., 2.55 + i / 4., 7.76, 0., 2.5, 0., 0., 0.] for i in range(11)]
    rows.append(['result', 1., 4])
    (tmp_path / 'obs.jsonl').write_text(''.join(json.dumps(row) + '\n' for row in rows))
    result = evaluate(tmp_path)
    assert result['complete'] and result['forbidden_samples'] == 0
    assert result['tunnels'] == ['north'] and result['arrived'] == 1
    assert result['field'] is None and result['matched'] is None and result['events'] == []
    zones['extra'] = [[3., 7.], [4., 7.], [4., 8.], [3., 8.]]
    route.write_text(json.dumps(data))
    blocked = evaluate(tmp_path)
    assert not blocked['complete'] and blocked['forbidden_samples'] == 4
    route.write_text(json.dumps(dict(points=points, required_tunnels=['north', 'south'])))
    legacy = evaluate(tmp_path)
    assert not legacy['complete'] and legacy['required_tunnels'] == ['north', 'south']
    stray = tmp_path / 'random_obstacle_legacy_1.csv'
    stray.touch()
    with pytest.raises(ValueError, match='Unexpected vehicle logs'):
        evaluate(tmp_path)
    stray.unlink()
    config.write_text(json.dumps(dict(world='rmul_2027', dynamic_obstacles=True)))
    with pytest.raises(OSError, match='random_obstacle_legacy_1.csv'):
        evaluate(tmp_path)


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


def test_localization_audit_matches_projection_stamp_and_includes_trusted_errors():
    from rmul_avoidance_report import localization_audit
    rows = dict(gt=[[0., 0., 0., 0.], [5., 5., 0., 0.]],
                odom=[[t, t, 0., 0.] for t in range(1, 6)],
                tf=[[t, dx, 0., 0.] for t, dx in enumerate([8., .20, .5, .04, 8.], 1)],
                state=[[3.2, 'NORMAL', 0, 0, 'true', 'false', 2.000000001],
                       [3.3, 'SUSPECT', 0, 1, 'false', 'true', 3.]])
    audit = localization_audit(rows, 1.5, 4.)
    assert audit['samples'] == 3 and audit['missing_state'] == 1
    assert audit['max_m'] == .5 and audit['over_15cm'] == 2
    assert audit['trusted']['samples'] == audit['trusted']['over_15cm'] == 1
    assert audit['trusted']['max_m'] == .20
    assert audit['first_over_15cm'] == dict(elapsed_s=.5, status='NORMAL', trusted=True)
    rows['state'].append([4.1, 'OBS_DEGRADED', 0, 2, 'true', 'false', 4.])
    audit = localization_audit(rows, 1.5, 4.)
    assert audit['trusted']['samples'] == 2 and audit['normal']['samples'] == 1
    rows['tf'] = []
    assert localization_audit(rows, 1.5, 4.) == {'samples': 0}
    del rows['odom']
    assert localization_audit(rows, 1.5, 4.) is None


def test_passage_timing_requires_fold_before_turn_and_new_ready_before_entry():
    from rmul_avoidance_report import passage_timing
    rows = dict(request=[[0., 5, True, True, .2, False], [.3, 5, True, True, 1., True],
                         [.8, 5, True, True, 1., True]],
                feedback=[[.1, 4, True, True, True, 0.], [.29, 5, False, True, False, 0.],
                          [.31, 5, False, True, False, 2.], [.7, 5, True, True, True, 0.]],
                passage=[[.8, 3, 4, -1, True, True, False]])
    event, = passage_timing(rows)
    assert event['ordered'] and event['fold_s'] == .29 and event['turn_s'] == .31
    assert (event['lane'], event['direction']) == (4, -1)
    rows['request'][2:2] = [[.4, 5, True, True, .6, False], [.5, 5, True, True, 1., True]]
    assert not passage_timing(rows)[0]['ordered']
    rows['feedback'].insert(3, [.48, 5, False, True, False, 0.])
    retry, = passage_timing(rows)
    assert retry['ordered'] and retry['turn_authorizations'] == 2
    # A READY still within the age limit belongs to the previous authorization.
    rows['request'][-1][0] = rows['passage'][0][0] = .55
    rows['feedback'][-1][0] = .39
    assert not passage_timing(rows)[0]['ordered']
    rows['request'][-1][0] = rows['passage'][0][0] = .8
    rows['feedback'][-1][0] = .7
    rows['feedback'][1][0] = .05
    assert not passage_timing(rows)[0]['ordered']
    rows['feedback'][1][0] = .29
    rows['feedback'][1][-1] = .1
    assert not passage_timing(rows)[0]['ordered']
    rows['feedback'][1][-1] = 0.
    rows['feedback'].pop()
    assert not passage_timing(rows)[0]['ordered']
    rows['feedback'][1][1] = 4
    assert not passage_timing(rows)[0]['ordered']
    assert not passage_timing(dict(passage=[]))


def test_goal_audit_scores_the_requested_point_and_explains_a_shifted_endpoint():
    from rmul_avoidance_report import goal_audit
    # A path ending 30 cm short and a stop 27 cm before that can still
    # return action status 4 while failing the physical 45 cm condition.
    ego = np.array([[0., 0., 0.], [1., 1.43, 0.], [2., 3., 0.], [3., 4., 0.], [4., 5., 0.]])
    goals = [[0., 2., 0.], [1.1, 3., 0.], [2.1, 4., 0.], [3.1, 5., 0.]]
    results = [[1., 4], [2., 6], [3., 4], [4., 4]]
    plans = [[.5, 'map', [[1., 0.], [1.7, 0.]]], [.2, 'map', [[2., 0.]]],
             [1.3, 'odom', [[1., 0.]]], [2.2, 'map', [[3., 0.]]], [2.5, 'map', []]]
    rows, max_error = goal_audit(ego, plans, goals, results)
    assert max_error == rows[0]['error_m'] == .57
    assert rows[0]['plan_offset_m'] == .3 and rows[0]['distance_to_plan_end_m'] == .27
    assert [r['arrived'] for r in rows] == [False, False, True, True]
    assert rows[1]['status'] == 6
    assert all(r['plan_end_xy'] is None and r['plan_offset_m'] is None and
               r['distance_to_plan_end_m'] is None for r in rows[1:])


def test_path_audit_ignores_trimmed_prefixes_and_goal_and_frame_changes():
    from rmul_avoidance_report import path_audit
    original = [[0., 0.], [0., 0.], [5., 0.]]
    trimmed = [[1., 0.], [2., 0.], [5., 0.]]
    detour = [[1., 0.], [1., .5], [5., 0.]]
    plans = [[.1, 'map', original], [.2, 'map', trimmed], [.3, 'map', detour],
             [.4, 'odom', original], [1.2, 'odom', detour], [1.3, 'odom', []],
             [1.4, 'odom', original], [2.1, 'map', original]]
    report = path_audit(plans, [[0.], [1.]], [[.9, 4], [2., 4]])
    assert report == dict(messages=6, pairs=2, p95_shift_m=.475, shifts_over_40cm=1)
    assert path_audit(plans[:1], [[0.]], [[.9, 4]])['p95_shift_m'] is None


def test_motion_audit_separates_guard_stops_from_speed_changes():
    from rmul_avoidance_report import motion_audit
    rows = dict(raw=[[0., 3., 0.], [.1, 1., 0.], [.2, 2., 0.]],
                safe=[[0., 0., 3.], [.1, 0., 0.], [.2, 1.5, 0.]],
                pitch=[[0., 0., 0.], [.1, .1, -.1], [.2, .2, -.2]],
                passage=[[.1, 2, 0, 1, True, True, False]])
    ego = np.array([[0., 1.83856, 7.76, 0., 2.9], [.2, 2.03856, 7.76, 0., 2.8]])
    rows['avoidance'] = [[0., dict(mode='predictive', reason='yield', elapsed_ms=2.)]]
    audit = motion_audit(rows, ego)
    assert audit['avoidance']['reasons'] == {'yield': 1}
    assert audit['turns_over_45'] == 1 and audit['forward_mps'] == .5
    assert audit['pitch_start_to_mouth_m'] == [1.]
    recorded_lanes = [[1., 7.76, 4., 7.76, .35, 0., 3., 1., 2.]]
    historical = motion_audit(rows, ego, lanes=recorded_lanes)
    assert historical['pitch_start_to_mouth_m'] == [.939]
    assert audit['pitch_episodes'] == [dict(
        start_s=.1, duration_s=.1, distance_m=1., peak_rad=.2, requested=True)]
    rows['passage'][0][4] = False
    vibration = motion_audit(rows, ego)
    assert not vibration['pitch_episodes'][0]['requested']
    assert vibration['pitch_start_to_mouth_m'] == [1.]
    assert audit['command_pairs'] == 3
    assert audit['zeroed_commands'] == audit['speed_changes'] == 1
    rows['safe'].pop()
    unmatched = motion_audit(rows, ego)
    assert 'command_pairs' not in unmatched and 'speed_changes' not in unmatched
    assert unmatched['peak_command_mps'] == 3.


def test_tracking_permutation_occlusion_and_expiry():
    tracker = Tracker()
    for i in range(10):
        t = .05 * i
        readings = [np.array([3.*t, 1.]), np.array([2., -t])]
        tracker.update(t, readings if i % 2 == 0 else readings[::-1])
    first, second = tracker.tracks
    np.testing.assert_allclose(first.velocity, [3., 0.], atol=.10)
    np.testing.assert_allclose(second.velocity, [0., -1.], atol=.10)
    tracker.update(.40, [np.array([8., 8.])])
    assert first.stamp == .45 and len(tracker.tracks) == 2
    tracker.update(.60, [])
    np.testing.assert_allclose(first.forecast(.6), [1.8, 1.], atol=.06)
    assert 0. < first.confidence(.6) < 1.
    tracker.update(.65, [np.array([1.95, 1.])])
    assert tracker.tracks[0].uid == first.uid
    tracker.update(1.80, [])
    assert not tracker.tracks


def test_crossing_and_reversal():
    from cloud_motion import turn_risk
    from predictive_guard import TIMES
    grid = FloorMap(np.zeros((240, 240)), .05, [-6., -6.])
    v, p = np.array([1.45, 0.]), np.zeros(2)
    crossing = Track(1, 0., np.array([.9, 1.8]), np.array([0., -3.]), hits=10,
                     axis=np.array([0., -1.]), cruise=3.)
    paths = (TIMES[1:17, None] * v)[None, ...]
    assert turn_risk(paths, [crossing], [crossing.centre], 0.)[0] > 0.
    tracker = Tracker()
    for i in range(10):
        tracker.update(i * .05, [np.array([.15 * i, 0.])])
    tr = tracker.tracks[0]
    tracker.update(.50, [np.array([1.37, 0.])])
    assert tr.cruise > 2. and tr.axis[0] > .95
    paths = np.stack((TIMES[1:17, None] * [1., 0.], TIMES[1:17, None] * [0., 1.]))
    risk = turn_risk(paths, [tr], [tr.centre], .50)
    assert risk[0] > risk[1]


def test_reacquire_after_turn_without_duplicate_occupancy():
    tracker = Tracker()
    for i in range(9):
        tracker.update(i*.05, [np.array([i*.15, 0.])])
    original = tracker.tracks[0].uid
    tracker.update(.70, [])
    tracker.update(.95, [np.array([1.17, .2])])
    assert [tr.uid for tr in tracker.tracks] == [original]
    np.testing.assert_allclose(tracker.tracks[0].centre, [1.17, .2])
    assert np.linalg.norm(tracker.tracks[0].velocity) < 1.


def test_scoring_requires_detections_before_encounter_and_arrival():
    from rmul_avoidance_report import encounters
    times = np.linspace(1., 2., 51)
    ego = np.column_stack((times, np.zeros((len(times), 2))))
    vehicle = np.column_stack((times, .9 + 2*abs(times-1.5), np.zeros((len(times), 4))))
    detections = [(1.24, 1.28), (1.34, 1.39)]

    def score(observed, status=4):
        event, = encounters(ego, vehicle, observed, [(2., status)])
        return event['passed']

    assert score(detections)
    assert not score([(1.24, 1.28), (1.49, 1.54)])
    assert not score(detections, 5)
    vehicle[25, 4] = 1
    assert not score(detections)


def test_one_measurement_cannot_validate_two_cars_or_repeated_timestamp():
    from rmul_avoidance_report import observations
    obs = {'t': 1., 'frame': 'odom', 'xy': [[1., 0.]]}
    rows = {'tf': [[1., 2., 3., np.pi/2]], 'tracks': [[1.04, obs], [1.05, obs]]}
    cars = [np.array([[1., 2., 4.]]), np.array([[1., 2.3, 4.]])]
    matches, good, total = observations(rows, cars, .5, 2.)
    assert matches == [[(1., 1.04)], []]
    assert good == total == 1


def test_velocity_field_excludes_stationary_and_expired_associations():
    from cloud_motion import velocity_field
    tracker = Tracker()
    for i in range(10):
        tracker.update(i*.05, [np.array([.15*i, 1.]), np.array([3., 1.])])
    moving, wall = tracker.tracks
    sources = velocity_field(tracker.tracks, .45)
    assert set(sources) == {moving.uid}
    assert wall.uid not in sources
    np.testing.assert_allclose(sources[moving.uid].velocity, [3., 0.], atol=.1)
    tracker.update(.65, [])
    hidden = velocity_field(tracker.tracks, .65)[moving.uid]
    assert hidden.centre[0] > sources[moving.uid].centre[0] + .5
    assert 0 < hidden.confidence < sources[moving.uid].confidence
    tracker.update(1.05, [])
    assert tracker.tracks and not velocity_field(tracker.tracks, 1.05)
    # Expired ID association must not block an empty corridor.
    grid = FloorMap(np.zeros((240, 240)), .05, [-6., -6.])
    v = np.array([3., 0.])
    from predictive_guard import PredictiveGuard
    command, info = PredictiveGuard().choose(
        v, np.array([0., 1.]), tracker.tracks, grid, 1.05, v, v, scan_stamp=1.05)
    np.testing.assert_array_equal(command, v)
    assert info["reason"] == "clear"


def test_current_scan_empty_clears_rviz_markers():
    from types import SimpleNamespace
    from std_msgs.msg import Header
    from visualization_msgs.msg import Marker
    from cloud_avoidance import CloudAvoidance
    output = []
    node = SimpleNamespace(markers=SimpleNamespace(publish=output.append))
    track = dict(id=42, p=[1., 2.], v=[1., 0.], confidence=1., age=0., moving=True)
    CloudAvoidance.draw(node, Header(frame_id='odom'), [track])
    assert [m.action for m in output[-1].markers] == [Marker.DELETEALL, Marker.ADD, Marker.ADD]
    for targets in ([dict(track, age=.05)], []):
        CloudAvoidance.draw(node, Header(frame_id='odom'), targets)
        assert [m.action for m in output[-1].markers] == [Marker.DELETEALL]


def test_velocity_after_blind_sector_and_abrupt_reversal():
    tracker = Tracker()
    for i in range(10):
        tracker.update(i*.05, [np.array([.15*i, 1.])])
    uid = tracker.tracks[0].uid
    tracker.update(.65, [])
    tracker.update(.80, [np.array([2.4, 1.])])
    tr, = tracker.tracks
    assert tr.uid == uid and tr.velocity[0] > 2.8
    for i, x in enumerate([2.5, 2.55, 2.55, 2.5, 2.4, 2.25]):
        tracker.update(.85+.05*i, [np.array([x, 1.])])
    assert len(tracker.tracks) == 1 and tr.velocity[0] < -2.


def test_field_audit_counts_no_occlusion_as_detection():
    from rmul_avoidance_report import field_audit
    tr = dict(moving=True, p=[1., 0.], v=[1., 0.], age=0.)
    obs = dict(t=1., frame='odom', tracks=[tr, dict(tr, age=.05)])
    rows = {'tf': [[1., 2., 3., np.pi/2]], 'tracks': [[1.04, obs]]}
    car = np.array([[.9, 2., 3.9], [1., 2., 4.], [1.1, 2., 4.1]])
    result = field_audit(rows, [car], .5, 1.5)
    assert result['matched_sources'] == result['visible_sources'] == result['predicted_sources'] == 1
    assert result['velocity_error_median_mps'] == 0.


def test_mobility_counts_dwell_failures_and_overlapping_encounters_once():
    from rmul_avoidance_report import mobility_audit, mobility_summary
    # Unequal sample periods, an inter-goal wait and a failed return leg.
    t = np.array([0., .1, .4, 1., 1.5, 2., 3.])
    x = 1.275 + np.minimum(t, 1.) * 3.
    ego = np.column_stack((t, x, np.full_like(t, 4.425), t*0., [3., 3., 3., 3., 0., 0., 0.]))
    car = ego[:, :3] + [0., 0., 1.]
    goals = [[0., 4.275, 4.425], [2., 1.275, 4.425]]
    spawn = ego[0, 1:3]
    m = mobility_audit(ego, [car, car], goals, [[1., 4], [3., 0]], spawn)
    assert m['planned_m'] == 6. and m['completed_m'] == 3. and m['progress_mps'] == 1.
    assert m['active']['seconds'] == 2. and m['circuit']['seconds'] == 3.
    assert m['active']['fast_s'] == m['active']['sprint_s'] == 1.
    assert m['nearby'] == m['enroute']
    assert m['nearby']['longest_slow_s'] == 1.
    assert m['legs'][1]['travel_m'] == 0. and not m['legs'][1]['arrived']
    empty = mobility_audit(ego, [], goals, [[1., 0], [3., 0]], spawn)
    assert mobility_summary([dict(mobility=empty)])['detour_ratio'] is None
    pooled = mobility_summary([dict(mobility=m), dict(mobility=empty)])
    assert pooled['progress_mps'] == .5 and pooled['active']['sprint_pct'] == 50.
    assert pooled['nearby']['slow_s'] == 1.


def test_receding_fast_car_leaves_a_gap_but_reversal_still_matters():
    from cloud_motion import turn_risk
    from predictive_guard import TIMES
    v = np.array([2., 0.])
    paths = (TIMES[:, None] * v)[None, ...]
    car = Track(1, 0., np.array([3.1, 0.]), np.array([3., 0.]),
                hits=10, axis=np.array([1., 0.]), cruise=3.)
    def risk():
        return turn_risk(paths, [car], [car.centre], 0.)[0]
    receding = risk()
    car.velocity[:] = 0.
    braking = risk()
    car.velocity[0] = -3.
    assert receding < braking <= risk()


def test_same_scan_floor_keeps_low_obstacles_and_recovers_high_returns():
    from scipy.spatial.transform import Rotation
    from cloud_motion import FlatFloor, obstacle_mask
    grid = FloorMap(np.zeros((240, 240)), .05, [-6., -6.])
    mount = [.26, -.08, -2.]
    floor = FlatFloor(dict(link_name='test', xyz=[.1, .1, .21], rpy=mount))
    pose = Rotation.from_euler('z', .7) * Rotation.from_euler('xyz', mount)
    origin = [.1, .1, .33]
    plane = floor.plane(origin, pose.as_quat())
    xy = np.array(list(itertools.product(np.arange(10)*.08, np.arange(10)*.08))) + 1.
    level = np.column_stack([xy, np.full(len(xy), .12)])
    xyz = np.vstack([level, [[1., 1., .16], [1., 1., .32], [1., 1., .45],
                             [1., 1., .56], [np.nan, 1., .30], [np.inf, 1., .2]]])
    original = xyz.copy()
    stats = {}
    mask = obstacle_mask(xyz, grid, plane, stats)
    assert not mask[:len(level)].any()
    assert mask[len(level):].tolist() == [True, True, True, False, False, False]
    np.testing.assert_equal(xyz, original)
    assert stats == dict(floor_support=100, floor_removed=100, floor_recovered=1)
    assert obstacle_mask(level[:49], grid, plane).all()
    line = level.copy()
    line[:, 0] = 1.
    assert obstacle_mask(line, grid, plane).all()
    assert obstacle_mask(level, grid).all()
    assert floor.plane(origin, [0.]*4) is None
    assert floor.plane(origin, [0., np.nan, 0., 1.]) is None
    assert floor.plane(origin, [0., 0., 0., 1.]) is None
    assert floor.plane([0., 0., .71], pose.as_quat()) is None
    assert floor.plane([np.inf, 0., .21], pose.as_quat()) is None


def test_floor_requires_correct_frames_and_exact_stamp_and_resets():
    from collections import deque
    from types import SimpleNamespace
    from unittest.mock import Mock
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2, PointField
    from cloud_motion import FlatFloor
    from cloud_avoidance import CloudAvoidance
    from predictive_guard import PredictiveGuard
    node = object.__new__(CloudAvoidance)
    node.planes = deque(maxlen=6)
    node.floor = FlatFloor(dict(link_name='test', xyz=[0., 0., .2], rpy=[0.]*3))
    node.guard = PredictiveGuard()
    node.terrain_heights = node.committed = False
    node.trusted = True
    node.reset()
    node.motion, node.markers, node.report = Mock(), Mock(), Mock()
    node.markers.get_subscription_count.return_value = 0
    node.report.get_subscription_count.return_value = 0
    node.position, node.pose_stamp = np.zeros(2), 1.
    node.epoch = 1
    node.transform = (0., 0., 0.)
    node.field = FloorMap(np.zeros((240, 240)), .05, [-6., -6.])
    msg = Odometry()
    msg.header.stamp.sec = 1
    msg.header.frame_id = 'odom'
    msg.pose.pose.position.z = .3
    msg.pose.pose.orientation.w = 1.
    node.on_lidar(msg)
    assert not node.planes
    msg.child_frame_id = 'test'
    msg.header.stamp.nanosec = 1
    node.on_lidar(msg)
    cloud = PointCloud2()
    cloud.header.frame_id = 'odom'
    cloud.header.stamp.sec = 1
    cloud.fields = [PointField(name=k, offset=4*i, count=1, datatype=7) for i, k in enumerate('xyz')]
    cloud.point_step, cloud.row_step = 12, 1200
    cloud.width, cloud.height = 100, 1
    cloud.data = np.array(list(itertools.product(np.arange(10)*.08+1, np.arange(10)*.08+1,
                                                [.1])), dtype='<f4').tobytes()
    node.on_cloud(cloud)
    assert not node.scan_stats['floor_matched']
    cloud.header.stamp.nanosec = 1
    node.on_cloud(cloud)
    assert node.scan_stats['floor_matched'] and node.scan_stats['floor_removed'] == 100
    node.on_passage(SimpleNamespace(committed=True, under_beam=False))
    node.on_lidar(msg)
    assert not node.planes
    node.on_passage(SimpleNamespace(committed=False, under_beam=False))
    node.on_lidar(msg)
    node.reset()
    assert not node.planes


def test_minco_observes_confirmed_stops_and_reversals_without_static_wall_echoes():
    from cloud_motion import velocity_field
    cells = np.zeros((160, 160))
    cells[:, 0] = 1.
    grid = FloorMap(cells, .05, [0., 0.])
    wall = Track(1, 1., np.array([.32, 1.]), np.zeros(2), hits=10)
    slowing = Track(2, 1., np.array([.36, 2.]), np.array([.05, .02]), hits=3, cruise=1.)
    stopped = Track(3, 1., np.array([1., 1.]), np.zeros(2), hits=5)
    single = Track(4, 1., np.array([1., 2.]), np.zeros(2))
    tracks = [wall, slowing, stopped, single]
    assert not velocity_field(tracks, 1.)
    sources = velocity_field(tracks, 1., static_map=grid)
    assert set(sources) == {2, 3}
    np.testing.assert_array_equal(sources[3].centre, stopped.centre)
    assert not velocity_field(tracks, 1.56, static_map=grid)
