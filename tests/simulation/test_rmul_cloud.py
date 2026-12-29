"""Offline LiDAR, field and motion-profile tests. No running simulator required."""
import itertools
from pathlib import Path
import sys

import numpy as np
from PIL import Image
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/bringup/srm27_nav_tools/scripts'))
sys.path.insert(0, str(ROOT / 'src/simulation/srm27_gazebo_simulator'))
sys.path.insert(0, str(ROOT / 'src/simulation/srm27_robot_description'))
from cloud_motion import FloorMap, Tracker, Track, detect, protect
from srm27_gazebo_simulator.obstacles import PROFILES


def field(world='rmul_2027'):
    pgm = ROOT / 'maps' / world / 'simulation/navigation.pgm'
    return FloorMap(np.asarray(Image.open(pgm))[::-1] < 250, .05, [-.5, -.5])


def test_ground_only():
    _check_drive_regions('rmul_2027', 6.3, [1.425, 7.225])
    _check_drive_regions('rmuc_2027', 14., [3.825, 8.025])


def _check_drive_regions(world, midline, spawn):
    grid = field(world)
    vehicles = PROFILES[world]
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


def test_rmuc_inner_passage_slope_sidewalls_match_collision_mesh():
    arena = ROOT / 'maps/rmuc_2027'
    source = yaml.safe_load((arena / 'step_scene.yaml').read_text())
    scene = yaml.safe_load((arena / 'simulation/sim.yaml').read_text())
    assert scene['passage_model'] == source['passage_model']
    assert scene['passage_static_half_width'] == source['passage_static_half_width'] == .385
    triangle = np.dtype([('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attr', '<u2')])
    mesh = np.fromfile(arena / 'simulation/field_collision.stl', dtype=triangle, offset=84)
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
    v = np.array([1.5, 0.])
    np.testing.assert_array_equal(protect(v, p, [], grid, 0., v, v), v)
    front = [Track(1, 0., p + [1.25, .0], np.zeros(2))]
    assert protect(v, p, front, grid, 0., v, v)[0] < v[0]
    np.testing.assert_array_equal(protect(v*0, p, front, grid, 0., v, v), v*0)


def test_preserve_speed_including_blind_sector_and_full_speed_turns():
    grid = FloorMap(np.zeros((240, 240)), .05, [-6., -6.])
    p = np.zeros(2)
    front = Track(1, 0., np.array([1.75, .08]), np.zeros(2), hits=6)
    for speed in (.02, .5, 1.7, 2.8, 3.):
        v = np.array([speed, 0.])
        np.testing.assert_array_equal(protect(v, p, [], grid, 0., v, v), v)
        for now in (0., .32):
            safe = protect(v, p, [front], grid, now, v, v)
            np.testing.assert_allclose(np.linalg.norm(safe), speed, atol=1e-10)
            if speed == 3.:
                assert abs(safe[1]) > .5


def test_ul_bypass_yields_without_creating_new_motion():
    grid = FloorMap(np.zeros((240, 240)), .05, [-6., -6.])
    p = np.zeros(2)
    v = np.array([1.8, 0.])
    cross = Track(1, 0., np.array([1.8, -.6]), np.array([0., 3.]), hits=6,
                  axis=np.array([0., 1.]), cruise=3.)

    def steer(command, now=0., enabled=True):
        return protect(command, p, [cross], grid, now, v, v,
                       scan_stamp=now, yield_on_turn=enabled)

    np.testing.assert_allclose(np.linalg.norm(steer(v, enabled=False)), np.linalg.norm(v))
    np.testing.assert_allclose(np.linalg.norm(steer(v)), .45 * np.linalg.norm(v))
    cross.centre[0] = 1.5
    np.testing.assert_array_equal(steer(v), p)
    np.testing.assert_array_equal(steer(p), p)
    np.testing.assert_array_equal(steer(v, .56), v)


def test_ul_bypass_reversal_risk_is_axis_sign_invariant_and_expires():
    from cloud_motion import crossing_cost, rollout
    cross = Track(1, 0., np.array([1.4, .5]), np.array([0., 2.]),
                  hits=8, axis=np.array([0., 1.]), cruise=3.)
    paths = rollout(np.array([[2., 0.], [0., 0.]]), np.zeros(2))
    risk = crossing_cost(paths, [cross], [cross.centre], 0.)
    assert risk[0] > risk[1] == 0.
    cross.axis *= -1.
    np.testing.assert_allclose(crossing_cost(paths, [cross], [cross.centre], 0.), risk)
    np.testing.assert_array_equal(crossing_cost(paths, [cross], [cross.centre], .56), [0., 0.])


def test_ul_bypass_does_not_shortcut_a_receding_vehicle_at_the_supply_entrance():
    # Measured before the slow car reversed in the west lane. Its current
    # velocity alone makes the requested sidestep appear clear.
    p = np.array([.83, 5.34])
    v, cmd = np.array([.28, -.27]), np.array([1., 0.])
    car = Track(1, 0., p + [.64, 1.22], np.array([-.2, 1.]), hits=15, cruise=1.02)
    grid = field()
    np.testing.assert_array_equal(protect(cmd, p, [car], grid, .02, v, cmd), cmd)
    safe = protect(cmd, p, [car], grid, .02, v, cmd, yield_on_turn=True)
    assert safe[0] < .4 and safe[1] < 0.


def test_ul_bypass_leaves_room_to_brake_before_the_fast_car_can_return():
    # The south bend looks clear if a lateral command can be held for the
    # whole horizon. A replan can cut that manoeuvre short inside traffic.
    p = np.array([2.14, 3.22])
    v, cmd = np.array([-.58, -.11]), np.array([.06, -1.97])
    car = Track(2, 0., p + [1.33, -1.29], np.array([3.02, -.38]),
                hits=16, axis=np.array([-.994, .109]), cruise=3.04)
    safe = protect(cmd, p, [car], field(), .02, v, np.array([-.74, -.16]), yield_on_turn=True)
    assert np.linalg.norm(safe) < 1. and safe[1] > -.4


def test_ul_bypass_anticipates_return_before_entering_the_south_bend():
    # The other car is still heading away at 3 m/s. Driving straight through
    # the bend now would put the braking point in its lane during a U-turn.
    p = np.array([1.85, 3.07])
    car = Track(2, 0., p + [3., -1.1], np.array([3., -.06]), hits=18,
                axis=np.array([1., 0.]), cruise=3.)
    cmd = np.array([.72, -2.05])
    safe = protect(cmd, p, [car], field(), .02, np.array([-.86, -.59]),
                   np.array([-.84, -.68]), yield_on_turn=True)
    assert safe[1] > -.60 and np.linalg.norm(safe) < 1.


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
    rows['avoidance'] = [[0., dict(mode='shadow', reason='yield', elapsed_ms=2.)]]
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
    from cloud_motion import turn_risk, rollout
    grid = FloorMap(np.zeros((240, 240)), .05, [-6., -6.])
    v, p = np.array([1.45, 0.]), np.zeros(2)
    crossing = Track(1, 0., np.array([.9, 1.8]), np.array([0., -3.]), hits=10)
    safe = protect(v, p, [crossing], grid, 0., v, v)
    assert np.linalg.norm(v - safe) > .35
    tracker = Tracker()
    for i in range(10):
        tracker.update(i * .05, [np.array([.15 * i, 0.])])
    tr = tracker.tracks[0]
    tracker.update(.50, [np.array([1.37, 0.])])
    assert tr.cruise > 2. and tr.axis[0] > .95
    paths = rollout(np.array([[1., 0.], [0., 1.]]), np.zeros(2))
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
    np.testing.assert_array_equal(protect(v, np.array([0., 1.]), tracker.tracks,
                                          grid, 1.05, v, v, scan_stamp=1.05), v)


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
    from cloud_motion import turn_risk, rollout
    v = np.array([2., 0.])
    paths = rollout(v[None, :], v)
    car = Track(1, 0., np.array([3.1, 0.]), np.array([3., 0.]),
                hits=10, axis=np.array([1., 0.]), cruise=3.)
    def risk():
        return turn_risk(paths, [car], [car.centre], 0.)[0]
    receding = risk()
    car.velocity[:] = 0.
    braking = risk()
    car.velocity[0] = -3.
    assert receding < braking <= risk()


def test_blind_reversal_is_soft_and_expires_without_stale_occupancy():
    from cloud_motion import rollout
    # West corridor, approaching the last visible location of a receding
    # vehicle. It can brake and reverse during a gap in the rotating scan.
    grid = field()
    position = np.array([1.89, 4.66])
    velocity = np.array([1.7, 2.2])
    command = np.array([1., 2.7])
    car = Track(7, 0., np.array([1.48, 6.68]), np.array([0., 1.36]), hits=8)

    def steer(t):
        return protect(command, position, [car], grid, t, velocity, command, scan_stamp=t)

    np.testing.assert_array_equal(steer(0.), command)
    safe = steer(.24)
    np.testing.assert_allclose(np.linalg.norm(safe), np.linalg.norm(command), atol=1.e-10)
    paths = rollout(np.stack([safe, command]), velocity) + position
    gap = np.linalg.norm(paths - car.centre, axis=-1).min(axis=1)
    assert gap[0] > gap[1] + .15
    np.testing.assert_array_equal(steer(.56), command)
