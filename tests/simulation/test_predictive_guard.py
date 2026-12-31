"""Offline safety, timing, fallback and integration checks for cloud_avoidance."""
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/bringup/srm27_nav_tools/scripts'))
from cloud_motion import FloorMap, Track, Tracker
from predictive_guard import PredictiveGuard, TIMES, reference, swept, travel, wall_clearance
from compare_predictive_guard import scenarios, trial


P = np.zeros(2)
V = np.array([2., 0.])
GRID = FloorMap(np.zeros((300, 300)), .05, [-7.5, -7.5])


def car(x, y=0., vx=0., vy=0., uid=1, hits=10, stamp=0.):
    velocity = np.array([vx, vy], float)
    speed = np.linalg.norm(velocity)
    return Track(uid, stamp, np.array([x, y], float), velocity, hits=hits,
                 axis=velocity/speed if speed > 1.35 else None, cruise=speed)


def pick(*vehicles, cmd=V, vel=V, grid=GRID, guard=None, now=0., scan=0., yielding=False):
    guard = guard or PredictiveGuard()
    out, info = guard.choose(cmd, P, vehicles, grid, now, vel, V,
                             scan_stamp=scan, yield_on_turn=yielding)
    json.dumps(info, allow_nan=False)
    assert np.isfinite(out).all()
    assert np.linalg.norm(out) <= np.linalg.norm(cmd) + 1.e-8
    return out, info


def test_subsample_crossing_tangency_and_overlap():
    paths = np.array([[[-1., 0.], [1., 0.]], [[-1., 2.], [1., 2.]]])
    obs = np.broadcast_to([[0., 0.], [0., .25], [-1., 0.], [0., 4.]], (2, 4, 2))
    gaps, ttc = swept(paths, obs, np.full((2, 4), .25))
    np.testing.assert_allclose(gaps[0, 0], [-.25, 0., -.25, 3.75])
    np.testing.assert_allclose(ttc, [.01875, .025, 0., np.inf])
    assert gaps[1].min() > 0.
    _, stopped = swept(paths*0, obs, np.full((2, 4), .25))
    assert stopped[0] == 0. and math.isinf(stopped[-1])


def test_lag_brake_and_grid_sweep():
    paths, stopping, end = travel(np.stack([V, P]), V, .05, 5.)
    np.testing.assert_allclose(paths[:, 1, 0], [.10, .10])
    np.testing.assert_allclose(stopping[:, -1, 0], [.70, .50])
    np.testing.assert_allclose(end, [.55, .45])
    # The previous output is still accelerating the chassis for 50 ms.
    # At .5 m/s after the lag it takes another .10 s to brake at 5 m/s².
    motion, brake, _ = travel(np.stack([V, P]), P, .05, 5., previous=V, accel=10.)
    np.testing.assert_allclose(motion[:, 1, 0], [.0125, .0125])
    np.testing.assert_allclose(brake[:, -1, 0], [.3375, .0375])
    cells = np.zeros((100, 100))
    cells[50, 51] = 1
    grid = FloorMap(cells, .05, [-2.5, -2.5])
    assert wall_clearance(grid, P, np.array([[[0., 0.], [.2, 0.]]]))[0] == 0.


def test_return_from_sidestep_checks_wall_before_releasing_command():
    # A distant receding track leaves the requested direction clear, but
    # the current lateral velocity still carries the chassis into the wall.
    cells = np.zeros((100, 100))
    cells[65:, :] = 1
    grid = FloorMap(cells, .05, [-2.5, -2.5])
    velocity = np.array([.15, 1.45])
    request = np.array([2.4, 0.])
    guard = PredictiveGuard()
    out, info = guard.choose(request, P, [car(-2., -1., -1.)], grid, 0.,
                             velocity, velocity, scan_stamp=0.)
    assert info['gap'] > 0. and info['brake_gap'] > 0.
    assert not np.array_equal(out, request)
    paths, stop, _ = travel(np.array([request, out]), velocity, guard.delay, guard.brake,
                            guard.reaction, velocity, guard.accel)
    margin = guard.clearance + grid.resolution*(math.sqrt(.5) + .25)
    room = np.minimum(wall_clearance(grid, P, stop), wall_clearance(grid, P, paths[:, :7]))
    assert room[0] < margin <= room[1]


def test_mpc_index_timing_and_bad_reference_fallback():
    points = np.arange(31)[:, None]*.02*V
    nominal = TIMES[:, None]*V
    good = reference(points, 2., 2.06, .06*V, .02, nominal)
    np.testing.assert_allclose(good, nominal[:11], atol=1.e-9)
    for data, age in [(points, .15), (points, -.05), (points+4., 0.),
                      (points[:3], 0.), (points*10, 0.), (points*np.nan, 0.)]:
        assert reference(data, 2., 2.+age, P, .02, nominal) is None
    g = PredictiveGuard()
    curve = points.copy()
    curve[:, 1] = (np.arange(31)*.02)**2 * 1.5
    g.predict(curve, 0.)
    g.predict(points, -.1)
    obj = car(1.22, 1.11)
    free, _ = pick(obj)
    np.testing.assert_array_equal(free, V)
    out, info = pick(obj, guard=g)
    assert info['mpc'] and 0. < info['ttc'] < .61
    assert out[0] < V[0] and info['selected_gap'] >= 0.


def test_safe_crossing_and_stop_command_remain_unchanged():
    for cars in ([], [car(1.6, -.5, 0., 3.)], [car(3., 0., 3.)], [car(1., 1.3)]):
        np.testing.assert_array_equal(pick(*cars)[0], V)
    for cmd in (P, .01*V):
        out, info = pick(car(.8, 0., -2.), cmd=cmd)
        np.testing.assert_array_equal(out, cmd)
        assert info['reason'] == 'upstream'


def test_coincident_arrivals_yield_and_leader_following():
    for obj, reason in [(car(2., -2., 0., 2.), 'yield'), (car(2., 0., .7), 'follow')]:
        out, info = pick(obj)
        assert 0. < out[0] < V[0] and out[1] == 0.
        assert info['ttc'] is not None and info['selected_gap'] >= 0.
        assert info['reason'] == reason


def test_oncoming_side_stable_and_reset():
    g = PredictiveGuard()
    choices = []
    for i in range(5):
        tr = car(3.6, (-1)**i*.008, -2., stamp=i*.02)
        out, info = pick(tr, now=tr.stamp, scan=tr.stamp, guard=g)
        assert info['reason'] == 'sidestep' and info['selected_gap'] >= 0.
        choices.append(np.sign(out[1]))
    assert len(set(choices)) == 1
    g.observe([tr])
    g.predict(np.ones((4, 2)), .1)
    g.reset()
    assert not g.filters and g.prediction is None and g.side == g.target == 0
    np.testing.assert_array_equal(g.previous, P)


def test_blind_target_expires_and_cannot_cancel_current_observation():
    obj = car(1.5, 0., 2.)
    out, info = pick(obj, scan=.2, now=.2)
    assert out[0] < V[0] and info['age'] == .2
    np.testing.assert_array_equal(pick(obj, scan=.56, now=.56)[0], V)
    for objects in ([car(1.75), car(2., 3., uid=2)], [car(2., 3., uid=2), car(1.75)]):
        out, info = pick(*objects)
        assert info['target'] == 1 and out[0] < V[0]
    assert pick(car(1.75, hits=1))[0][0] < V[0]


def test_no_feasible_motion_and_load_limits():
    grid = FloorMap(np.ones((20, 20)), .05, [-.5, -.5])
    out, info = pick(car(1.), grid=grid)
    assert info['reason'] == 'map'
    np.testing.assert_array_equal(out, P)
    out, info = pick(*[car(1., uid=i) for i in range(17)])
    assert info['reason'] == 'overload'
    np.testing.assert_array_equal(out, P)
    g = PredictiveGuard(brake=1.)
    assert pick(car(1.), guard=g)[1]['reason'] == 'horizon'
    assert pick(car(1.), vel=np.array([np.nan, 0.]))[1]['reason'] == 'invalid'
    for kwargs in (dict(delay=-.1), dict(dt=0.), dict(brake=math.nan)):
        with pytest.raises(ValueError):
            PredictiveGuard(**kwargs)


def test_kalman_reversal_does_not_extrapolate_stale_heading():
    tracker = Tracker()
    g = PredictiveGuard()
    for i in range(16):
        tracker.update(.05*i, [np.array([2., .14*min(i, 20-i)])])
        g.observe(tracker.tracks)
    assert len(g.filters) == 1
    obj = tracker.tracks[0]
    future, radii, confidence, speeds = g.obstacles([obj], P, obj.stamp)
    assert speeds[0, 1] < -1. and future[-1, 0, 1] < 0.
    assert 0. < confidence[0] < 1. and radii[-1, 0] > radii[0, 0]
    g.observe([])
    assert not g.filters


def test_ros_command_gates_without_a_running_node():
    pytest.importorskip('rclpy')
    from cloud_avoidance import CloudAvoidance
    from geometry_msgs.msg import Twist
    node = object.__new__(CloudAvoidance)
    node.guard = PredictiveGuard()
    node.planes = []
    node.output, node.status = Mock(), Mock()
    node.status.get_subscription_count.return_value = 1
    node.get_clock = Mock()
    node.get_clock.return_value.now.return_value.nanoseconds = 10**9
    node.epoch, node.trusted, node.committed = 0, True, False
    node.goal_tolerance = .4
    node.yield_on_turn = False
    node.field, node.transform = GRID, (0., 0., 0.)
    node.reset()
    node.position, node.pose_stamp, node.scan_stamp = P, 1., 1.
    node.tracker.tracks = [car(2., -2., 0., 2., stamp=1.)]
    node.guard.observe(node.tracker.tracks)

    def command():
        msg = Twist()
        msg.linear.x, msg.angular.z = 2., -.8
        node.on_command(msg)
        return node.output.publish.call_args.args[0], json.loads(node.status.publish.call_args.args[0].data)

    with patch('cloud_avoidance.time.monotonic', return_value=0.):
        out, info = command()
        assert out.angular.z == -.8 and out.linear.x < 2.
    node.on_passage(SimpleNamespace(committed=False, under_beam=True))
    out, info = command()
    assert out.linear.x == 2. and out.angular.z == -.8 and info['reason'] == 'passage'
    for key, reason in [('scan_stamp', 'scan'), ('pose_stamp', 'pose')]:
        setattr(node, key, .74)
        out, info = command()
        assert out.linear.x == out.angular.z == 0. and info['reason'] == reason
        setattr(node, key, 1.)
    node.on_passage(SimpleNamespace(committed=False, under_beam=False))
    with patch('cloud_avoidance.time.monotonic', side_effect=[0., .021, .022]):
        out, info = command()
        assert out.linear.x == 0. and info['reason'] == 'deadline'
    node.output.reset_mock()
    with patch.object(node.guard, 'choose', side_effect=ValueError('bad prediction')), \
            patch.object(node, 'get_logger', return_value=Mock()):
        out, info = command()
    assert node.output.publish.call_count == 1
    assert out.linear.x == out.linear.y == 0. and info['reason'] == 'error'
    node.transform = (1., 2., math.pi/2)
    node.endpoint = (1., 'map', np.array([1., 3.]))
    np.testing.assert_allclose(node.goal_odom(1.), [1., 0.], atol=1.e-8)
    assert node.goal_odom(3.1) is None
    node.on_epoch(SimpleNamespace(data=2))
    assert not node.guard.filters and node.position is None
    node.on_state(SimpleNamespace(data='pose_trusted=false;tf_frozen=true'))
    assert command()[1]['reason'] == 'localization'


def test_terminal_braking_respects_recent_crossing_only_near_goal():
    g = PredictiveGuard()
    for k in range(30):
        obj = car(1., 1.3*math.sin(.22*k), 0., 2.4, stamp=k*.05)
        g.observe([obj])
    stops = np.array([[[.35, 0.]], [[-.15, 0.]], [[.45, 0.]], [[.05, 0.]]])
    assert g.parking_gap([obj], P, stops, None, .4) is None
    assert g.parking_gap([obj], P, stops, np.array([2., 0.]), .4) is None
    values, blocked = g.parking_gap([obj], P, stops, np.array([.65, 0.]), .4)
    assert blocked
    assert values[0] < 0. and values[1] > .25 and values[2] < 0.
    assert values[3] > 0. and math.isfinite(values[3])
    g.observe([])
    assert not g.history


def test_departed_car_releases_parking_lane_but_not_during_braking_or_reversal():
    g = PredictiveGuard()
    stops = np.array([[[.5, 0.]]])
    goal = np.array([.6, 0.])
    for k in range(65):
        obj = car(.6-.09*k, 0., -1.8, stamp=k*.05)
        g.observe([obj])
        if k in (20, 60):
            assert g.parking_gap([obj], P, stops, goal, .1)[1]
    assert g.parking_gap([obj], P, stops, goal, .1) is None
    for vx in (-.2, 1.8):
        obj.velocity[0] = vx
        assert g.parking_gap([obj], P, stops, goal, .1)[1]


def test_profiles_follow_vehicle_and_mpc():
    pytest.importorskip('rclpy')
    from cloud_avoidance import guard_profile
    config = ROOT / 'src/bringup/srm27_nav_bringup/config'
    sim = guard_profile(config / 'simulation/nav2_params_srm_fakeyaw.yaml', 'dongshao', 'normal',
                        True, ROOT / 'maps/rmul_2027/simulation/sim.yaml')
    assert sim['prediction_dt'] == .02 and sim['envelope_radius'] == .433
    assert sim['actuation_delay'] + sim['reaction_margin'] == pytest.approx(.15)
    assert sim['static_clearance'] == pytest.approx(.448)
    assert sim['drive_acceleration'] == 10.
    assert sim['floor_lidar']['link_name'] == 'front_mid360'
    override = guard_profile(config / 'simulation/nav2_params_srm_fakeyaw.yaml', 'dongshao', 'normal',
                             True, ROOT / 'maps/rmul_slalom/simulation/sim.yaml')
    assert override['goal_tolerance'] == pytest.approx(.18)
    assert override['floor_lidar'] is None
    real = guard_profile(config / 'real/nav2_params_srm_minco_fakeyaw.yaml', 'dongshao', 'normal', False)
    assert real['static_clearance'] == pytest.approx(.3646) and real['envelope_radius'] == .35
    assert real['drive_acceleration'] == 10.
    assert real['floor_lidar'] is None
    for name, expected in [('slow', 2.5), ('tdt_first_run', 1.)]:
        override = guard_profile(config / 'real/nav2_params_srm_minco_fakeyaw.yaml', 'dongshao',
                                 'normal', False,
                                 speed_limits=config / f'real/current/speed_limits_{name}.yaml')
        assert override['drive_acceleration'] == expected


@pytest.mark.parametrize('name', scenarios(0.).keys())
@pytest.mark.parametrize('yielding', [False, True])
def test_closed_loop(name, yielding):
    result = trial(name, yield_on_turn=yielding)
    assert result['arrived'] and result['gap'] > .05, result
    if name == 'oncoming':
        assert result['stops'] == 0, result
    if name in ('clear', 'offset', 'crossing', 'blind', 'narrow', 'multiple'):
        assert result['offset'] <= .30 and result['turns'] <= 2, result


@pytest.mark.parametrize('lane,expected', [(.10, False), (.55, True)])
@pytest.mark.parametrize('yielding', [False, True])
def test_terminal_shuttle_waits_or_holds_for_two_seconds(lane, expected, yielding):
    from replay_guard_arrival import approach, score
    t = np.arange(290)*.05
    cars = np.column_stack((t, np.full(len(t), lane), 1.7*np.sin(1.8*t)))
    frames = [dict(t=row[0], xy=[row[1:]], epoch=0, frame='odom') for row in cars]
    trace, arrival, turns, waits = approach(frames, 3., np.array([-1.25, 0.]),
                                           P, GRID, yielding)
    result = score(trace, arrival, [cars], P)
    assert result['complete'] and result['held'] is expected
    assert result['approach_gap_m'] > .10 and turns == 0
    if expected:
        assert result['hold_gap_m'] > .10
        truncated = score(trace[:-2], arrival, [cars], P)
        assert not truncated['complete'] and truncated['held'] is None
        assert truncated['hold_gap_m'] is None
    else:
        assert arrival is None and waits > 80
        assert result['length_m'] < .7 and np.linalg.norm(trace[-1, 1:]) > .4


def test_capture_replay_only_pairs_complete_streams(tmp_path):
    from compare_predictive_guard import replay
    stream = tmp_path / 'capture.jsonl'
    rows = [['pose', 0., 3., 0., 0., 0., 1., 0., 0.],
            ['map', 0., 1.425, 7.225, 0., 1.],
            ['tracks', 0., dict(epoch=0, t=3., xy=[])],
            ['plan', 0., 3., 'map', [6.30, 4.30]],
            ['in', .001, 1., 0.], ['out', .002, 1., 0.]]
    stream.write_text(''.join(json.dumps(row)+'\n' for row in rows))
    report = replay(stream)
    assert report['goal_frames'] == 1 and report['pairs'] == 1
    assert report['recorded'] == report['predictive']
    stream.write_text(''.join(json.dumps(row)+'\n' for row in rows[:-1]))
    with pytest.raises(ValueError, match='unpaired'):
        replay(stream)


def test_stationary_shortcut_preserves_all_swept_gaps():
    rng = np.random.default_rng(2700)
    paths = rng.normal(size=(60, 31, 2))
    centres = rng.normal(size=(9, 2))
    for radii in (np.asarray(.84), rng.uniform(.7, 1.2, len(centres))):
        gap, contact = swept(paths, centres, radii, contact=False)
        full, _ = swept(paths, np.broadcast_to(centres, (31, 9, 2)), np.broadcast_to(radii, (31, 9)))
        assert contact is None
        np.testing.assert_array_equal(gap, full)


def test_diagnostics_have_input_sizes_and_finite_stage_times():
    _, info = pick(car(2., -2., 0., 2.), car(3., uid=2, hits=1), yielding=True)
    assert (info['nearby'], info['blind'], info['rollouts'], info['trajectory_points']) == (2, 1, 60, 31)
    for field in ('rollout_ms', 'predict_ms', 'sweep_ms', 'static_ms', 'preference_ms', 'parking_ms'):
        assert math.isfinite(info[field]) and info[field] >= 0.


def test_supervisor_accepts_only_fresh_trajectories_for_the_active_route():
    pytest.importorskip('rclpy')
    from cloud_avoidance import CloudAvoidance
    from nav_msgs.msg import Path as Plan
    from geometry_msgs.msg import PoseStamped
    from srm27_minco_interfaces.msg import MincoPathRequest, MincoTrajectory
    node = object.__new__(CloudAvoidance)
    node.guard, node.planes, node.output = PredictiveGuard(), [], Mock()
    node.trusted, node.committed, node.epoch = True, False, 0
    node.floor = None
    node.reset()
    node.position = P
    plan = Plan()
    plan.header.stamp.sec, plan.header.frame_id = 1, 'odom'
    pose = PoseStamped()
    pose.pose.position.x = 2.
    plan.poses.extend([PoseStamped(), pose])
    node.on_plan(plan)
    node.pose_stamp = 4.
    request = MincoPathRequest(path_version=123, goal_epoch=2, path=plan)

    def trajectory():
        msg = MincoTrajectory(path_version=123, goal_epoch=2)
        msg.header.stamp.sec, msg.header.frame_id = 4, 'odom'
        msg.valid_until.sec = 5
        msg.duration = 1.
        msg.t = [0., .5, 1.]
        msg.x, msg.y = [0., 1.5, 2.], [0., 0., 0.]
        msg.vx, msg.vy = [4., 2., 0.], [0., 0., 0.]
        msg.terminal_reason = 'global_goal'
        msg.terminal_is_global_goal = msg.terminal_requires_stop = True
        return msg

    node.on_trajectory(trajectory())
    assert node.active_trajectory(4.) is None
    node.on_request(request)
    node.on_trajectory(trajectory())
    assert node.goal_odom(4.) is None
    for now in (3.96, 4.26):
        assert node.active_trajectory(now) is None
    np.testing.assert_array_equal(node.active_trajectory(4.1)[2][-1], [2., 0.])
    msg = trajectory()
    msg.terminal_reason = 'planning_horizon'
    msg.terminal_is_global_goal = msg.terminal_requires_stop = False
    msg.terminal_speed = 1.
    msg.vx[-1] = 1.
    node.on_trajectory(msg)
    np.testing.assert_array_equal(node.active_trajectory(4.)[2][-1], [2., 0.])
    node.on_trajectory(trajectory())
    # Stale samples and other action sessions must neither steer nor
    # erase a valid trajectory. Changing the request invalidates it immediately.
    for key in ('path_version', 'goal_epoch'):
        msg = trajectory()
        setattr(msg, key, 77)
        msg.x = [0., 1.]
        node.on_trajectory(msg)
        np.testing.assert_array_equal(node.active_trajectory(4.)[2][-1], [2., 0.])
        setattr(request, key, 77)
        node.on_request(request)
        node.on_trajectory(trajectory())
        assert node.active_trajectory(4.) is None
        setattr(request, key, getattr(trajectory(), key))
        node.on_request(request)
        node.on_trajectory(trajectory())
    msg = trajectory()
    msg.header.stamp.sec, msg.header.stamp.nanosec = 3, 900000000
    msg.x = [0., 1.]
    node.on_trajectory(msg)
    node.on_request(request)
    np.testing.assert_array_equal(node.active_trajectory(4.)[2][-1], [2., 0.])
    msg = trajectory()
    msg.valid_until.sec, msg.valid_until.nanosec = 4, 100000000
    node.on_trajectory(msg)
    assert node.active_trajectory(4.12) is None
    for k, v in (('terminal_is_global_goal', False), ('terminal_requires_stop', False),
                 ('x', []), ('y', [0.]), ('x', [0., math.nan, 2.]),
                 ('x', [1., 1.5, 2.]), ('x', [0., 5., 2.]),
                 ('vx', []), ('vy', [0., math.inf, 0.]), ('vx', [3., 1., .5]),
                 ('terminal_speed', .5), ('duration', 3.), ('t', [.1, .5, 1.]),
                 ('t', [0., 0., 1.]), ('t', [0., math.nan, 1.]),
                 ('terminal_reason', 'blocked'), ('terminal_reason', 'map_boundary')):
        node.on_trajectory(trajectory())
        msg = trajectory()
        setattr(msg, k, v)
        node.on_trajectory(msg)
        assert node.active_trajectory(4.) is None
    msg = trajectory()
    msg.header.frame_id = 'map'
    node.on_trajectory(msg)
    assert node.active_trajectory(4.) is None
    node.on_trajectory(trajectory())
    plan.header.stamp.sec = 5
    node.on_plan(plan)
    node.on_request(request)
    assert node.active_trajectory(4.) is None
    node.on_trajectory(trajectory())
    assert node.active_trajectory(4.) is None
    plan.header.stamp.sec = 3
    node.on_plan(plan)
    for key in ('under_beam', 'committed'):
        node.on_request(request)
        node.on_trajectory(trajectory())
        assert node.active_trajectory(4.) is not None
        node.on_passage(SimpleNamespace(under_beam=key == 'under_beam', committed=key == 'committed'))
        node.on_trajectory(trajectory())
        assert node.active_trajectory(4.) is None
        node.on_passage(SimpleNamespace(under_beam=False, committed=False))
        assert node.active_trajectory(4.) is None
    node.on_request(request)
    node.on_trajectory(trajectory())
    node.on_state(SimpleNamespace(data='pose_trusted=false;tf_frozen=true'))
    assert node.active_trajectory(4.) is None
    node.on_trajectory(trajectory())
    node.on_state(SimpleNamespace(data='pose_trusted=true;tf_frozen=false'))
    assert node.active_trajectory(4.) is None


def test_emergency_stop_alternative_cannot_transfer_risk_to_another_track():
    from predictive_guard import _STOP, safer_stops
    times = TIMES[:17]
    paths = np.zeros((_STOP + 1, len(times), 2))
    # The first car will reach the initially stationary robot. A short
    # lateral move away from its path would decrease the predicted overlap.
    paths[0, :, 1] = np.minimum(.25, times)
    measured = np.array([[1.1, 0.], [0., 1.04]])
    radii = np.full((len(times), 2), .85)
    confidence = np.ones(2)

    def safer(vy, blind):
        future = measured + times[:, None, None]*np.array([[-1., 0.], [0., vy]])
        return safer_stops(paths, future, radii, measured, np.array([False, blind]), confidence, .433)

    assert safer(1., False)[0]
    assert not safer(1., False)[_STOP]
    assert not safer(0., False).any()
    # The other target is apparently receding. Its last observation still
    # forbids this manoeuvre if it has vanished from the latest scan.
    assert not safer(1., True).any()


def test_arena_stopped_robot_escapes_only_with_upstream_motion_and_confirmed_track():
    guard = PredictiveGuard(arena=True)
    inbound = car(1.1, vx=-1.)
    out, info = guard.choose(V, P, [inbound], GRID, 0., P, P, scan_stamp=0.)
    assert info['reason'] == 'emergency' and info['extra_escape'] > 0
    assert 0. < np.linalg.norm(out) <= np.linalg.norm(V)
    out, info = guard.choose(P, P, [inbound], GRID, .02, P, out, scan_stamp=0.)
    np.testing.assert_array_equal(out, P)
    assert info['reason'] == 'upstream'
    assert guard.side == guard.target == 0
    for tr in (car(1.1, vx=-1., hits=3), car(1.1, vx=-1., stamp=-.05)):
        _, info = guard.choose(V, P, [tr], GRID, .04, P, P, scan_stamp=0.)
        assert 'extra_escape' not in info


def test_split_power_turn_integrates_real_drive_limit_and_queued_velocity():
    # Along the line (2,0) -> (0,2), power changes sign at (1,1).
    # A reverse from +2 to -2 brakes for .4s then drives for .2s.
    targets = np.array([[-2., 0.], [0., 2.], [2., 0.], [0., 0.]])
    path, stopping, end = travel(targets, V, .05, 5., previous=V, accel=10., split_power=True)
    np.testing.assert_allclose(path[0, 13], [.30, 0.], atol=1.e-12)
    np.testing.assert_allclose(path[0, 17], [-.10, 0.], atol=1.e-12)
    np.testing.assert_allclose(stopping[0, -1], [.50, 0.], atol=1.e-12)
    np.testing.assert_allclose(end[0], .45)
    switched = math.sqrt(2.) / 5.
    expected = (np.array([.10, 0.]) + np.array([1.5, .5])*switched
                + np.array([.5, 1.5])*.5*switched + np.array([0., 2.])*(.60-1.5*switched))
    np.testing.assert_allclose(path[1, 13], expected)
    np.testing.assert_allclose(path[2, :, 0], 2.*TIMES)
    np.testing.assert_allclose(path[3, -1], [.50, 0.])
    # The queued command can switch power before the new one is applied.
    queued, _, _ = travel(targets, np.array([.25, 0.]), .15, 5.,
                          previous=-V, accel=10., split_power=True)
    np.testing.assert_allclose(queued[:, 3, 0], .25*.025 - .05)


def test_serialized_request_only_refreshes_an_identical_valid_route():
    pytest.importorskip('rclpy')
    from cloud_avoidance import CloudAvoidance
    from geometry_msgs.msg import PoseStamped
    from rclpy.serialization import serialize_message
    from srm27_minco_interfaces.msg import MincoPathRequest

    node = object.__new__(CloudAvoidance)
    node.guard, node.planes, node.output = PredictiveGuard(arena=True), [], Mock()
    node.trusted, node.committed, node.epoch = True, False, 0
    node.reset()
    node.position, node.pose_stamp = P, 4.
    msg = MincoPathRequest(path_version=123, goal_epoch=2)
    msg.path.header.frame_id = 'odom'
    msg.path.header.stamp.sec = 4
    msg.path.poses = [PoseStamped(), PoseStamped()]
    msg.path.poses[-1].pose.position.x = 3.
    original = serialize_message(msg)
    node.on_request_bytes(original)
    route = node.route
    assert route is not None
    node.pose_stamp = 4.2
    node.on_request_bytes(original)
    assert node.route is route and node.route_stamp == 4.2
    msg.path.header.stamp.sec = 3
    node.pose_stamp = 4.4
    node.on_request_bytes(serialize_message(msg))
    assert node.route is route and node.route_stamp == 4.2
    msg.path.header.stamp.sec = 4
    msg.path.poses[-1].pose.position.y = 1.
    node.on_request_bytes(serialize_message(msg))
    assert node.route is None and node.request_bytes is None
    node.on_request_bytes(original)
    assert node.route is not None and node.request_bytes == original
    node.trusted = False
    node.on_request_bytes(original)
    assert node.request_bytes is None and node.request is None
    node.trusted = True
    node.on_request_bytes(original)
    node.reset()
    assert node.request_bytes is None and node.route is None


@pytest.mark.parametrize("arena", [True, False])
def test_minco_supervision_preserves_a_safe_mpc_command(arena):
    g = PredictiveGuard(arena=arena, supervise=True)
    assert g.supervise and g.arena == arena
    lateral = car(1.7, 1.4, vx=1.0)
    output, info = g.choose(V, P, [lateral], GRID, 0., V, V, scan_stamp=0.)
    np.testing.assert_array_equal(output, V)
    assert info['reason'] == 'clear' and info['rollouts'] == 11
    assert info['selected_gap'] >= 0.0
    assert not info.get("emergency_escape") and info["selected_index"] == 0


@pytest.mark.parametrize("arena", [True, False])
def test_minco_supervision_brakes_before_attempting_emergency_steering(arena):
    g = PredictiveGuard(arena=arena, supervise=True)
    assert g.supervise and g.arena == arena
    output, info = pick(car(1.94, 0., vx=0.), guard=g)
    assert 0. <= output[0] < V[0] and output[1] == 0.
    assert info['reason'] in ('brake', 'yield')
    assert info['rollouts'] == 11 and info['selected_gap'] >= 0.
    output, info = pick(car(.74, .04, vx=-1.), cmd=P, guard=g)
    np.testing.assert_array_equal(output, P)
    assert info['reason'] == 'upstream'


@pytest.mark.parametrize("arena", [True, False])
def test_minco_supervision_expands_only_when_all_straight_rollouts_fail(arena):
    g = PredictiveGuard(arena=arena, supervise=True)
    assert g.supervise and g.arena == arena
    _, info = pick(car(1.10, .04, vx=-1.35), guard=g)
    assert info.get('emergency_escape')
    assert info['rollouts'] == 74
    assert info['reason'] in ('emergency', 'sidestep')


def test_aligned_prefix_requires_consistent_fresh_predictions_and_keeps_drive_delay():
    from predictive_guard import planned_prefix
    nominal = TIMES[:, None] * V
    t = np.arange(51) * .02
    points = np.stack((2*t, -np.maximum(t-.25, 0.)**2), axis=1)
    ref = reference(points[:31], 0., 0., P, .02, nominal)
    aligned = planned_prefix(nominal, ref, (0., t, points), P, 16)
    np.testing.assert_array_equal(aligned[:7], nominal[:7])
    assert aligned[16, 1] < -.28
    assert planned_prefix(nominal, None, (0., t, points), P, 16) is None
    for plan in (None, (.17, t, points), (0., t[:25], points[:25]),
                 (0., t, points+.4), (0., t, points*np.array([.5, 1.]))):
        assert planned_prefix(nominal, ref, plan, P, 16) is None


def test_aligned_prefix_preserves_braking_and_falls_back_when_blind():
    g = PredictiveGuard(arena=True, supervise=True)
    t = np.arange(51) * .02
    points = np.stack((2.*t, -np.maximum(t-.25, 0.)**2), axis=1)
    g.predict(points[:31], 0.)
    for obj, stamp in ((car(1.55), 0.), (car(1.8, vx=-.7, stamp=-.1), 0.)):
        output, info = g.choose(V, P, [obj], GRID, 0., V, V, scan_stamp=stamp,
                                trajectory=(0., t, points))
        assert output[0] < V[0]
        if obj.stamp != stamp:
            assert not info.get('aligned', False)


def test_unrelated_blind_track_does_not_replace_a_confirmed_bend_by_a_straight_line():
    g = PredictiveGuard(arena=True, supervise=True)
    t = np.arange(51) * .02
    points = np.stack((2.*t, -np.maximum(t-.25, 0.)**2), axis=1)
    g.predict(points[:31], 0.)
    distant = car(0., 4.5, vx=.1, stamp=-.10)
    g.observe([distant])
    output, info = g.choose(V, P, [distant], GRID, 0., V, V, scan_stamp=0.,
                            trajectory=(0., t, points))
    assert info['blind'] == 1 and info['aligned']
    np.testing.assert_array_equal(output, V)


def test_supervision_can_escape_a_pinched_lane_without_a_full_speed_reversal():
    for side in (-1., 1.):
        g = PredictiveGuard(arena=True, supervise=True)
        out, info = pick(car(.95, .6 * side, vx=-1.), vel=P, guard=g)
        assert info['emergency_escape'] and info['stop_gap'] < 0. <= info['selected_gap']
        assert out[0] < 0. and side * out[1] < 0.
        assert 0. < np.linalg.norm(out) < .6 * np.linalg.norm(V)


def test_reduced_speeds_follow_real_bend_after_independent_drive_dynamics():
    from predictive_guard import _RINGS, _STOP, planned_prefix, slowed_prefixes
    paths, braking, _ = travel(_RINGS[:_STOP+1] * 2., V, .05, 4.949, previous=V, split_power=True)
    original, brake_copy = paths.copy(), braking.copy()
    points = np.stack((2.*TIMES, -np.maximum(TIMES-.30, 0.)**2), axis=1)
    prefix = planned_prefix(paths[0], points[:13], (0., TIMES, points), P, 16)
    aligned = slowed_prefixes(paths, prefix, 16)
    assert len(aligned) == _STOP
    np.testing.assert_array_equal(aligned[:, :7], original[:_STOP, :7])
    np.testing.assert_array_equal(paths, original)
    np.testing.assert_array_equal(braking, brake_copy)
    np.testing.assert_array_equal(aligned[0], prefix)
    np.testing.assert_allclose(aligned[5, 16] - aligned[5, 6], points[11] - points[6])
    assert np.all(np.diff(aligned[:, 16, 1]) > 0.)


def test_emergency_reuses_only_the_current_obstacle_prediction():
    guard = PredictiveGuard(arena=True, supervise=True)
    with patch.object(guard, 'obstacles', wraps=guard.obstacles) as predict:
        for step in range(2):
            obj = car(1.10, .04, vx=-1.35, stamp=.05*step)
            _, info = pick(obj, guard=guard, now=.05*step, scan=.05*step)
            assert info['emergency_escape']
            assert predict.call_count == step + 1


def test_emergency_screen_cannot_erase_veto_on_aligned_bend():
    import predictive_guard as module
    guard = PredictiveGuard(arena=True, supervise=True)
    points = TIMES[:, None] * V
    guard.predict(np.arange(31)[:, None] * .02 * V, 0.)
    sweep = module.sweep_paths

    def blocked_on_bend(*args):
        risk, short, braking, full_stop, closest, ttc = sweep(*args)
        if args[-1] is not None:
            risk[:, 14] = -.5
        return risk, short, braking, full_stop, closest, ttc

    with patch.object(module, 'sweep_paths', side_effect=blocked_on_bend):
        out, info = guard.choose(V, P, [car(4.)], GRID, 0., V, V, scan_stamp=0.,
                                 trajectory=(0., TIMES, points))
    assert info['emergency_escape'] and info['aligned']
    assert info['selected_index'] > module._STOP
    assert out[1] != 0.
