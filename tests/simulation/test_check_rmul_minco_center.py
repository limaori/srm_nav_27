"""Offline tests for debug-console scoring. No ROS graph or simulator required."""
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_rmul_minco_center as center


def test_shuffled_or_moved_waypoint_cannot_pass():
    assert center.ordered_waypoints([p for p in center.POINTS for _ in range(2)])
    assert not center.ordered_waypoints(list(reversed(center.POINTS)))
    assert not center.ordered_waypoints([[1.04, 4.0]] + center.POINTS[1:])
    assert not center.ordered_waypoints([])


def test_contact_count_separates_incidents_and_avoids_double_count(tmp_path):
    paths = [tmp_path / f'car{i}.csv' for i in (1, 2)]
    for path, samples in zip(paths, ([1.1, 1.12, 1.6, 2.2, 4.1], [1.1, 2.2])):
        path.write_text('t,ego_contact\n' + ''.join(f'{t},1\n' for t in samples))
    stats = center.contact_stats(paths, 1., 2., 4.)
    assert stats == dict(contacts=3, contact_s=.06, post_goal_contact_s=.02)


def test_contact_after_first_arrival_can_delay_stable_arrival():
    active = dict(waypoints=center.POINTS, arrived=True, motion_permit=True, rfid_center=True)
    outside = dict(active, rfid_center=False)
    rows = dict(truth=[[t, 0, 0, 0, 0, 0, 0, 10. + t/1000] for t in (0, 20000)],
                simGameStatus=[[1000, {'game_progress': 4}]],
                nav=[[1100, 2, 'goal', 'id'], [4000, 4, 'goal', 'id']],
                decision=[[3500, active], [4300, active], [4800, outside], [5100, active]],
                avoidance=[[0, {'input': .5, 'output': 0., 't': 12.}],
                           [20, {'input': .5, 'output': .5, 't': 12.02}]],
                mpc=[[2100, {'esdf_build_ms': '4', 'total_control_time_ms': '5'}],
                     [3200, {'esdf_build_ms': '0', 'total_control_time_ms': '1',
                             'planning_result': 'distance field is older than map_timeout'}],
                     [4300, {'esdf_build_ms': '30', 'total_control_time_ms': '31'}]],
                plan=[[1100, center.POINTS]], smooth=[[1200, center.POINTS]],
                planner=[[2100, {'reference_conflict': '1.000000', 'passing_seed': '1.000000'}],
                         [2900, {'reference_conflict': '1', 'passing_seed': '0'}],
                         [4200, {'reference_conflict': '0', 'passing_seed': '0'}]], processes=[])
    stats = center.score(rows, [])
    assert (stats['arrived_s'], stats['goal_s'], stats['stable_s']) == (2.5, 3., 4.1)
    assert stats['guard_s'] == .02
    assert stats['nav_attempts'] == 1
    assert (stats['controller_samples'], stats['map_timeout_samples']) == (2, 1)
    assert (stats['esdf_build_samples'], stats['controller_esdf_p95_ms']) == (1, 4.)
    assert stats['control_p95_ms'] == 4.8
    assert (stats['planner_samples'], stats['conflict_samples'], stats['detour_samples']) == (2, 2, 1)
    assert stats['decision_route'] and stats['plan'] and stats['smooth']
    rows['decision'].append([19900, outside])
    assert center.score(rows, [])['stable_s'] is None


def test_measurement_excludes_previous_route_and_handles_invalid_command():
    rows = dict(truth=[[t, 0, 0, 0, 0, 0, 0, t / 1000] for t in (0, 5000)],
                simGameStatus=[[1000, {'game_progress': 4}]], nav=[],
                decision=[[900, dict(waypoints=[[0., 0.]])], [1200, dict(waypoints=center.POINTS)],
                          [1250, dict(waypoints=center.POINTS[1:])]],
                avoidance=[[0, {'input': None, 'output': 0., 't': 1., 'decision_ms': None}],
                           [20, {'input': .5, 'output': .5, 't': 1.02}]],
                plan=[], smooth=[], planner=[], processes=[])
    status = center.score(rows, [])
    assert status['decision_route'] and status['stable_s'] is None
    assert status['guard_s'] == 0. and status['guard_p95_ms'] is None
    rows['decision'].append([1400, dict(waypoints=center.POINTS[::-1])])
    assert not center.score(rows, [])['decision_route']


def test_restore_only_trial_csv_files(tmp_path, monkeypatch):
    monkeypatch.setattr(center, 'CONTACTS', tmp_path)
    original = tmp_path / 'random_obstacle_legacy_1.csv'
    new = tmp_path / 'random_obstacle_legacy_2.csv'
    other = tmp_path / 'other.csv'
    for path in (original, new, other):
        path.write_bytes(b'updated')
    center.restore_contacts({original: b'original'})
    assert original.read_bytes() == b'original'
    assert other.read_bytes() == b'updated'
    assert not new.exists()


def test_physical_stops_exclude_brief_pauses_and_terminal_dwell():
    truth = [[0, x, 0, 0, 0, 0, 0, i / 10] for i, x in
             enumerate([0., .2, .2, .2, .4, .4, .4, .4, .4, .6, .6, .6, .6, .6, .6])]
    assert center.motion_stats(truth, 0., .9) == dict(
        path_m=.6, stopped_s=.4, longest_low_speed_s=.4)


@pytest.mark.parametrize('session', [None, 'referee'])
def test_missing_referee_or_stale_reports_cannot_score(tmp_path, monkeypatch, session):
    monkeypatch.setattr(center, 'CONTACTS', tmp_path)
    monkeypatch.setattr(center, 'check_idle', lambda: None)
    monkeypatch.setattr(center, 'collect', lambda *_: {})
    paths = [tmp_path / f'random_obstacle_legacy_{n}.csv' for n in range(1, 6)]
    for path in paths:
        path.write_bytes(b'original')
    calls = []

    def api(name, body=None):
        calls.append(name)
        if name == 'launch/start':
            assert body['rviz'] and not body['gazebo_gui'] and not body['record_bag']
            paths[0].write_bytes(b'changed')
        return dict(started_at=123, ul_session=session, state='running', command='--no-gui')

    monkeypatch.setattr(center, 'api', api)
    with pytest.raises(RuntimeError, match='Missing new contact' if session else 'referee'):
        center.run(True, 18.)
    assert calls == ['launch/start', 'launch/status', 'launch/stop']
    assert all(path.read_bytes() == b'original' for path in paths)


def test_trial_reports_effective_profile_and_seed(tmp_path, monkeypatch):
    monkeypatch.setattr(center, 'CONTACTS', tmp_path)
    monkeypatch.setattr(center, 'check_idle', lambda: None)
    monkeypatch.setattr(center, 'collect', lambda *_: {})
    monkeypatch.setattr(center, 'score', lambda rows, files: dict(vehicles=len(files)))

    def api(name, body=None):
        if name == 'launch/start':
            assert body['dynamic_obstacles'] and body['obstacle_profile'] == 'stop_go'
            assert body['obstacle_seed'] == 0
            for i in range(1, 6):
                (tmp_path / f'random_obstacle_legacy_{i}.csv').write_text('data')
        return dict(started_at=123, ul_session='referee', state='running', command='--no-gui',
                    config=body)

    monkeypatch.setattr(center, 'api', api)
    assert center.run(True, 18., 'stop_go', 0) == dict(
        vehicles=5, obstacle_profile='stop_go', obstacle_seed=0)
    assert not list(tmp_path.glob('*.csv'))
    with pytest.raises(ValueError):
        center.run(False, 18., 'wander')


@pytest.mark.parametrize('state', ['idle', 'stopped', 'recording', 'starting', 'stopping', 'error'])
def test_idle_console_accepts_completed_recording_only(monkeypatch, state):
    monkeypatch.setattr(center, 'processes', lambda: set())
    monkeypatch.setattr(center, 'api', lambda name: dict(
        state=state if name == 'record/status' else 'stopped'))
    if state in ('idle', 'stopped'):
        center.check_idle()
    else:
        with pytest.raises(RuntimeError, match='Stop the existing'):
            center.check_idle()
