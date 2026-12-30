"""Regression fixtures for replay checks. No running ROS nodes or saved local runs needed."""
import json
import math
import sys

import pytest

import audit_rmul_decision as audit


def cycle():
    def frame(t, hp, spin, returning=False, supply=False):
        return [t, dict(hp=hp, max_hp=400, tree='rmul_2027', route='bypass',
                        mode='recover' if returning else 'control', returning=returning,
                        spin_mode=spin, status_valid=True, motion_permit=True, game_progress=4,
                        passage_under_beam=False, rfid_supply=supply, rfid_center=spin == 'ARRIVED_FAST',
                        wz={'ARRIVED_FAST': 8., 'MOVING_SLOW': 2.5, 'RETURN_HOME': 5.}[spin])]
    return dict(mode='sim', decision=[
        frame(0, 400, 'ARRIVED_FAST'), frame(900, 120, 'ARRIVED_FAST'),
        frame(1000, 119, 'RETURN_HOME', True), frame(2000, 119, 'RETURN_HOME', True),
        frame(2500, 379, 'RETURN_HOME', True, True), frame(2600, 380, 'MOVING_SLOW'),
        frame(3400, 400, 'MOVING_SLOW'), frame(4000, 400, 'ARRIVED_FAST')],
        truth=[[0, 5.6, 4.3], [1800, 2., 2.], [2500, 1., 7.], [3400, 3., 2.], [4000, 5.6, 4.3]],
        gimbalRate=[[600, -8.], [800, -8.], [1600, -5.], [1800, -5.],
                    [3300, -2.5], [3500, -2.5]],
        truthVel=[[700, 0., 0., 0., 0., 'gimbal_yaw'],
                  [1700, 0., 0., 0., 0., 'gimbal_yaw'],
                  [3350, 0., 0., 0., 0., 'gimbal_yaw']],
        loc=[[0, 'NORMAL']], nav=[[900, 4]], odom=[[0, 5.6, 4.3]], correction=[[0, 0., 0., 0.]])


def test_route_identity_and_legacy_status():
    data = cycle()
    assert audit.audit(data)['nav']['succeeded'] == 1
    action = 'navigate_through_poses'
    data['nav'] = [[0, 2, action, 'a'], [1, 4, action, 'a'], [2, 4, action, 'a'],
                   [3, 2, action, 'b'], [4, 5, action, 'b'], [5, 2, action, 'c']]
    assert audit.audit(data)['nav'] == dict(succeeded=1, canceled=1, aborted=0,
                                             through=3, single=0, pending=1)
    data['nav'].append([6, 4, 'navigate_to_pose', 'd'])
    assert 'unexpected single-pose navigation' in audit.audit(data)['issues']


def test_exact_thresholds_and_feedback():
    report = audit.audit(cycle())
    assert report['issues'] == []
    assert report['cycles'] == [dict(return_s=1., supply_s=2.5, release_s=2.6, hold_s=4.)]
    assert [2.6, 'release', 379, 380] in report['transitions']
    assert report['spin_rad_s']['ARRIVED_FAST'] == {'n': 1, 'median': 8.}
    assert [c['direction'] for c in report['crossings']] == ['west', 'east']


def test_each_additional_return_requires_fresh_supply_release_and_hold():
    data = cycle()
    data['decision'].extend([t + 4000, v] for t, v in cycle()['decision'][1:])
    result = audit.audit(data)
    assert not result['issues']
    assert len(result['cycles']) == 2
    assert result['cycles'][1] == dict(return_s=5., supply_s=6.5, release_s=6.6, hold_s=8.)
    # A completed first trip must not mask an incomplete second one.
    data['decision'][-4][1]['rfid_supply'] = False
    assert 'incomplete supply and return to center' in audit.audit(data)['issues']
    data['decision'][-4][1]['rfid_supply'] = True
    for _ in range(4):
        data['decision'].pop()
        assert 'incomplete supply and return to center' in audit.audit(data)['issues']


def test_damage_while_returning_does_not_duplicate_cycle():
    data = cycle()
    data['decision'][3][1]['hp'] = 50
    result = audit.audit(data)
    assert not result['issues']
    assert len(result['cycles']) == 1


def test_release_can_precede_tree_preemption_by_one_tick():
    data = cycle()
    data['decision'].insert(5, [2550, dict(data['decision'][4][1], hp=380, returning=False)])
    result = audit.audit(data)
    assert not result['issues']
    assert [2.55, 'release', 379, 380] in result['transitions']
    data['decision'][-1][1]['mode'] = 'recover'
    assert 'incomplete supply and return to center' in audit.audit(data)['issues']


@pytest.mark.parametrize('index,key,value,issue', [
    (1, 'returning', True, 'early return at or above 30%'),
    (2, 'returning', False, 'missing return latch'),
    (5, 'hp', 379, 'release below 95%'),
    (5, 'passage_under_beam', True, 'spin under beam'),
    (7, 'rfid_center', False, 'incomplete supply and return to center'),
    (7, 'wz', 2.5, 'ARRIVED_FAST unexpected command'),
    (3, 'chassis_enabled', False, 'invalid motion permit'),
    (3, 'inputs_ready', False, 'invalid motion permit'),
    (3, 'localization_ready', False, 'invalid motion permit'),
    (4, 'dry_run', True, 'invalid motion permit'),
])
def test_bad_decision(index, key, value, issue):
    data = cycle()
    data['decision'][index][1][key] = value
    assert issue in audit.audit(data)['issues']


def test_telemetry_must_be_ordered_and_finite():
    with pytest.raises(ValueError):
        audit.series([[5, 0], [4, 1]], 2)
    for key in ('truth', 'odom', 'correction', 'gimbalRate', 'truthVel'):
        data = cycle()
        data[key][0][1] = math.nan
        with pytest.raises(ValueError):
            audit.audit(data)
    data = cycle()
    data['decision'][0][1]['wz'] = math.inf
    with pytest.raises(ValueError):
        audit.audit(data)


def test_both_beam_planes_and_exact_samples():
    trace = [[0, 3., 7.7], [500, 3.8, 7.76], [1000, 4.6, 7.8],
             [2000, 8., .84], [3000, 9.6, .84], [4000, 8., 4.]]
    assert [(c['lane'], c['s']) for c in audit.crossings(trace)] == [('home', .5), ('away', 2.5)]


def test_empty_missing_malformed_and_merged_contacts(tmp_path):
    with pytest.raises(ValueError):
        audit.contacts(tmp_path)
    log = tmp_path / 'random_obstacle_legacy_1.csv'
    for content in ('', 'nan,0\n', '0,2\n', '1,0\n1,1\n'):
        log.write_text('t,ego_contact\n' + content)
        with pytest.raises(ValueError):
            audit.contacts(tmp_path)
    log.write_text('t,ego_contact\n0,1\n.1,0\n.25,1\n.51,1\n')
    assert audit.contacts(tmp_path)[log.stem] == {'frames': 3, 'episodes': 2}


def test_strict_needs_matching_five_cars_and_rejects_contact(tmp_path, monkeypatch, capsys):
    rec = tmp_path / 'rec.json'
    rec.write_text(json.dumps(cycle()))
    monkeypatch.setattr(sys, 'argv', ['audit', str(rec), '--strict', '--obstacles', str(tmp_path)])
    for i in range(1, 6):
        (tmp_path / f'random_obstacle_legacy_{i}.csv').write_text('t,ego_contact\n0,0\n')
    assert audit.main() == 0
    capsys.readouterr()
    bad = tmp_path / 'random_obstacle_legacy_1.csv'
    bad.write_text('t,ego_contact\n0,1\n')
    assert audit.main() == 1
    assert json.loads(capsys.readouterr().out)['issues'] == ['dynamic obstacle contact']
    bad.write_text('t,ego_contact\n0,0\n')
    bad.rename(tmp_path / 'random_obstacle_other.csv')
    assert audit.main() == 1
    assert json.loads(capsys.readouterr().out)['issues'] == ['expected five vehicle logs']


def test_csv_must_cover_recorded_simulation_time_without_gaps(tmp_path):
    log = tmp_path / 'random_obstacle_legacy_1.csv'
    header = 't,ego_contact\n'
    log.write_text(header + '1,0\n1.02,0\n1.04,0\n1.06,0\n')
    assert not audit.contacts(tmp_path, clock_range=(1., 1.06))[log.stem]['frames']
    for bounds in ((.5, 1.06), (1., 1.5)):
        with pytest.raises(ValueError, match='does not cover'):
            audit.contacts(tmp_path, clock_range=bounds)
    log.write_text(header + '1,0\n1.06,0\n')
    with pytest.raises(ValueError, match='Gap'):
        audit.contacts(tmp_path, clock_range=(1., 1.06))


def test_localization_interlock_measures_actual_chassis_output():
    data = cycle()
    data.update(loc=[[0, 'NORMAL', 'true'], [600, 'SUSPECT', 'false'], [1000, 'LOST', 'false']],
                sim=[[620, 1., 0., 2.5], [800, 0., 0., 0.]])
    assert audit.audit(data)['untrusted_output'] == [
        dict(start_ms=600, end_ms=1000, n=1, max_abs_cmd=0.)]
    data['sim'][1][-1] = 2.5
    assert 'nonzero chassis command while localization untrusted' in audit.audit(data)['issues']


@pytest.mark.parametrize('change', [
    {'motion_permit': True}, {'spin_mode': 'ARRIVED_FAST'}, {'passage_under_beam': True},
    {'passage_committed': True}, {'passage_phase': 2}, {'passage_lower_gimbal': True},
    {'chassis_enabled': False}, {'guard_ready': False}, {'hp': 0}, {'referee_ready': False},
    {'remain_time': 0}, {'wz': 7.5}, {'defense_reason': 'planning'}, {'dry_run': True},
])
def test_defense_needs_fresh_specific_permission_and_no_translation(change):
    data = cycle()
    v = dict(data['decision'][0][1], spin_mode='DEFENSE', defense_reason='localization', game_type=4,
             remain_time=209, chassis_enabled=True, guard_ready=True, referee_ready=True, dry_run=False,
             passage_phase=0, passage_committed=False, passage_lower_gimbal=False, waypoints_calibrated=True,
             localization_ready=False, motion_permit=False)
    data['decision'].insert(1, [650, v])
    data.update(loc=[[600, 'SUSPECT', 'false'], [1000, 'LOST', 'false']],
                sim=[[760, 0., 0., 3.5], [800, 0., 0., 8.]])
    assert not audit.untrusted_output(data)[0].get('unsafe')
    for last in ([860, 0., 0., 8.], [800, .1, 0., 8.], [800, 0., .5, 0.],
                 [800, 0., 0., -8.], [800, 0., 0., 8.1]):
        data['sim'][-1] = last
        assert audit.untrusted_output(data)[0]['unsafe']
    data['sim'][-1] = [800, 0., 0., 8.]
    v.update(change)
    assert 'nonzero chassis command while localization untrusted' in audit.audit(data)['issues']


def test_wall_distance_includes_edges_and_ignores_non_map_plans():
    data = cycle()
    # Both endpoints clear, but the line cuts through the island west of centre.
    data['plan'] = [[10, [[1.5, 4.4], [5.75, 4.3]], 'map']]
    data['smooth'] = [[10, [[1.5, 4.4], [1.5, 6.]], 'map'],
                      [11, [[1.5, 4.4], [5.75, 4.3]], 'odom']]
    result = audit.route_clearance(data)
    assert result['plan']['minimum'] == 0.
    assert result['smooth']['paths'] == 1
    assert result['smooth']['minimum'] >= 1.
    assert result['truth']['paths'] == 1


def test_mixed_route_checks_actual_crossings_and_switch_on_supply_release():
    data = cycle()
    for ms, v in data['decision']:
        v.update(route='passage', active_route='bypass' if ms < 2600 else 'passage',
                 sortie=1 if ms < 2600 else 2)
    data['truth'] = [[0, 1.425, 7.225], [200, 1.6, 1.85], [500, 6.25, 1.85],
                     [1800, 2., 2.], [2500, 1.65, 7.76], [3400, 6.1, 7.76], [4000, 6.3, 4.3]]
    assert not audit.audit(data)['issues']
    data['decision'][3][1]['active_route'] = 'passage'
    assert 'inconsistent sortie or active route' in audit.audit(data)['issues']
    data['decision'][3][1]['active_route'] = 'bypass'
    data['truth'][1][2] = data['truth'][2][2] = 7.76
    assert 'expected first detour out and back' in audit.audit(data)['issues']
    data['truth'][5][2] = 2.
    assert 'expected outbound home passage and return detour after first supply' in audit.audit(data)['issues']


def test_mixed_second_return_always_uses_detour():
    data = cycle()
    data['decision'].extend([ms + 4000, v] for ms, v in cycle()['decision'][1:])
    for ms, v in data['decision']:
        sortie = 1 + (ms >= 2600) + (ms >= 6600)
        active = 'passage' if sortie > 1 and v['mode'] == 'control' else 'bypass'
        v.update(route='passage', active_route=active, sortie=sortie)
    data['truth'] = [[0, 1.425, 7.225], [200, 1.6, 1.85], [500, 6.25, 1.85],
                     [1800, 2., 2.], [2500, 1.65, 7.76], [3400, 6.1, 7.76], [4000, 6.3, 4.3],
                     [5100, 6.25, 1.85], [5800, 1.6, 1.85], [6500, 1.65, 7.76],
                     [7400, 6.1, 7.76], [8000, 6.3, 4.3]]
    assert not audit.audit(data)['issues']
    second_return = next(v for ms, v in data['decision'] if ms == 5000)
    second_return['active_route'] = 'passage'
    assert 'inconsistent sortie or active route' in audit.audit(data)['issues']
    second_return['active_route'] = 'bypass'
    data['truth'][7][2] = data['truth'][8][2] = 7.76
    assert 'expected outbound home passage and return detour after first supply' in audit.audit(data)['issues']
