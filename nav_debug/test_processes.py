"""Resource samples stay within a launch. No ROS graph or real processes are created."""
from unittest.mock import patch

import nav_debug_resources as metrics


def test_session_accepts_numeric_generation_and_guards_invalid_pid():
    assert metrics.parse_session(12.5) == (12.5, None)
    assert metrics.parse_session({'generation': 12.5, 'pgid': 400, 'start_ticks': 20}) == (12.5, (400, 20))
    for bad in (None, '1', True, -1, float('inf'), {}):
        assert metrics.parse_session(bad) == (None, None)
    for pid in (1, 0, -1, True, '20', 2**32):
        assert metrics.parse_session({'generation': 1, 'pgid': pid, 'start_ticks': 20}) == (1, None)


def test_stat_handles_parentheses_and_scopes_group(tmp_path):
    def fake(pid, comm):
        folder = tmp_path / str(pid)
        folder.mkdir()
        v = ['0'] * 22
        v[0], v[11], v[12], v[17], v[19], v[21] = 'S', '50', '11', '4', '120', '1030'
        (folder / 'stat').write_text(f'{pid} ({comm}) ' + ' '.join(v))
        (folder / 'status').write_text('voluntary_ctxt_switches: 123\nnonvoluntary_ctxt_switches: 8\n')
    fake(100, 'a ) b')
    fake(101, 'ruby')
    fake(200, 'python')
    (tmp_path / '101/cmdline').write_bytes(b'ign gazebo -s world --gui-config /tmp/gui.config\0')
    (tmp_path / '200/cmdline').write_bytes(b'python3\0/some/path/node.py\0--ros-args\0')
    with patch.object(metrics, 'PROC', tmp_path), patch.object(metrics.os, 'getpgid',
            side_effect=lambda pid: 100 if pid in (100, 101) else pid):
        assert metrics.read_stat(100) == (120, 61, 1030, 4, 'a ) b')
        assert metrics.switches(100) == (123, 8)
        assert metrics.process_name(101, 'ruby') == 'Gazebo'
        assert metrics.process_name(200, 'python') == 'node.py'
        assert set(metrics.members((100, 120))) == {100, 101}
        assert not list(metrics.members((100, 119)))
        assert not list(metrics.members((999, 120)))
        assert metrics.parse_session(metrics.launch_identity(100, 80.)) == (80., (100, 120))
        assert metrics.parse_session(metrics.launch_identity(999, 80.)) == (80., None)


def test_independent_cpu_intervals_and_pid_reuse():
    sampler = metrics.ProcessSampler()
    stats = [(15, 0, 7, 5, 'app'), (15, 300, 7, 5, 'app'),
             (18, 900, 10, 6, 'app'), (18, 950, 10, 6, 'app')]
    with patch.object(metrics.os, 'getpid', return_value=110), patch.object(metrics.os, 'getppid', return_value=1), \
            patch.object(metrics, 'read_stat', side_effect=stats), patch.object(metrics, 'HZ', 100), \
            patch.object(metrics, 'process_name', return_value='app'), \
            patch.object(metrics, 'switches', side_effect=[(4, 6), (10, 10), (12, 14), None]), \
            patch.object(metrics.time, 'monotonic', side_effect=[10., 10.001, 12., 12.002, 13., 13., 18., 18.]):
        first, second, reused, stale = [sampler.sample() for _ in range(4)]
    assert first[0][0][3] is None and first[1] is None
    assert second[1:] == [2000., 2.]
    assert second[0][0][3:] == [150., round(7 * metrics.PAGE_MIB, 2), 5, 6, 4]
    for data in (reused, stale):
        assert data[0][0][3] is None and data[0][0][-2:] == [None, None]
    assert list(sampler.previous) == [(110, 18)]


def test_offline_profile_omits_seed_and_distinguishes_deadline_from_elapsed_time():
    from profile_recording import profile, distribution

    assert distribution([float('nan'), True, None, 'unknown']) == {'n': 0}
    assert distribution(['2', 4]) == dict(n=2, mean=3., p50=3., p95=3.9, p99=3.98, maximum=4.)
    result = profile({'processes': [[0, [[24, 1, 'node', 854, 12, 2]], 988, 4],
                                    [1000, [[24, 1, 'node', 30, 16, 3]], 1000, 2],
                                    [2000, [[24, 10, 'node', None, 21, 5]], 1000, 3]],
                      'resources': [[500, 21., 64., 7., 15.]],
                      'planner': [[1, {'esdf_reused': 'false', 'esdf_build_ms': '3.1'}]],
                      'avoidance': [[0, {'reason': 'deadline'}],
                                    [2, {'elapsed_ms': 20.1, 'reason': 'clear'}],
                                    [3, {'elapsed_ms': 21.2, 'reason': 'deadline', 'output': 0}]]})
    assert result['host']['simulation_rate'] == {'n': 0}
    assert len(result['processes']) == 2
    assert result['processes'][0]['cpu_percent_one_core']['maximum'] == 30.
    assert result['planner']['esdf_reused'] == {'false': 1}
    assert result['avoidance']['reasons']['deadline'] == 1
    assert len(result['avoidance']['slow_or_deadline']) == 2
    assert result['avoidance']['slow_or_deadline'][1]['output'] == 0


def test_round_trip_uses_sim_seconds_and_excludes_hold_and_missing_intervals():
    from profile_recording import profile, round_trip

    def state(t, mode='control', **kwargs):
        return [t, dict(tree='rmul_2027', mode=mode, game_progress=4, **kwargs)]

    data = dict(decision=[state(0), state(400, rfid_center=True), state(800, 'recover'),
                          state(1000, 'recover', rfid_supply=True), state(1300, hp=380),
                          state(1800, rfid_center=True)],
                truth=[[t, 1., 1., 0, '', [], 0, 10.+t/1000] for t in range(0, 1900, 100)],
                avoidance=[[t, dict(input=1., output=0., t=10.+t/1000, reason='emergency',
                                    scan_t=t//200, tracking_ms=.2)] for t in range(0, 1900, 100)],
                events=[[300, '动态车接触'], [1900, '动态车接触']])
    stats = profile(data)
    trip = stats['round_trip']
    assert trip['complete'] and trip['contacts'] == 1
    assert not trip['arrival_confirmed'] and trip['contact_frame_s'] is None
    assert trip['stop_count'] == 2 and trip['stopped_s'] == .9
    assert trip['stopped_by_region_s'] == {'south': .9}
    assert trip['command_stop_s'] == 1.1
    assert stats['avoidance']['scans']['tracking_ms']['n'] == 10
    data['ulCars'] = [[t, [[i, i, 0, t == 300 and i <= 2] for i in range(1, 6)]]
                      for t in range(0, 1900, 100)]
    trip = round_trip(data)
    assert trip['contact_frame_s'] == .1 and trip['contact_observed_s'] == 1.8
    data['decision'].append(state(1850, hp=400, rfid_center=True, arrived=True,
                                  motion_permit=True, nav_fault='navigation_timeout'))
    assert not round_trip(data)['arrival_confirmed']
    data['decision'].append(state(1900, hp=400, rfid_center=True, arrived=True, motion_permit=True))
    trip = round_trip(data)
    assert trip['arrival_confirmed'] and trip['navigation_timeout'] and trip['arrival_ms'] == 1900
    assert trip['elapsed_s'] == 1.8
    del data['truth'][14:17]
    assert round_trip(data)['missing_s'] == .4
    data['truth'][-1][-1] = 0.
    assert 'error' in round_trip(data)
    assert not round_trip({}) and not round_trip({'truth': [[1, 2]]})


def test_floor_counters_and_deadline_intervals_stay_in_epoch():
    from profile_recording import profile

    first = dict(epoch=1, scan_t=2., reason='deadline', floor_matched=True,
                 floor_support=65, floor_removed=7, floor_recovered=11)
    rows = [[i, dict(first, epoch=epoch, t=t)] for i, (epoch, t) in enumerate(
        [(1, 2.), (1, 2.02), (2, 2.04), (2, 2.3), (2, 2.29)], 1)]
    stats = profile(dict(avoidance=rows))['avoidance']
    assert stats['floor'] == dict(reported=2, matched=2, corrected=2, removed_points=14, recovered_points=22)
    assert [a['next_command_s'] for a in stats['slow_or_deadline']] == [.02, None, None, None, None]


def test_trip_groups_pool_timings_and_track_partial_runs():
    import pytest
    from profile_recording import summarize_trips

    def run(stamp, direction='bypass'):
        launch = dict(mode='sim', world='rmul_2027', ul_route=direction, dynamic_obstacles=True)
        state = dict(tree='rmul_2027', mode='control', active_route=direction, game_progress=4)
        times = range(0, 501, 100)
        return dict(launch=launch, started_at=stamp,
                    decision=[[0, state], [200, dict(state, rfid_center=True)],
                              [300, dict(state, mode='recover')]],
                    truth=[[t, 1., 5. + min(t, 500-t)/1000., 0., '', [], 0., t/1000.] for t in times],
                    ulCars=[[t, [[i, 2., 4., t == 300] for i in range(1, 6)]] for t in times],
                    events=[[300, '动态车接触']],
                    resources=[[100, 45., None, None, None, None, .8]],
                    avoidance=[[0, dict(reason='deadline', elapsed_ms=99.)],
                               [100, dict(reason='clear', elapsed_ms=2.)]])

    a, b = run(10), run(20)
    b['avoidance'].append([200, dict(reason='deadline', elapsed_ms=23.)])
    b['truncated'] = True
    combined = summarize_trips(iter([('a', a), ('b', b)]))
    assert combined['count'] == 2
    assert combined['avoidance']['elapsed_ms']['mean'] == 9.
    assert combined['avoidance']['reasons'] == {'clear': 2, 'deadline': 1}
    total = combined['totals']
    assert total['complete'] == total['arrival_confirmed'] == 0
    assert total['truncated'] == 1 and total['elapsed_s'] == 1.
    assert total['contacts'] == 2 and total['contact_runs'] == 2
    assert total['contact_frame_s'] == total['west_contact_frame_s'] == .2
    assert total['west_backtrack_m'] == .8
    assert combined['host']['simulation_rate']['mean'] == .8
    b['ulCars'][2][1][-1][0] = 1  # Missing car 5, duplicate car 1.
    total = summarize_trips([('a', a), ('b', b)])['totals']
    assert total['contact_runs'] == 1 and total['contacts'] is None
    assert total['contact_frame_s'] is None and total['nearest_center_m'] is None
    assert total['near_vehicle_mps'] is None and total['near_vehicle_s'] is None
    b['ulCars'][2][1][-1][0] = 6  # Five distinct IDs still lack car 5.
    assert summarize_trips([('b', b)])['totals']['contact_runs'] == 0
    b['ulCars'][2][1][-1] = [5, 2., 4., None]
    assert summarize_trips([('b', b)])['totals']['contact_frame_s'] is None
    with pytest.raises(ValueError, match='重复'):
        summarize_trips([('a', a), ('copy', a)])
    with pytest.raises(ValueError, match='配置'):
        summarize_trips([('a', a), ('b', run(12, 'passage'))])
    with pytest.raises(ValueError, match='真值'):
        summarize_trips([('bad', dict(a, truth=[]))])

    a['avoidance'] = [[0, dict(reason='brake', t=1., epoch=3, input=1., output=0.)],
                      [80, dict(reason='upstream', t=1.08, epoch=4)]]
    assert summarize_trips([('a', a)])['totals']['command_stop_s'] == 0.
    a['avoidance'][1][1].update(t=None, epoch=3)
    assert summarize_trips([('a', a)])['totals']['command_stop_s'] == 0.


def test_recording_reader_identifies_invalid_file(tmp_path):
    import pytest
    from profile_recording import read_recordings

    path = tmp_path / 'broken.json'
    for raw in ('{', 'null', '{}'):
        path.write_text(raw)
        with pytest.raises(ValueError, match='broken.json'):
            list(read_recordings([path]))


def test_encounter_uses_active_time_without_contact_and_pools_by_duration():
    from profile_recording import summarize_trips

    def run(stamp, positions):
        state = dict(tree='rmul_2027', game_progress=4, mode='control')
        return dict(started_at=stamp, launch=dict(world='rmul_2027', mode='sim', ul_route='bypass'),
                    decision=[[0, state], [500, dict(state, rfid_center=True)]],
                    truth=[[i*100, x, 5., 0., '', [], 0., i/10] for i, x in enumerate(positions)],
                    ulCars=[[i*100, [[n, x + (2. if i == 4 else 1.), 5., n == 1 and i == 3]
                                     for n in range(1, 6)]] for i, x in enumerate(positions)])

    # Three stationary intervals, a push, a distant segment and a hold.
    stopped = run(1, [1., 1., 1., 1., 1.1, 1.2, 1.25])
    moving = run(2, [1., 1.2])
    results = summarize_trips([('a', stopped), ('b', moving)])
    a, b = results['runs']
    assert a['near_vehicle_mps'] == 0. and b['near_vehicle_mps'] == 2.
    total = results['totals']
    assert total['stopped_by_region_s'] == {'west': .3}
    assert total['near_vehicle_s'] == .4 and total['near_vehicle_m'] == .2
    assert total['near_vehicle_mps'] == .5
