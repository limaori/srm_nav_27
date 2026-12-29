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
