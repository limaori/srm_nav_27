"""Match clock, geometry and isolated fixture startup checks."""
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path

spec = spec_from_file_location("ul_referee_sim", Path(__file__).resolve().parents[1] / "scripts/ul_referee_sim.py")
fixture = module_from_spec(spec)
spec.loader.exec_module(fixture)


def test_red_spawn_starts_on_supply_and_only_heals_here():
    match = fixture.Match()
    match.started = True
    assert match.step(0., 1.425, 7.225) == (True, False, False)
    assert match.step(0, 1.275, 4.425, 281) == (False, False, False)
    assert match.hp == 119
    assert not match.step(1., 3.8, 7.76)[0] and match.hp == 119
    assert match.step(2.6, 1.65, 7.45)[0] and match.hp == 379
    match.step(.01, 1.65, 7.45)
    assert match.hp == 380
    match.step(1., 1.65, 7.45)
    assert match.hp == 400


def test_center_activation_and_release():
    match = fixture.Match()
    match.started = True
    for _ in range(20):
        assert match.step(.25, 5.6, 4.3) == (False, True, True)
    assert match.owned
    assert match.step(1.99, 3., 1.) == (False, False, True)
    for _ in range(20):
        assert not match.step(.25, 3., 1.)[2]
    assert not match.owned


def test_death_timer_and_resurrection_weakness():
    match = fixture.Match()
    match.started = True
    for delay in (5., 10.):
        match.step(0., 5.6, 4.3, 400)
        match.step(delay - .25, 5.6, 4.3)
        assert match.hp == 0.
        assert not match.step(.25, 5.6, 4.3)[2]
        assert match.weak and match.hp == 80.
        match.step(.25, 1.65, 7.45)
        assert not match.weak and match.hp == 105.


def test_pregame_reports_cards_without_countdown_damage_or_capture():
    match = fixture.Match()
    assert match.step(150., 1.425, 7.225, 400) == (True, False, False)
    assert match.step(12., 5.6, 4.3, 120) == (False, True, False)
    assert match.elapsed == match.progress == match.deaths == 0
    assert match.hp == 400 and not match.owned
    match.started = True
    assert match.step(.05, 5.6, 4.3, 120) == (False, True, True)
    assert match.elapsed == .05 and match.hp == 280


def test_standalone_and_dashboard_start_modes(monkeypatch, tmp_path):
    from types import SimpleNamespace
    from unittest.mock import MagicMock

    # Exercise the real constructor and timer without touching a ROS graph.
    node = fixture.Node
    monkeypatch.setattr(node, '__init__', lambda self, name: None)
    monkeypatch.setattr(node, 'get_parameter', lambda self, name: SimpleNamespace(value=True))
    monkeypatch.setattr(node, 'create_subscription', MagicMock())
    monkeypatch.setattr(node, 'create_timer', MagicMock())
    monkeypatch.setattr(node, 'create_publisher', MagicMock(side_effect=lambda *args: MagicMock()))
    clock = MagicMock()
    monkeypatch.setattr(node, 'get_clock', lambda self: clock)
    monkeypatch.delenv('SRM27_UL_CONTROL_DIR', raising=False)
    for manual in (False, True):
        if manual:
            monkeypatch.setenv('SRM27_UL_CONTROL_DIR', str(tmp_path))
        referee = fixture.Referee()
        publisher = referee.publishers_by_name['game_status']
        referee.tick()
        publisher.publish.assert_not_called()
        clock.now.return_value.nanoseconds = 1000000000
        referee.observe(fixture.Odometry())
        referee.tick()
        assert publisher.publish.call_args.args[0].game_progress == (1 if manual else 4)
        if manual:
            (tmp_path / 'start').touch()
            clock.now.return_value.nanoseconds += 5000000000
            referee.tick()
            assert (tmp_path / 'started').is_file()
            assert publisher.publish.call_args.args[0].game_progress == 4
            assert referee.match.elapsed == 0
        clock.now.return_value.nanoseconds += 200000000
        referee.tick()
        assert abs(referee.match.elapsed - .2) < 1.e-8
