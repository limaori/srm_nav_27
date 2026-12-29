"""Pure match clock and geometry checks. No node or ROS graph is started."""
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
