from types import SimpleNamespace

from bounded_exploration_real.mission import ExplorationMission


def fake(grace):
    return SimpleNamespace(
        stale_since={},
        get_parameter=lambda name: SimpleNamespace(value=grace))


def test_hold_within_grace_then_fail():
    m = fake(3.0)
    check = ExplorationMission.within_stale_grace
    assert check(m, 'scan', 10.0)          # first stale tick starts the window
    assert check(m, 'scan', 12.9)          # still holding
    assert not check(m, 'scan', 13.0)      # 3 s in a row: fail


def test_recovery_resets_window():
    m = fake(3.0)
    check = ExplorationMission.within_stale_grace
    check(m, 'scan', 10.0)
    m.stale_since.pop('scan', None)        # guard_healthy does this when /merged is back
    assert check(m, 'scan', 20.0)
    assert check(m, 'scan', 22.0)


def test_keys_are_independent():
    m = fake(3.0)
    check = ExplorationMission.within_stale_grace
    check(m, 'scan', 0.0)
    assert check(m, 'arbiter', 5.0)
    assert not check(m, 'scan', 5.0)
