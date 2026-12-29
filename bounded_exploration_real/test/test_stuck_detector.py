import math

from bounded_exploration_real.stuck_detector import StuckDetector


def make():
    return StuckDetector(window_s=15.0, min_move_m=0.15, min_turn_rad=0.3)


def test_still_robot_is_stuck_after_window():
    d = make()
    assert not d.update(0.0, 1.0, 2.0, 0.0)
    assert not d.update(14.9, 1.05, 2.0, 0.1)   # jitter below thresholds
    assert d.update(15.0, 1.0, 2.05, -0.1)


def test_moving_or_turning_resets_the_window():
    d = make()
    d.update(0.0, 0.0, 0.0, 0.0)
    assert not d.update(10.0, 0.2, 0.0, 0.0)    # moved 0.2 m -> new anchor at t=10
    assert not d.update(20.0, 0.2, 0.0, 0.0)
    assert not d.update(24.0, 0.2, 0.0, 0.5)    # turned 0.5 rad -> new anchor at t=24
    assert not d.update(38.0, 0.2, 0.0, 0.5)
    assert d.update(39.0, 0.2, 0.0, 0.5)


def test_yaw_wraps_around_pi():
    d = make()
    d.update(0.0, 0.0, 0.0, math.pi - 0.05)
    assert d.update(16.0, 0.0, 0.0, -math.pi + 0.05)   # only 0.1 rad apart


def test_reset_starts_a_new_window():
    d = make()
    d.update(0.0, 0.0, 0.0, 0.0)
    d.reset()
    assert not d.update(16.0, 0.0, 0.0, 0.0)
    assert d.update(31.0, 0.0, 0.0, 0.0)
