import math

import numpy as np

from bounded_exploration_real.escape_planner import (
    choose_escape_motion, footprint_gap, scan_to_points, transform_points)

HX, HY = 0.515, 0.35


def wall(x0, y0, x1, y1, n=60):
    return np.linspace(x0, x1, n), np.linspace(y0, y1, n)


def test_gap_and_transform():
    assert footprint_gap(np.array([1.0]), np.array([0.0]), HX, HY) == 1.0 - HX
    qx, qy = transform_points(np.array([1.0]), np.array([0.0]), 0.5, 0.0, 0.0)
    assert abs(qx[0] - 0.5) < 1e-9 and abs(qy[0]) < 1e-9
    qx, qy = transform_points(np.array([1.0]), np.array([0.0]), 0.0, 0.0, math.pi / 2)
    assert abs(qx[0]) < 1e-9 and abs(qy[0] + 1.0) < 1e-9


def test_wall_just_ahead_backs_out():
    px, py = wall(0.55, -1.0, 0.55, 1.0)            # 3.5 cm in front of the nose
    name, v, w, after, now = choose_escape_motion(px, py, HX, HY)
    assert v < 0 and after > now


def test_wedged_in_door_picks_motion_that_does_not_scrape():
    # Door jambs 4 cm from both sides, a wall behind 4 cm: only forward helps.
    lx, ly = wall(-0.6, 0.39, 0.3, 0.39)
    rx, ry = wall(-0.6, -0.39, 0.3, -0.39)
    bx, by = wall(-0.555, -0.3, -0.555, 0.3)
    px, py = np.r_[lx, rx, bx], np.r_[ly, ry, by]
    name, v, w, after, now = choose_escape_motion(px, py, HX, HY)
    # Only sliding forward keeps the 4 cm gap; turning or backing scrapes a jamb.
    assert name == 'forward' and after >= now - 1e-9 and w == 0.0


def test_boxed_in_returns_none():
    g = 0.02   # obstacles 2 cm from every side of the footprint
    t = np.linspace(-1.0, 1.0, 80)
    px = np.r_[t * (HX + g), t * (HX + g), np.full(80, HX + g), np.full(80, -HX - g)]
    py = np.r_[np.full(80, HY + g), np.full(80, -HY - g), t * (HY + g), t * (HY + g)]
    assert choose_escape_motion(px, py, HX, HY) is None


def test_scan_to_points_filters():
    x, y = scan_to_points([1.0, float('inf'), 0.05, 5.0], 0.0, math.pi / 2, 0.1, 16.0, max_range=3.0)
    assert len(x) == 1 and abs(x[0] - 1.0) < 1e-9


def test_rigid_points_found_and_dropped():
    from bounded_exploration_real.escape_planner import drop_points, near_points, rigid_points
    # Mount point fixed at the nose, a wall that moved 0.2 m relative to the robot.
    before_px = np.array([0.578, 1.2]); before_py = np.array([-0.23, 0.0])
    after_px = np.array([0.578, 1.0]); after_py = np.array([-0.23, 0.0])
    b = near_points(before_px, before_py, HX, HY, band_m=1.0)
    a = near_points(after_px, after_py, HX, HY, band_m=1.0)
    rigid = rigid_points(b, a)
    assert len(rigid) == 1 and abs(rigid[0][0] - 0.578) < 1e-9
    px, py = drop_points(after_px, after_py, rigid)
    assert list(px) == [1.0]
    assert footprint_gap(px, py, HX, HY) > footprint_gap(after_px, after_py, HX, HY)


def test_prefers_backing_out_over_turning():
    # Wall 4 cm in front, open behind: backing straight and turning both open the
    # gap, but the planner must back out rather than pivot.
    px, py = wall(0.555, -1.0, 0.555, 1.0)
    name, v, w, after, now = choose_escape_motion(px, py, HX, HY)
    assert name == 'back' and w == 0.0


def test_priority_back_then_forward_then_arcs_then_pivot():
    from bounded_exploration_real.escape_planner import DEFAULT_MOTIONS
    # A post 3 cm off the front-right corner: backing (straight or arcing) and
    # some pivots open the gap; straight back must win, pivots come last.
    px, py = np.array([0.545, 0.53]), np.array([-0.37, -0.38])
    assert choose_escape_motion(px, py, HX, HY)[0] == 'back'
    # Without straight motions the back arc comes next, and pivots come last.
    arcs = [m for m in DEFAULT_MOTIONS if m[2] != 0.0]
    name = choose_escape_motion(px, py, HX, HY, motions=arcs)[0]
    assert name.startswith('back_')
    pivots = [m for m in DEFAULT_MOTIONS if m[1] == 0.0]
    name = choose_escape_motion(px, py, HX, HY, motions=pivots)
    assert name is None or name[0].startswith('turn_')
