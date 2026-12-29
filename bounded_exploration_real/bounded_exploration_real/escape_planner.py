"""Pick small escape motions for a robot wedged against obstacles.

Nav2's Spin/BackUp refuse to move once the footprint already touches inscribed
costmap cells, even when the motion would take the robot away from the
obstacle. This planner works directly on the current LiDAR points (base_link
frame): it simulates a few short motions, measures the smallest gap between
the footprint rectangle and the points along each motion, and picks the one
that opens the most room without ever getting closer than min_gap_m.
"""

import math

import numpy as np

# (name, linear m/s, angular rad/s); executed for step_s seconds.
DEFAULT_MOTIONS = (
    ('back', -1.0, 0.0),
    ('forward', 1.0, 0.0),
    ('turn_left', 0.0, 1.0),
    ('turn_right', 0.0, -1.0),
    ('back_left', -1.0, 1.0),
    ('back_right', -1.0, -1.0),
    ('forward_left', 1.0, 1.0),
    ('forward_right', 1.0, -1.0),
)


def footprint_gap(px, py, half_x, half_y):
    """Smallest distance from points (robot frame) to the footprint rectangle.

    Points inside the rectangle count as gap 0.
    """
    if len(px) == 0:
        return math.inf
    dx = np.maximum(np.abs(px) - half_x, 0.0)
    dy = np.maximum(np.abs(py) - half_y, 0.0)
    return float(np.min(np.hypot(dx, dy)))


def crowding(px, py, half_x, half_y, band_m=0.15):
    """Sum of (band - gap) over points closer than band_m: lower = more room.

    Falls as the robot slides out of a tight spot even while the single
    closest gap stays the same (moving along between two door jambs)."""
    if len(px) == 0:
        return 0.0
    dx = np.maximum(np.abs(px) - half_x, 0.0)
    dy = np.maximum(np.abs(py) - half_y, 0.0)
    return float(np.sum(np.maximum(band_m - np.hypot(dx, dy), 0.0)))


def transform_points(px, py, dx, dy, dyaw):
    """Points in the robot frame after the robot moved by (dx, dy, dyaw)."""
    c, s = math.cos(dyaw), math.sin(dyaw)
    qx, qy = px - dx, py - dy
    return c * qx + s * qy, -s * qx + c * qy


def simulate(v, w, duration, steps=5):
    """Robot displacements (dx, dy, dyaw) at `steps` points along a unicycle motion."""
    out = []
    for k in range(1, steps + 1):
        t = duration * k / steps
        if abs(w) < 1e-9:
            out.append((v * t, 0.0, 0.0))
        else:
            out.append((v / w * math.sin(w * t), v / w * (1 - math.cos(w * t)), w * t))
    return out


def choose_escape_motion(px, py, half_x, half_y, linear_speed=0.05, angular_speed=0.15,
                         step_s=1.5, min_gap_m=0.03, motions=DEFAULT_MOTIONS):
    """Return (name, v, w, gap_after, gap_now) of the best motion, or None.

    Translating motions are preferred over turning in place (see below).
    A motion is allowed when the gap along the whole motion never drops below
    min(min_gap_m, gap_now) (nor below the current gap minus 1 mm) and it ends
    with more room than now: a larger smallest gap, or the same smallest gap
    and less crowding (fewer/further points in the 15 cm band around the body).
    """
    px = np.asarray(px, float)
    py = np.asarray(py, float)
    gap_now = footprint_gap(px, py, half_x, half_y)
    crowd_now = crowding(px, py, half_x, half_y)
    floor = min(min_gap_m, gap_now)
    best = None
    for name, lin, ang in motions:
        v, w = lin * linear_speed, ang * angular_speed
        poses = simulate(v, w, step_s)
        gaps = [footprint_gap(*transform_points(px, py, *pose), half_x, half_y) for pose in poses]
        crowd_after = crowding(*transform_points(px, py, *poses[-1]), half_x, half_y)
        if min(gaps) < floor - 1e-6 or min(gaps) < gap_now - 1e-3:
            continue
        if not (gaps[-1] > gap_now + 1e-3 or crowd_after < crowd_now * 0.95 - 1e-6):
            continue
        # Prefer moving out over turning in place (a pivot of the 1.03 m body
        # sweeps its corners into nearby walls): back straight, forward
        # straight, back arc, forward arc, and pivots only when nothing else
        # helps. Within a class: largest final gap, then more room overall.
        # back straight > forward straight > back arc > forward arc > pivot
        if ang == 0.0:
            move_class = 4 if lin < 0 else 3
        elif lin != 0.0:
            move_class = 2 if lin < 0 else 1
        else:
            move_class = 0
        score = (move_class, round(gaps[-1], 3), -round(crowd_after, 3), 1 if lin < 0 else 0)
        if best is None or score > best[0]:
            best = (score, (name, v, w, gaps[-1], gap_now))
    return None if best is None else best[1]


def near_points(px, py, half_x, half_y, band_m=0.05):
    """Robot-frame points within band_m of the smallest gap (the 'blocking' ones)."""
    if len(px) == 0:
        return np.empty((0, 2))
    dx = np.maximum(np.abs(px) - half_x, 0.0)
    dy = np.maximum(np.abs(py) - half_y, 0.0)
    d = np.hypot(dx, dy)
    keep = d <= d.min() + band_m
    return np.c_[px[keep], py[keep]]


def rigid_points(before, after, tol_m=0.03):
    """Blocking points that stayed at the same robot-frame position while the
    robot moved: they travel with the robot (own housing/mount), not the world."""
    if len(before) == 0 or len(after) == 0:
        return np.empty((0, 2))
    d = np.hypot(after[:, None, 0] - before[None, :, 0], after[:, None, 1] - before[None, :, 1])
    return after[d.min(axis=1) <= tol_m]


def drop_points(px, py, ignore, tol_m=0.05):
    """Remove points within tol_m of any ignored robot-frame point."""
    if len(ignore) == 0 or len(px) == 0:
        return px, py
    d = np.hypot(px[:, None] - ignore[None, :, 0], py[:, None] - ignore[None, :, 1])
    keep = d.min(axis=1) > tol_m
    return px[keep], py[keep]


def scan_to_points(ranges, angle_min, angle_increment, range_min, range_max, max_range=3.0):
    """LaserScan arrays -> (x, y) of valid returns closer than max_range."""
    r = np.asarray(ranges, float)
    a = angle_min + np.arange(r.size) * angle_increment
    ok = np.isfinite(r) & (r >= range_min) & (r <= min(range_max, max_range))
    return r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
