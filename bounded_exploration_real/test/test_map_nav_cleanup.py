from types import SimpleNamespace

import numpy as np

from bounded_exploration_real.map_cleanup import clean_floating_blobs, FREE, OCC, UNKNOWN
from bounded_exploration_real.map_nav import SeenThroughClearing, ray_cells


def info(w=40, h=40, res=0.1):
    return SimpleNamespace(width=w, height=h, resolution=res,
                           origin=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0)))


def corridor_with_ghost():
    grid = np.zeros((40, 40), np.int16)
    grid[:, 35] = 100          # wall at x = 3.5 m
    grid[20, 20] = 100         # ghost (person) at (2.05, 2.05)
    return grid


def scan_from(origin, angles, ranges, res=0.1, margin=0.15):
    ox, oy = origin
    angles = np.asarray(angles, float)
    ranges = np.asarray(ranges, float)
    pass_xy = ray_cells(ox, oy, angles, np.clip(ranges - margin, 0, None), res)
    hit_xy = (ox + ranges * np.cos(angles), oy + ranges * np.sin(angles))
    return pass_xy, hit_xy


def test_ghost_cleared_after_two_scans_wall_kept():
    grid, inf = corridor_with_ghost(), info()
    c = SeenThroughClearing(min_clear_scans=2, hold_s=100.0, protect_radius_cells=2)
    # Beam along y = 2.05 from x = 0.05 to the wall: passes the ghost, hits the wall.
    p, h = scan_from((0.05, 2.05), [0.0], [3.45])
    c.update(grid, inf, 0.0, p, h)
    assert c.apply(grid, 0.0)[20, 20] == 100          # one scan is not enough
    c.update(grid, inf, 1.0, p, h)
    out = c.apply(grid, 1.0)
    assert out[20, 20] == 0                            # seen through twice: cleared
    assert (out[:, 35] == 100).all()                   # wall untouched
    assert c.apply(grid, 200.0)[20, 20] == 100         # hold expired


def test_hit_on_cleared_cell_restores_it():
    grid, inf = corridor_with_ghost(), info()
    c = SeenThroughClearing(min_clear_scans=1, hold_s=100.0, protect_radius_cells=1)
    p, h = scan_from((0.05, 2.05), [0.0], [3.45])
    c.update(grid, inf, 0.0, p, h)
    assert c.apply(grid, 0.5)[20, 20] == 0
    # The person is back: the beam now ends on the ghost cell.
    p, h = scan_from((0.05, 2.05), [0.0], [2.0])
    c.update(grid, inf, 1.0, p, h)
    assert c.apply(grid, 1.0)[20, 20] == 100


def test_cleanup_removes_floating_blob_keeps_walls():
    px = np.full((40, 40), FREE, np.uint8)
    px[:, :3] = UNKNOWN
    px[:, 3] = OCC                      # wall touching unknown space
    px[20:22, 20:22] = OCC              # 4-cell blob in free space (0.01 m2 at 0.05 m)
    px[5:30, 30] = OCC                  # long free-standing shelf, 25 cells = 0.0625 m2
    out, clusters, cells = clean_floating_blobs(px, 0.05, max_area_m2=0.03, min_wall_gap_m=0.3)
    assert clusters == 1 and cells == 4
    assert (out[20:22, 20:22] == FREE).all()
    assert (out[:, 3] == OCC).all() and (out[5:30, 30] == OCC).all()


def test_cleanup_keeps_wall_fragments_and_shadowed_person():
    px = np.full((60, 60), FREE, np.uint8)
    px[:, 10] = OCC                      # long wall
    px[30, 11] = OCC                     # 1-cell fragment touching the wall
    px[20, 12] = OCC                     # 1-cell fragment 2 cells (0.1 m) from the wall
    px[30:32, 40:42] = OCC               # person blob, 1.5 m from the wall
    px[30:32, 42:45] = UNKNOWN           # its LiDAR shadow
    out, clusters, cells = clean_floating_blobs(px, 0.05, max_area_m2=0.03, min_wall_gap_m=0.3)
    assert (clusters, cells) == (1, 4)
    assert out[20, 12] == OCC and out[30, 11] == OCC
    assert (out[30:32, 40:42] == FREE).all()
