import math
from types import SimpleNamespace

import numpy as np

from yumi_exploration_sim.scan_merger import merge_scans
from yumi_exploration_sim.scan_noise import add_artefacts


def test_noise_disabled_is_identity():
    r = [1.0, 2.0, math.inf, 3.0]
    out = add_artefacts(r, np.random.default_rng(1), 0.15, 16.0)
    assert np.array_equal(out, np.array(r, dtype=np.float32))


def test_veil_points_lie_between_edge_ranges():
    r = [1.0] * 10 + [5.0] * 10
    out = add_artefacts(r, np.random.default_rng(2), 0.15, 16.0, veil_probability=1.0)
    changed = out[10:13]
    assert np.all((changed >= 1.0) & (changed <= 5.0))
    assert np.any(changed < 5.0)


def test_speckle_is_short_range():
    r = [10.0] * 2000
    out = add_artefacts(r, np.random.default_rng(3), 0.15, 16.0,
                        speckle_probability=0.05, speckle_max_range=3.0)
    spk = out[out < 10.0]
    assert spk.size > 0 and np.all((spk >= 0.15) & (spk <= 3.0))


def test_merge_projects_into_base_frame():
    scan = SimpleNamespace(ranges=[1.0], angle_min=0.0, angle_increment=0.1,
                           range_min=0.1, range_max=10.0)
    # Sensor at (2, 0) facing backwards: the hit lands at (1, 0), i.e. angle 0, range 1.
    out = merge_scans([scan], [(2.0, 0.0, math.pi)], -math.pi, 0.01, 629, 0.15, 16.0)
    i = int(np.argmin(out))
    assert abs(out[i] - 1.0) < 1e-6 and abs(-math.pi + i * 0.01) < 0.02


def test_self_box_removes_body_points():
    scan = SimpleNamespace(ranges=[0.3, 3.0], angle_min=0.0, angle_increment=math.pi / 2,
                           range_min=0.1, range_max=10.0)
    out = merge_scans([scan], [(0.0, 0.0, 0.0)], -math.pi, 0.01, 629, 0.15, 16.0,
                      self_box=(0.57, 0.49))
    finite = out[np.isfinite(out)]
    assert finite.size == 1 and abs(finite[0] - 3.0) < 1e-6


def test_person_patrol_ping_pong():
    from yumi_exploration_sim.person_patrol import patrol_position
    wp = [0.0, 0.0, 10.0, 0.0]
    assert patrol_position(wp, 1.0, 2.0, 0.0) == (0.0, 0.0)
    x, _ = patrol_position(wp, 1.0, 2.0, 5.0)
    assert abs(x - 5.0) < 1e-9
    x, _ = patrol_position(wp, 1.0, 2.0, 11.0)        # pausing at B
    assert abs(x - 10.0) < 1e-9
    x, _ = patrol_position(wp, 1.0, 2.0, 17.0)        # walking back
    assert abs(x - 5.0) < 1e-9
