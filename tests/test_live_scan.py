import math

import numpy as np

from drone_nav.core.grid_map import GridMap, OCCUPIED, FREE
from drone_nav.core.live_scan import LiveScanLayer

N = 360
INC = 2 * math.pi / N


def scan_in_box(x, y, half=3.0, extra=None):
    """Дальності від точки (x, y) до стін квадрата [-half, half]^2 (+ опційна перешкода-стіна x = extra)."""
    ranges = []
    for i in range(N):
        a = i * INC
        c, s = math.cos(a), math.sin(a)
        ts = [t for t in ((half - x) / c if c > 1e-9 else math.inf, (-half - x) / c if c < -1e-9 else math.inf,
                          (half - y) / s if s > 1e-9 else math.inf, (-half - y) / s if s < -1e-9 else math.inf)]
        if extra is not None and c > 1e-9:
            t = (extra - x) / c
            if abs(y + s * t) < 0.3:
                ts.append(t)
        ranges.append(min(ts))
    return ranges


def grid():
    g = GridMap.empty(80, 80, 0.1, -4.0, -4.0)
    g.set_rect(-3.1, -3.1, 3.1, -2.9)   # справжні стіни квадрата
    g.set_rect(-3.1, 2.9, 3.1, 3.1)
    g.set_rect(-3.1, -3.1, -2.9, 3.1)
    g.set_rect(2.9, -3.1, 3.1, 3.1)
    return g


def test_phantom_wall_cleared_real_walls_kept():
    slam = grid()
    slam.set_rect(1.0, -2.0, 1.1, 2.0)   # фантомна стіна, якої в «світі» немає
    layer = LiveScanLayer(slam, confirm=3)
    for _ in range(3):
        layer.update(0.0, 0.0, 0.0, scan_in_box(0.0, 0.0), 0.0, INC, 10.0)
    layer.apply(slam)
    assert slam.value(slam.world_to_cell(1.05, 0.0)) == FREE
    assert slam.is_blocked(slam.world_to_cell(3.0, 0.0))  # справжня стіна лишилась


def test_not_cleared_before_confirm():
    slam = grid()
    slam.set_rect(1.0, -2.0, 1.1, 2.0)
    layer = LiveScanLayer(slam, confirm=3)
    layer.update(0.0, 0.0, 0.0, scan_in_box(0.0, 0.0), 0.0, INC, 10.0)
    layer.apply(slam)
    assert slam.is_blocked(slam.world_to_cell(1.05, 0.0))


def test_new_obstacle_after_clearing_becomes_occupied():
    slam = grid()
    layer = LiveScanLayer(slam, confirm=2)
    for _ in range(3):
        layer.update(0.0, 0.0, 0.0, scan_in_box(0.0, 0.0), 0.0, INC, 10.0)
    layer.update(0.0, 0.0, 0.0, scan_in_box(0.0, 0.0, extra=1.5), 0.0, INC, 10.0)
    layer.apply(slam)
    assert slam.value(slam.world_to_cell(1.55, 0.0)) == OCCUPIED


def test_yaw_rotates_rays():
    slam = grid()
    layer = LiveScanLayer(slam, confirm=1)
    ranges = [math.inf] * N
    ranges[0] = 2.05  # один промінь уперед
    layer.update(0.0, 0.0, math.pi / 2, ranges, 0.0, INC, 10.0)  # дрон дивиться на +y
    assert layer.hit[slam.world_to_cell(0.0, 2.05)[::-1]]
    assert int(layer.hit.sum()) == 1


def test_out_of_grid_ignored():
    slam = grid()
    layer = LiveScanLayer(slam)
    layer.update(50.0, 50.0, 0.0, [1.0] * N, 0.0, INC, 10.0)
    assert not layer.hit.any() and int(layer.free_count.sum()) == 0
    assert np.all(slam.data[slam.data != OCCUPIED] == FREE)
