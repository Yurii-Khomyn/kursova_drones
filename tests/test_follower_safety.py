import math

from drone_nav.core.follower import PathFollower
from drone_nav.core.grid_map import GridMap, OCCUPIED
from drone_nav.core import safety


def test_follower_no_path():
    f = PathFollower(0.8)
    assert not f.has_path and f.command((0, 0)) == (0.0, 0.0) and f.heading((0, 0)) is None
    assert f.remaining((0, 0)) == []


def test_follower_full_speed_far_from_goal():
    f = PathFollower(0.8)
    f.set_path([(0, 0), (10, 0)])
    vx, vy = f.command((0, 0))
    assert math.isclose(vx, 0.8) and vy == 0
    assert math.isclose(f.heading((0, 0)), 0.0)


def test_follower_slows_down_near_goal():
    f = PathFollower(0.8, slowdown_gain=1.0)
    f.set_path([(0, 0), (10, 0)])
    vx, _ = f.command((9.7, 0))
    assert math.isclose(vx, 0.3)


def test_follower_does_not_slow_at_corner():
    f = PathFollower(0.8)
    f.set_path([(0, 0), (5, 0), (5, 5)])
    vx, vy = f.command((4.9, 0))  # біля повороту: вершину пройдено, рух уже на (5,5)
    assert f.index == 2 and math.isclose(math.hypot(vx, vy), 0.8)


def test_follower_at_goal_returns_zero():
    f = PathFollower(0.8)
    f.set_path([(0, 0), (1, 0)])
    assert f.command((1, 0)) == (0.0, 0.0)
    single = PathFollower(0.8)
    single.set_path([(2, 2)])
    assert single.index == 0


def test_min_range_filters_invalid():
    assert safety.min_range([0.01, float("inf"), 3.0, float("nan"), 2.0], 0.1, 10) == 2.0
    assert safety.min_range([float("inf")], 0.1, 10) == math.inf


def test_sector_min():
    ranges = [1.0, 5.0, 5.0, 0.5]  # кути 0, 90, 180, 270 градусів
    inc = math.pi / 2
    assert safety.min_range_in_sector(ranges, 0.0, inc, 0.1, 10, 0.0, 0.3) == 1.0
    assert safety.min_range_in_sector(ranges, 0.0, inc, 0.1, 10, math.pi, 0.3) == 5.0
    assert safety.min_range_in_sector(ranges, 0.0, inc, 0.1, 10, -math.pi / 2, 0.3) == 0.5
    assert safety.min_range_in_sector([float("inf")], 0.0, inc, 0.1, 10, 0.0, 0.3) == math.inf


def test_yaw():
    assert math.isclose(safety.yaw_from_quaternion(0, 0, math.sin(0.5), math.cos(0.5)), 1.0)


def test_path_blocked():
    g = GridMap.empty(50, 50, 0.1)
    assert not safety.path_blocked(g, [(0.5, 0.5), (4.5, 0.5)])
    g.data[5, 25] = OCCUPIED
    assert safety.path_blocked(g, [(0.5, 0.5), (4.5, 0.5)])
    # перешкода біля самого дрона ігнорується
    assert not safety.path_blocked(g, [(2.55, 0.55), (2.55, 4.0)])
    # поза картою — не блокує
    assert not safety.path_blocked(g, [(10, 10), (20, 20)])
