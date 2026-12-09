import math
from drone_nav.core import obstacles as ob
from drone_nav.core.metrics import MetricsCollector, append_csv, FIELDS
from drone_nav.core.grid_map import GridMap
from drone_nav.core.dijkstra import plan


def test_seed_reproducible_and_different(route):
    ROUTE = route
    a = ob.generate(ROUTE, 3, seed=1, keep_away=ROUTE)
    assert a == ob.generate(ROUTE, 3, seed=1, keep_away=ROUTE)
    assert a != ob.generate(ROUTE, 3, seed=2, keep_away=ROUTE)


def test_constraints_respected(route):
    ROUTE = route
    for seed in range(30):
        obs = ob.generate(ROUTE, 3, seed, keep_away=ROUTE)
        assert len(obs) == 3
        for o in obs:
            assert all(math.dist((o.x, o.y), v) >= 1.2 for v in ROUTE)
            assert ob.distance_to_route((o.x, o.y), ROUTE) <= 0.41
        for i, a in enumerate(obs):
            for b in obs[i + 1:]:
                assert math.dist((a.x, a.y), (b.x, b.y)) >= 1.0


def test_count_limited_when_impossible():
    assert len(ob.generate([(0, 0), (0.5, 0)], 5, 1, keep_away=[(0, 0), (0.5, 0)])) == 0
    assert ob.generate([(1, 1), (1, 1)], 3, 1) == []


def test_distance_helpers():
    assert ob.point_segment_distance((0, 1), (-1, 0), (1, 0)) == 1
    assert ob.point_segment_distance((3, 0), (0, 0), (0, 0)) == 3
    assert ob.point_segment_distance((5, 0), (0, 0), (1, 0)) == 4


def test_bounds_and_sdf():
    o = ob.Obstacle(1, 2, 0.4, 0.6)
    assert o.bounds() == (0.8, 1.7, 1.2, 2.3)
    sdf = ob.to_sdf(o, "obstacle_0")
    assert 'name="obstacle_0"' in sdf and "<size>0.4 0.6 3.0</size>" in sdf and "<pose>1 2 1.5" in sdf


def test_accept_callback_rejects_candidates():
    assert ob.generate([(0, 0), (10, 0)], 2, 1, accept=lambda o, placed: False) == []
    only_right = ob.generate([(0, 0), (10, 0)], 2, 1, accept=lambda o, placed: o.x > 5)
    assert len(only_right) == 2 and all(o.x > 5 for o in only_right)


def test_path_always_exists_with_random_obstacles(route):
    """Інтеграційна перевірка: випадкові перешкоди не відрізають дрон від цілі."""
    ROUTE = route
    for seed in range(20):
        g = GridMap.empty(160, 100, 0.1, origin_x=-9.0, origin_y=-5.0)
        for o in ob.generate(ROUTE, 3, seed, keep_away=ROUTE):
            g.set_rect(*o.bounds())
        inflated = g.inflated(0.5)
        for a, b in zip(ROUTE, ROUTE[1:]):
            r = plan(inflated, inflated.world_to_cell(*a), inflated.world_to_cell(*b))
            assert r.found, f"seed {seed}: шлях {a}->{b} відсутній"


def test_metrics_collector(tmp_path):
    m = MetricsCollector(0.8)
    m.add_plan(6.0, 7.5, 200, 12, 3, 2, is_replan=False)   # відрізок 1
    m.add_plan(4.0, 5.0, 200, 8, 2, 1, is_replan=False)    # відрізок 2
    m.add_plan(4.0, 7.5, 100, 8, 2, 1, is_replan=True)
    for p in [(0, 0), (0.01, 0.0), (3, 4), (3.02, 4.0)]:  # дрібні кроки - шум, не рахуються
        m.add_position(p)
    m.add_lidar_min(0.02)  # шум відкидається
    m.add_lidar_min(float("inf"))
    m.add_lidar_min(1.4)
    m.add_lidar_min(0.9)
    m.add_point_error(0.1)
    m.add_point_error(0.05)
    row = m.finish(55.123, True)
    assert row["replans"] == 1 and row["expanded_cells"] == 500 and row["planning_time_ms"] == 20.0
    assert row["straight_moves"] == 20 and row["diagonal_moves"] == 5 and row["turns"] == 3
    assert row["planned_length_m"] == 10.0 and row["travelled_m"] == 5.0
    assert row["min_obstacle_distance_m"] == 0.9 and row["max_point_error_m"] == 0.1
    assert row["success"] == "так"
    f = tmp_path / "r.csv"
    append_csv(str(f), row)
    append_csv(str(f), row)
    assert len(f.read_text(encoding="utf-8").strip().splitlines()) == 3
    assert set(row) == set(FIELDS)


def test_metrics_no_lidar_data():
    row = MetricsCollector(1.0).finish(1, False)
    assert row["min_obstacle_distance_m"] == "" and row["success"] == "ні"


def test_subpath():
    pts = [(0, 0), (4, 0), (4, 4)]
    assert ob.subpath(pts, 1, 3) == [(1, 0), (3, 0)]
    assert ob.subpath(pts, 3, 6) == [(3, 0), (4, 0), (4, 2)]
    assert ob.subpath(pts, 10, 12) == []
    assert ob.subpath([(0, 0), (0, 0), (2, 0)], 0.5, 1.0) == [(0.5, 0), (1.0, 0)]
