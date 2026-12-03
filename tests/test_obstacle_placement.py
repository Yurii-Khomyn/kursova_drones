import math

from drone_nav.core import obstacle_placement as op
from drone_nav.core.obstacles import Obstacle
from drone_nav.core.planning import plan_leg

from test_world_and_planning import MAZE

WALLS = [(min(a, c) - 0.1, min(b, d) - 0.1, max(a, c) + 0.1, max(b, d) + 0.1) for a, b, c, d in MAZE]


def targets(route_offsets):
    return [(-dx, -dy) for dx, dy in route_offsets]


def test_static_obstacles_keep_route_passable(route_offsets):
    tg = targets(route_offsets)
    for seed in (1, 2):
        placed = op.place_static(WALLS, (0.0, 0.0), tg, 2, seed, margin=0.5)
        assert len(placed) == 2
        for o in placed:
            assert op.clear_of_walls(WALLS, o, 0.1)
            assert all(math.dist((o.x, o.y), p) >= 1.2 for p in [(0.0, 0.0)] + tg)
        assert op.route_points(op.known_grid(WALLS, placed, 0.1), (0.0, 0.0), tg, 0.5, 1.0)


def test_static_obstacles_are_on_route(route_offsets):
    from drone_nav.core.obstacles import distance_to_route
    tg = targets(route_offsets)
    path = op.route_points(op.known_grid(WALLS, [], 0.1), (0.0, 0.0), tg, 0.5, 1.0)
    for o in op.place_static(WALLS, (0.0, 0.0), tg, 2, 5, margin=0.5):
        assert distance_to_route((o.x, o.y), path) <= 0.41  # бічний розкид не більше 0.4 м


def test_static_impossible_route_returns_empty():
    closed = WALLS + [(-1.2, -11.0, 11.0, 11.0)]  # дрон замурований
    assert op.place_static(closed, (0.0, 0.0), [(-4.6, -0.5)], 2, 1, margin=0.5) == []


def test_dynamic_obstacle_ahead_of_drone(route_offsets):
    tg = targets(route_offsets)
    for seed in (1, 2):
        o = op.place_dynamic(WALLS, [], (0.0, 0.0), tg[0], tg, seed, margin=0.5)
        assert o is not None and math.dist((o.x, o.y), (0.0, 0.0)) >= 1.2
        assert plan_leg(op.known_grid(WALLS, [o], 0.1), (0.0, 0.0), tg[0], margin=0.5).found


def test_dynamic_none_when_leg_too_short():
    assert op.place_dynamic(WALLS, [], (-6.0, 1.4), (-6.4, 1.4), [], 1, margin=0.5) is None


def test_dynamic_none_when_no_path():
    walls = WALLS + [(-3.0, -11.0, -2.0, 11.0)]
    assert op.place_dynamic(walls, [], (0.0, 0.0), (-4.6, -0.5), [], 1, margin=0.5) is None


def test_clear_of_walls():
    assert not op.clear_of_walls(WALLS, Obstacle(-1.0, 2.0, 0.4, 0.4), 0.1)
    assert op.clear_of_walls(WALLS, Obstacle(-2.5, 2.0, 0.4, 0.4), 0.1)
