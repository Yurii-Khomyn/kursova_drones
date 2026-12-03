import math
from drone_nav.core.dijkstra import plan, SQRT2
from drone_nav.core.grid_map import GridMap, OCCUPIED


def grid(n=10):
    return GridMap.empty(n, n, 1.0)


def test_straight_line_cost():
    r = plan(grid(), (0, 0), (5, 0))
    assert r.found and r.cost == 5 and r.straight_moves == 5 and r.diagonal_moves == 0


def test_diagonal_cost():
    r = plan(grid(), (0, 0), (3, 3))
    assert r.found and abs(r.cost - 3 * SQRT2) < 1e-9 and r.diagonal_moves == 3


def test_start_equals_goal():
    r = plan(grid(), (2, 2), (2, 2))
    assert r.found and r.path == [(2, 2)] and r.cost == 0


def test_blocked_goal_or_start():
    g = grid()
    g.data[0, 5] = OCCUPIED
    assert not plan(g, (0, 0), (5, 0)).found
    assert not plan(g, (5, 0), (0, 0)).found


def test_detour_around_wall():
    g = grid()
    g.data[0:9, 5] = OCCUPIED  # стіна з проходом знизу
    r = plan(g, (0, 0), (9, 0))
    assert r.found and (5, 9) in r.path
    assert all(not g.is_blocked(c) for c in r.path)


def test_no_path_returns_not_found():
    g = grid()
    g.data[:, 5] = OCCUPIED
    r = plan(g, (0, 0), (9, 0))
    assert not r.found and r.expanded > 0


def test_no_corner_cutting():
    g = grid(3)
    g.data[0, 1] = OCCUPIED
    g.data[1, 0] = OCCUPIED
    # діагональ (0,0)->(1,1) проходить між двома зайнятими клітинами
    assert not plan(g, (0, 0), (1, 1)).found


def test_corner_of_single_obstacle_forbidden():
    g = grid(3)
    g.data[0, 1] = OCCUPIED  # одна клітина збоку
    r = plan(g, (0, 0), (1, 1))
    assert r.found and r.diagonal_moves == 0 and r.cost == 2


def test_unknown_blocked_option():
    g = grid(3)
    g.data[:, 1] = -1
    assert plan(g, (0, 0), (2, 0), unknown_blocked=False).found
    assert not plan(g, (0, 0), (2, 0), unknown_blocked=True).found


def test_optimal_among_alternatives():
    g = grid(5)
    r = plan(g, (0, 0), (4, 2))
    assert abs(r.cost - (2 * SQRT2 + 2)) < 1e-9


def test_dijkstra_expands_more_than_straight_distance():
    r = plan(grid(30), (0, 0), (29, 0))
    assert r.expanded > 29  # h = 0: розгортається вся область навколо старту
