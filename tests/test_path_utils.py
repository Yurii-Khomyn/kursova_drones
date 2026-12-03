import pytest
from drone_nav.core.grid_map import GridMap, OCCUPIED
from drone_nav.core.path_utils import (remove_collinear, line_of_sight, smooth, smooth_once,
                                       smooth_until_stable, path_length, count_turns)


def grid(n=10):
    return GridMap.empty(n, n, 1.0)


def test_remove_collinear():
    assert remove_collinear([(0, 0), (1, 0), (2, 0), (2, 1), (2, 2)]) == [(0, 0), (2, 0), (2, 2)]
    assert remove_collinear([(0, 0), (1, 1)]) == [(0, 0), (1, 1)]


def test_line_of_sight_clear_and_blocked():
    g = grid()
    assert line_of_sight(g, (0, 0), (9, 9))
    g.data[5, 5] = OCCUPIED
    assert not line_of_sight(g, (0, 0), (9, 9))


def test_line_of_sight_blocks_corner_cut():
    g = grid(3)
    g.data[0, 1] = OCCUPIED
    assert not line_of_sight(g, (0, 0), (1, 1))


def test_smooth_shortcuts_staircase():
    g = grid()
    stairs = [(0, 0), (1, 0), (1, 1), (2, 1), (2, 2), (3, 2), (3, 3)]
    out = smooth_until_stable(g, stairs)
    assert out[0] == (0, 0) and out[-1] == (3, 3) and len(out) <= 3


def test_smooth_keeps_obstacle_detour():
    g = grid()
    g.data[0:9, 5] = OCCUPIED
    path = [(0, 0), (4, 0), (4, 9), (6, 9), (6, 0), (9, 0)]
    out = smooth_until_stable(g, path)
    for a, b in zip(out, out[1:]):
        assert line_of_sight(g, a, b)
    assert len(out) >= 4


def test_smooth_modes():
    g = grid()
    path = [(0, 0), (1, 0), (1, 1), (2, 1), (2, 2)]
    assert smooth(g, path, "off") == path
    assert smooth(g, path, "once")[-1] == (2, 2)
    assert smooth(g, path, "until_stable")[-1] == (2, 2)
    with pytest.raises(ValueError):
        smooth(g, path, "bad")


def test_smooth_short_path_unchanged():
    assert smooth_once(grid(), [(0, 0), (1, 0)]) == [(0, 0), (1, 0)]


def test_length_and_turns():
    pts = [(0, 0), (3, 0), (3, 4)]
    assert path_length(pts) == 7
    assert count_turns(pts) == 1
    assert count_turns([(0, 0), (1, 0), (2, 0)]) == 0
    assert count_turns([(0, 0), (1, 0), (0, 0)]) == 1
