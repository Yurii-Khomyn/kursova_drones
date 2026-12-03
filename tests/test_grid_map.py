import numpy as np
from drone_nav.core.grid_map import GridMap, OCCUPIED, UNKNOWN


def make():
    return GridMap.empty(20, 10, 0.5, origin_x=-2.0, origin_y=-1.0)


def test_world_cell_roundtrip():
    g = make()
    cell = g.world_to_cell(0.1, 0.1)
    assert cell == (4, 2)
    x, y = g.cell_to_world(cell)
    assert abs(x - 0.25) < 1e-9 and abs(y - 0.25) < 1e-9


def test_negative_coordinates_use_floor():
    g = make()
    assert g.world_to_cell(-2.01, -1.01) == (-1, -1)


def test_out_of_bounds_is_blocked():
    g = make()
    assert g.is_blocked((-1, 0)) and g.is_blocked((20, 0)) and g.is_blocked((0, 10))


def test_unknown_handling():
    g = make()
    g.data[0, 0] = UNKNOWN
    assert not g.is_blocked((0, 0))
    assert g.is_blocked((0, 0), unknown_blocked=True)


def test_from_flat():
    g = GridMap.from_flat(2, 2, 1.0, 0, 0, [0, 100, -1, 0])
    assert g.is_blocked((1, 0)) and not g.is_blocked((0, 0))


def test_set_rect_and_clipping():
    g = make()
    g.set_rect(-10, -10, -1.0, -0.5)
    assert g.is_blocked((0, 0)) and g.is_blocked((2, 1))
    g.set_rect(50, 50, 60, 60)  # повністю поза картою
    assert int((g.data == OCCUPIED).sum()) > 0


def test_inflation_grows_obstacle():
    g = make()
    g.data[5, 10] = OCCUPIED
    inflated = g.inflated(1.0)  # 2 клітини
    assert inflated.is_blocked((12, 5)) and inflated.is_blocked((10, 7))
    assert not inflated.is_blocked((13, 5))
    assert not g.is_blocked((12, 5))  # оригінал не змінено


def test_inflation_zero_margin_keeps_map():
    g = make()
    g.data[3, 3] = OCCUPIED
    assert int((g.inflated(0.0).data == OCCUPIED).sum()) == 1


def test_inflation_at_border():
    g = make()
    g.data[0, 0] = OCCUPIED
    assert g.inflated(1.0).is_blocked((2, 0))


def test_differs_on():
    a, b = make(), make()
    b.data[2, 2] = OCCUPIED
    assert a.differs_on(b, [(2, 2)])
    assert not a.differs_on(b, [(1, 1)])
