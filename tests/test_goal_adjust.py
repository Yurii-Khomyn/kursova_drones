from drone_nav.core.goal_adjust import reachable_cells, nearest_reachable_goal
from drone_nav.core.grid_map import GridMap, OCCUPIED


def corridor():
    """Дві кімнати, розділені стіною x=5 з проходом у рядку 9."""
    g = GridMap.empty(11, 10, 1.0)
    g.data[0:9, 5] = OCCUPIED
    return g


def test_reachable_includes_other_room_through_gap():
    cells = reachable_cells(corridor(), (0, 0))
    assert (10, 0) in cells and (5, 0) not in cells


def test_reachable_from_blocked_start_is_empty():
    assert reachable_cells(corridor(), (5, 0)) == set()


def test_reachable_goal_unchanged():
    assert nearest_reachable_goal(corridor(), (0, 0), (8, 3), 2.0) == (8, 3)


def test_goal_in_wall_moves_to_neighbour():
    assert nearest_reachable_goal(corridor(), (0, 0), (5, 3), 1.0) in {(4, 3), (6, 3)}


def test_tie_broken_toward_next_point():
    g = corridor()
    assert nearest_reachable_goal(g, (0, 0), (5, 3), 1.0, toward=(10, 3)) == (6, 3)
    assert nearest_reachable_goal(g, (0, 0), (5, 3), 1.0, toward=(0, 3)) == (4, 3)


def test_unreachable_side_is_not_chosen():
    g = GridMap.empty(11, 10, 1.0)
    g.data[:, 5] = OCCUPIED  # повна стіна, правий бік недосяжний
    assert nearest_reachable_goal(g, (0, 0), (5, 3), 1.0, toward=(10, 3)) == (4, 3)


def test_no_candidate_within_radius():
    g = GridMap.empty(11, 10, 1.0)
    g.data[:, 4:7] = OCCUPIED
    assert nearest_reachable_goal(g, (0, 0), (6, 3), 1.0) is None


def test_nearest_free_cell():
    from drone_nav.core.goal_adjust import nearest_free_cell
    g = corridor()
    assert nearest_free_cell(g, (0, 0), 1.0) == (0, 0)
    assert nearest_free_cell(g, (5, 3), 1.0) in {(4, 3), (6, 3)}
    full = GridMap.empty(5, 5, 1.0)
    full.data[:] = OCCUPIED
    assert nearest_free_cell(full, (2, 2), 1.0) is None


def test_closest_reachable_cell():
    from drone_nav.core.goal_adjust import closest_reachable_cell
    g = GridMap.empty(11, 10, 1.0)
    g.data[:, 5] = OCCUPIED  # стіна без проходу
    assert closest_reachable_cell(g, (0, 0), (9, 3)) == (4, 3)
    assert closest_reachable_cell(g, (5, 0), (9, 3)) is None
