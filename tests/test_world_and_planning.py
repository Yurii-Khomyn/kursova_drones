import math

import pytest

from drone_nav.core.grid_map import GridMap, OCCUPIED, UNKNOWN, FREE
from drone_nav.core.planning import plan_leg
from drone_nav.core.world_walls import load_walls, walls_to_grid
from drone_nav.core.safety import path_blocked

SDF = """<sdf version="1.9"><world name="w">
<model name="maze"><static>true</static>
  <link name="a"><pose>-1 -1 0 0 0 0</pose>
    <collision name="c"><pose>2 0 1 0 0 0</pose><geometry><box><size>4 0.2 2</size></box></geometry></collision></link>
  <link name="b"><pose degrees="true">0 0 0 0 0 90</pose>
    <collision name="c"><pose>1 0 1 0 0 0</pose><geometry><box><size>2 0.2 2</size></box></geometry></collision></link>
  <link name="no_box"><collision name="c"><geometry><sphere><radius>1</radius></sphere></geometry></collision></link>
</model>
<model name="other"><link name="x"><collision name="c"><geometry><box><size>9 9 9</size></box></geometry></collision></link></model>
</world></sdf>"""

# Стіни світу maze.sdf з ardupilot_gz (центральні лінії), товщина 0.2 м.
MAZE = [(-10, -10, -10, 10), (-10, -10, 10, -10), (10, -10, 10, 7), (-10, 10, 10, 10),
        (-7, -7, 10, -7), (-7, -7, -7, 7), (-4, -4, 10, -4), (-4, -4, -4, 4), (-1, -1, 10, -1),
        (-1, -1, -1, 7), (-4, 7, -4, 10), (-1, 4, 1, 4), (2, 7, 10, 7), (5, 2, 5, 7)]


def maze_grid():
    return walls_to_grid([(min(a, c) - 0.1, min(b, d) - 0.1, max(a, c) + 0.1, max(b, d) + 0.1)
                          for a, b, c, d in MAZE], 0.1)


def test_load_walls_rotation_and_thickness():
    walls = load_walls(SDF)
    assert walls == [(-1.0, -1.1, 3.0, -0.9), (-0.1, 0.0, 0.1, 2.0)]


def test_walls_to_grid():
    g = walls_to_grid(load_walls(SDF), 0.1, padding=0.5)
    assert g.is_blocked(g.world_to_cell(1.0, -1.0)) and not g.is_blocked(g.world_to_cell(1.0, 0.5))


def test_overlay_downsamples_slam_map():
    slam = GridMap.from_flat(4, 2, 0.05, 0.0, 0.0, [0, 0, 100, -1, 0, 0, 0, -1])
    plan_grid = GridMap.empty(4, 4, 0.1, -0.1, -0.1)
    plan_grid.data[:] = UNKNOWN
    plan_grid.overlay(slam)
    assert plan_grid.value((1, 1)) == FREE
    assert plan_grid.value((2, 1)) == OCCUPIED  # одна зайнята клітина з чотирьох -> зайнята
    assert plan_grid.value((0, 0)) == UNKNOWN


def test_overlay_empty_and_outside():
    plan_grid = GridMap.empty(2, 2, 0.1)
    plan_grid.overlay(GridMap.from_flat(1, 1, 0.1, 0, 0, [-1]))
    plan_grid.overlay(GridMap.from_flat(1, 1, 0.1, 50, 50, [100]))
    assert int((plan_grid.data == OCCUPIED).sum()) == 0


def test_plan_leg_straight_keeps_exact_goal():
    g = GridMap.empty(50, 50, 0.1)
    leg = plan_leg(g, (0.5, 0.5), (4.0, 0.55), margin=0.3)
    assert leg.found and leg.goal == (4.0, 0.55) and leg.goal_shift == 0.0
    assert leg.points[0] == (0.5, 0.5) and len(leg.points) == 2 and leg.turns == 0
    assert math.isclose(leg.length, math.dist((0.5, 0.5), (4.0, 0.55)))


def test_plan_leg_failures():
    g = GridMap.empty(50, 50, 0.1)
    g.data[:, 25] = OCCUPIED
    assert plan_leg(g, (0.5, 0.5), (4.0, 0.5), margin=0.3, max_goal_shift=0.5).reason == "goal unreachable"
    g2 = GridMap.empty(50, 50, 0.1)
    g2.data[:, :] = OCCUPIED
    assert plan_leg(g2, (0.5, 0.5), (4.0, 0.5), margin=0.3).reason == "start is inside an obstacle"


def test_plan_leg_not_found_when_algorithm_fails(monkeypatch):
    from drone_nav.core import planning
    from drone_nav.core.dijkstra import PlanResult
    monkeypatch.setitem(planning.ALGORITHMS, "dijkstra", lambda *a: PlanResult(False, expanded=7))
    leg = plan_leg(GridMap.empty(20, 20, 0.1), (0.5, 0.5), (1.5, 0.5), margin=0.1)
    assert not leg.found and leg.reason == "no path found" and leg.expanded == 7


@pytest.mark.parametrize("offsets_index", [0])
def test_r09_in_maze_point_in_wall_is_shifted(route_offsets, offsets_index):
    """Варіант 51 у світі maze: P4 лежить у стіні x=-7 і зсувається в бік P5."""
    g = maze_grid()
    targets = [(-dx, -dy) for dx, dy in route_offsets]
    position = (0.0, 0.0)
    total = 0.0
    for i, target in enumerate(targets):
        nxt = targets[i + 1] if i + 1 < len(targets) else None
        leg = plan_leg(g, position, target, margin=0.5, next_xy=nxt)
        assert leg.found, f"P{i + 1}: {leg.reason}"
        assert not path_blocked(g.inflated(0.45), leg.points)
        total += leg.length
        position = leg.goal
        if i == 3:
            assert leg.goal_shift > 0.5 and leg.goal[0] > -7.0
    assert 40 < total < 70


def test_plan_leg_partial_when_goal_behind_wall():
    g = GridMap.empty(60, 30, 0.1)
    g.data[:, 30] = OCCUPIED  # суцільна стіна x = 3.0
    assert not plan_leg(g, (0.5, 1.5), (5.5, 1.5), margin=0.3).found
    leg = plan_leg(g, (0.5, 1.5), (5.5, 1.5), margin=0.3, allow_partial=True)
    assert leg.found and leg.partial and 2.4 < leg.goal[0] < 3.0


def test_plan_leg_partial_fails_when_already_closest():
    g = GridMap.empty(60, 30, 0.1)
    g.data[:, 30] = OCCUPIED
    leg = plan_leg(g, (2.45, 1.55), (5.5, 1.55), margin=0.3, allow_partial=True)
    assert not leg.found and leg.reason == "goal unreachable"


def test_plan_leg_reachable_goal_is_not_partial():
    leg = plan_leg(GridMap.empty(50, 50, 0.1), (0.5, 0.5), (4.0, 0.5), margin=0.3, allow_partial=True)
    assert leg.found and not leg.partial
