"""Повний цикл планування одного відрізка маршруту, незалежний від ROS."""
import math
import time
from dataclasses import dataclass, field

from drone_nav.core import dijkstra
from drone_nav.core.goal_adjust import (closest_reachable_cell, nearest_free_cell,
                                        nearest_reachable_goal)
from drone_nav.core.path_utils import count_turns, path_length, smooth

# Заміна алгоритму = новий запис тут (NFR-8); сигнатура: plan(grid, start, goal, unknown_blocked).
ALGORITHMS = {"dijkstra": dijkstra.plan}


@dataclass
class LegPlan:
    found: bool
    points: list = field(default_factory=list)   # згладжений шлях, світові координати
    goal: tuple = None                            # фактична ціль (після можливого зсуву)
    goal_shift: float = 0.0
    length: float = 0.0
    planning_ms: float = 0.0
    expanded: int = 0
    straight_moves: int = 0
    diagonal_moves: int = 0
    turns: int = 0
    reason: str = ""
    partial: bool = False   # шлях веде лише до найближчої досяжної точки, не до цілі


def plan_leg(grid, start_xy, goal_xy, *, margin, smoothing="until_stable",
             max_goal_shift=1.0, next_xy=None, unknown_blocked=False, algorithm="dijkstra",
             allow_partial=False, min_progress=0.5):
    started = time.perf_counter()
    inflated = grid.inflated(margin)
    start = nearest_free_cell(inflated, grid.world_to_cell(*start_xy), margin + grid.resolution,
                              unknown_blocked)
    if start is None:
        return LegPlan(False, reason="start is inside an obstacle")
    toward = inflated.world_to_cell(*next_xy) if next_xy else None
    goal = nearest_reachable_goal(inflated, start, inflated.world_to_cell(*goal_xy),
                                  max_goal_shift, unknown_blocked, toward)
    partial = False
    if goal is None and allow_partial:
        # До цілі шляху ще немає: летимо до найближчої досяжної точки, оглядаємо нову ділянку.
        goal = closest_reachable_cell(inflated, start, inflated.world_to_cell(*goal_xy), unknown_blocked)
        if goal is not None and math.dist(inflated.cell_to_world(goal), start_xy) < min_progress:
            goal = None  # ближче підлетіти вже не можна
        partial = goal is not None
    if goal is None:
        return LegPlan(False, reason="goal unreachable", planning_ms=_ms(started))
    goal_world = tuple(goal_xy) if goal == inflated.world_to_cell(*goal_xy) else inflated.cell_to_world(goal)
    result = ALGORITHMS[algorithm](inflated, start, goal, unknown_blocked)
    if not result.found:
        return LegPlan(False, reason="no path found", expanded=result.expanded,
                       planning_ms=_ms(started))
    cells = smooth(inflated, result.path, smoothing, unknown_blocked)
    points = [tuple(start_xy)] + [inflated.cell_to_world(c) for c in cells[1:-1]] + [goal_world]
    shift = ((goal_world[0] - goal_xy[0]) ** 2 + (goal_world[1] - goal_xy[1]) ** 2) ** 0.5
    return LegPlan(True, points, goal_world, round(shift, 3), path_length(points), _ms(started),
                   result.expanded, result.straight_moves, result.diagonal_moves, count_turns(points),
                   partial=partial)


def _ms(started):
    return (time.perf_counter() - started) * 1000.0
