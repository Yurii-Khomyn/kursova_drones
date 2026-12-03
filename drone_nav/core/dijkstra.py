"""Планувальник Dijkstra на 8-зв'язній сітці (варіант D: h(n) = 0)."""
import heapq
import math
from dataclasses import dataclass, field

SQRT2 = math.sqrt(2.0)

NEIGHBOURS = [
    (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
    (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2),
]


@dataclass
class PlanResult:
    found: bool
    path: list = field(default_factory=list)
    cost: float = 0.0
    expanded: int = 0
    straight_moves: int = 0
    diagonal_moves: int = 0


def diagonal_allowed(grid, cell, dc, dr, unknown_blocked):
    """Діагональ забороняється, якщо будь-яка з двох суміжних клітин зайнята."""
    col, row = cell
    return not (
        grid.is_blocked((col + dc, row), unknown_blocked)
        or grid.is_blocked((col, row + dr), unknown_blocked)
    )


def plan(grid, start, goal, unknown_blocked=False):
    if grid.is_blocked(start, unknown_blocked) or grid.is_blocked(goal, unknown_blocked):
        return PlanResult(found=False)

    best = {start: 0.0}
    parent = {}
    closed = set()
    queue = [(0.0, start)]
    expanded = 0

    while queue:
        cost, cell = heapq.heappop(queue)
        if cell in closed:
            continue
        closed.add(cell)
        expanded += 1
        if cell == goal:
            return _build_result(parent, start, goal, cost, expanded)
        for dc, dr, step in NEIGHBOURS:
            nxt = (cell[0] + dc, cell[1] + dr)
            if grid.is_blocked(nxt, unknown_blocked) or nxt in closed:
                continue
            if dc != 0 and dr != 0 and not diagonal_allowed(grid, cell, dc, dr, unknown_blocked):
                continue
            new_cost = cost + step
            if new_cost < best.get(nxt, math.inf):
                best[nxt] = new_cost
                parent[nxt] = cell
                heapq.heappush(queue, (new_cost, nxt))

    return PlanResult(found=False, expanded=expanded)


def _build_result(parent, start, goal, cost, expanded):
    path = [goal]
    while path[-1] != start:
        path.append(parent[path[-1]])
    path.reverse()
    straight = diagonal = 0
    for a, b in zip(path, path[1:]):
        if a[0] != b[0] and a[1] != b[1]:
            diagonal += 1
        else:
            straight += 1
    return PlanResult(True, path, cost, expanded, straight, diagonal)
