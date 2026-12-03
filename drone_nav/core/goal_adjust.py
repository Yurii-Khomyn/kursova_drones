"""Зсув недосяжної цілі (у стіні або в безпечній зоні) до найближчої досяжної клітини."""
import math
from collections import deque

from drone_nav.core.dijkstra import NEIGHBOURS, diagonal_allowed


def reachable_cells(grid, start, unknown_blocked=False):
    """Усі вільні клітини, до яких можна дійти від старту з тими ж правилами руху, що й у Dijkstra."""
    if grid.is_blocked(start, unknown_blocked):
        return set()
    seen = {start}
    queue = deque([start])
    while queue:
        cell = queue.popleft()
        for dc, dr, _ in NEIGHBOURS:
            nxt = (cell[0] + dc, cell[1] + dr)
            if nxt in seen or grid.is_blocked(nxt, unknown_blocked):
                continue
            if dc and dr and not diagonal_allowed(grid, cell, dc, dr, unknown_blocked):
                continue
            seen.add(nxt)
            queue.append(nxt)
    return seen


def nearest_reachable_goal(grid, start, goal, max_shift_m, unknown_blocked=False, toward=None):
    """Повертає ціль без змін, якщо вона досяжна; інакше найближчу досяжну клітину
    в радіусі max_shift_m; None, якщо такої немає.

    toward — клітина наступної точки маршруту: з однаково близьких кандидатів береться
    той, що лежить у бік продовження маршруту (а не за стіною позаду).
    """
    reachable = reachable_cells(grid, start, unknown_blocked)
    if goal in reachable:
        return goal
    radius = int(math.ceil(max_shift_m / grid.resolution))
    best, best_key = None, (math.inf, math.inf)
    for dr in range(-radius, radius + 1):
        for dc in range(-radius, radius + 1):
            cell = (goal[0] + dc, goal[1] + dr)
            dist = round(math.hypot(dc, dr) * grid.resolution, 6)
            if dist > max_shift_m or cell not in reachable:
                continue
            key = (dist, math.dist(cell, toward) if toward else 0.0)
            if key < best_key:
                best, best_key = cell, key
    return best
