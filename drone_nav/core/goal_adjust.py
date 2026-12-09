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

    toward - клітина наступної точки маршруту: серед кандидатів, не далших за найближчий
    більш ніж на одну клітину, береться той, що лежить у бік продовження маршруту
    (а не за стіною позаду).
    """
    reachable = reachable_cells(grid, start, unknown_blocked)
    if goal in reachable:
        return goal
    radius = int(math.ceil(max_shift_m / grid.resolution))
    candidates = []
    for dr in range(-radius, radius + 1):
        for dc in range(-radius, radius + 1):
            cell = (goal[0] + dc, goal[1] + dr)
            shift = math.hypot(dc, dr) * grid.resolution
            if shift <= max_shift_m + 1e-9 and cell in reachable:
                candidates.append((shift, cell))
    if not candidates:
        return None
    best_shift = min(shift for shift, _ in candidates)
    near = [(shift, cell) for shift, cell in candidates if shift <= best_shift + grid.resolution]
    if toward is None:
        return min(near)[1]
    return min(near, key=lambda item: (math.dist(item[1], toward), item[0]))[1]


def closest_reachable_cell(grid, start, goal, unknown_blocked=False):
    """Досяжна клітина, найближча до цілі (без обмеження відстані) - проміжна ціль,
    коли до самої цілі шляху на поточній карті ще немає."""
    reachable = reachable_cells(grid, start, unknown_blocked)
    if not reachable:
        return None
    return min(reachable, key=lambda cell: (math.dist(cell, goal), cell))


def nearest_free_cell(grid, cell, max_shift_m, unknown_blocked=False):
    """Найближча вільна клітина (для старту, якщо дрон опинився в безпечній зоні)."""
    if not grid.is_blocked(cell, unknown_blocked):
        return cell
    radius = int(math.ceil(max_shift_m / grid.resolution))
    candidates = [
        (math.hypot(dc, dr), (cell[0] + dc, cell[1] + dr))
        for dr in range(-radius, radius + 1)
        for dc in range(-radius, radius + 1)
        if math.hypot(dc, dr) * grid.resolution <= max_shift_m
    ]
    for _, candidate in sorted(candidates):
        if not grid.is_blocked(candidate, unknown_blocked):
            return candidate
    return None
