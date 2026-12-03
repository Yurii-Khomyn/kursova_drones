"""Скорочення, згладжування й метрики шляху."""
import math


def line_of_sight(grid, a, b, unknown_blocked=False):
    """Перевірка відсутності зайнятих клітин на відрізку a-b (обхід за Брезенхемом
    з перевіркою кутів, щоб не різати кути перешкод)."""
    x0, y0 = a
    x1, y1 = b
    dx, dy = abs(x1 - x0), abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    x, y = x0, y0
    while True:
        if grid.is_blocked((x, y), unknown_blocked):
            return False
        if (x, y) == (x1, y1):
            return True
        e2 = 2 * err
        step_x = e2 > -dy
        step_y = e2 < dx
        if step_x and step_y:
            if grid.is_blocked((x + sx, y), unknown_blocked) or grid.is_blocked((x, y + sy), unknown_blocked):
                return False
        if step_x:
            err -= dy
            x += sx
        if step_y:
            err += dx
            y += sy


def remove_collinear(path):
    if len(path) < 3:
        return list(path)
    result = [path[0]]
    for prev, cur, nxt in zip(path, path[1:], path[2:]):
        d1 = (cur[0] - prev[0], cur[1] - prev[1])
        d2 = (nxt[0] - cur[0], nxt[1] - cur[1])
        if d1 != d2:
            result.append(cur)
    result.append(path[-1])
    return result


def smooth_once(grid, path, unknown_blocked=False):
    """Одна ітерація: жадібно перескакуємо до найдальшої видимої точки."""
    if len(path) < 3:
        return list(path)
    result = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not line_of_sight(grid, path[i], path[j], unknown_blocked):
            j -= 1
        result.append(path[j])
        i = j
    return result


def smooth_until_stable(grid, path, unknown_blocked=False, max_iterations=50):
    current = remove_collinear(path)
    for _ in range(max_iterations):
        nxt = smooth_once(grid, current, unknown_blocked)
        if nxt == current:
            break
        current = nxt
    return current


def smooth(grid, path, mode, unknown_blocked=False):
    """mode: 'off' | 'once' | 'until_stable'."""
    if mode == "off":
        return list(path)
    if mode == "once":
        return smooth_once(grid, remove_collinear(path), unknown_blocked)
    if mode == "until_stable":
        return smooth_until_stable(grid, path, unknown_blocked)
    raise ValueError(f"Невідомий режим згладжування: {mode}")


def path_length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def count_turns(points, eps=1e-6):
    turns = 0
    for a, b, c in zip(points, points[1:], points[2:]):
        cross = (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])
        dot = (b[0] - a[0]) * (c[0] - b[0]) + (b[1] - a[1]) * (c[1] - b[1])
        if abs(cross) > eps or dot < 0:
            turns += 1
    return turns
