"""Генератор випадкових перешкод на шляху дрона (відтворюваний за seed)."""
import math
import random
from dataclasses import dataclass


@dataclass(frozen=True)
class Obstacle:
    x: float
    y: float
    size_x: float
    size_y: float

    def bounds(self):
        hx, hy = self.size_x / 2, self.size_y / 2
        return self.x - hx, self.y - hy, self.x + hx, self.y + hy


def point_segment_distance(p, a, b):
    ax, ay = a
    bx, by = b
    abx, aby = bx - ax, by - ay
    length_sq = abx * abx + aby * aby
    if length_sq == 0:
        return math.dist(p, a)
    t = max(0.0, min(1.0, ((p[0] - ax) * abx + (p[1] - ay) * aby) / length_sq))
    return math.dist(p, (ax + t * abx, ay + t * aby))


def distance_to_route(point, route_points):
    return min(point_segment_distance(point, a, b)
               for a, b in zip(route_points, route_points[1:]))


def subpath(points, start_m, end_m):
    """Частина ламаної між відстанями start_m і end_m від її початку (уздовж шляху)."""
    result, travelled = [], 0.0
    for a, b in zip(points, points[1:]):
        length = math.dist(a, b)
        for d in (start_m, end_m):
            if travelled <= d <= travelled + length and length > 0:
                t = (d - travelled) / length
                result.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
        if start_m < travelled + length < end_m:
            result.append(b)
        travelled += length
    return sorted(set(result), key=result.index)


def generate(path_points, count, seed, keep_away=(), accept=None, size_range=(0.3, 0.5),
             lateral_jitter=0.4, keep_clear=1.2, min_gap=1.0):
    """Ставить `count` перешкод поблизу ламаної `path_points` (запланованого шляху).

    keep_away - точки, біля яких перешкод бути не повинно (старт, цілі, дрон): не ближче
    keep_clear. Між перешкодами не менше min_gap. accept(obstacle, placed) - додаткова
    перевірка (наприклад, що шлях після додавання перешкоди ще існує).
    """
    rng = random.Random(seed)
    segments = [(a, b) for a, b in zip(path_points, path_points[1:]) if a != b]
    if not segments:
        return []
    lengths = [math.dist(a, b) for a, b in segments]
    obstacles = []
    attempts = 0
    while len(obstacles) < count and attempts < 2000:
        attempts += 1
        (ax, ay), (bx, by) = rng.choices(segments, weights=lengths)[0]
        t = rng.uniform(0.0, 1.0)
        length = math.dist((ax, ay), (bx, by))
        shift = rng.uniform(-lateral_jitter, lateral_jitter)
        x = ax + t * (bx - ax) - (by - ay) / length * shift
        y = ay + t * (by - ay) + (bx - ax) / length * shift
        if any(math.dist((x, y), v) < keep_clear for v in keep_away):
            continue
        if any(math.dist((x, y), (o.x, o.y)) < min_gap for o in obstacles):
            continue
        candidate = Obstacle(round(x, 3), round(y, 3),
                             round(rng.uniform(*size_range), 3),
                             round(rng.uniform(*size_range), 3))
        if accept is not None and not accept(candidate, obstacles):
            continue
        obstacles.append(candidate)
    return obstacles


def to_sdf(obstacle, name, height=3.0):
    """Окрема SDF-модель перешкоди (для сервісу створення об'єктів Gazebo)."""
    o = obstacle
    size = f"{o.size_x} {o.size_y} {height}"
    return (f'<sdf version="1.9"><model name="{name}"><static>true</static>'
            f'<pose>{o.x} {o.y} {height / 2} 0 0 0</pose><link name="link">'
            f'<collision name="c"><geometry><box><size>{size}</size></box></geometry></collision>'
            f'<visual name="v"><geometry><box><size>{size}</size></box></geometry>'
            f'<material><ambient>0.8 0.2 0.2 1</ambient><diffuse>0.8 0.2 0.2 1</diffuse>'
            f'</material></visual></link></model></sdf>')
