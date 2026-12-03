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


def generate(route_points, count, seed, size_range=(0.4, 0.8),
             lateral_jitter=0.3, keep_clear=1.2, min_gap=1.0):
    """Ставить `count` перешкод поблизу ламаної маршруту.

    Не ближче `keep_clear` до вершин маршруту (старт і цільові точки) і не ближче
    `min_gap` одна до одної, щоб проходи не перекривалися повністю.
    """
    rng = random.Random(seed)
    segments = list(zip(route_points, route_points[1:]))
    lengths = [math.dist(a, b) for a, b in segments]
    obstacles = []
    attempts = 0
    while len(obstacles) < count and attempts < 2000:
        attempts += 1
        index = rng.choices(range(len(segments)), weights=lengths)[0]
        (ax, ay), (bx, by) = segments[index]
        t = rng.uniform(0.2, 0.8)
        nx, ny = -(by - ay), bx - ax
        norm = math.hypot(nx, ny) or 1.0
        shift = rng.uniform(-lateral_jitter, lateral_jitter)
        x = ax + t * (bx - ax) + nx / norm * shift
        y = ay + t * (by - ay) + ny / norm * shift
        if any(math.dist((x, y), v) < keep_clear for v in route_points):
            continue
        if any(math.dist((x, y), (o.x, o.y)) < min_gap for o in obstacles):
            continue
        obstacles.append(Obstacle(round(x, 3), round(y, 3),
                                  round(rng.uniform(*size_range), 3),
                                  round(rng.uniform(*size_range), 3)))
    return obstacles


def to_sdf_models(obstacles, height=2.5, prefix="obstacle"):
    """SDF-фрагменти, які можна вставити у світ Gazebo."""
    models = []
    for i, o in enumerate(obstacles):
        models.append(f"""<model name="{prefix}_{i}">
  <static>true</static>
  <pose>{o.x} {o.y} {height / 2} 0 0 0</pose>
  <link name="link">
    <collision name="c"><geometry><box><size>{o.size_x} {o.size_y} {height}</size></box></geometry></collision>
    <visual name="v"><geometry><box><size>{o.size_x} {o.size_y} {height}</size></box></geometry>
      <material><ambient>0.8 0.2 0.2 1</ambient><diffuse>0.8 0.2 0.2 1</diffuse></material></visual>
  </link>
</model>""")
    return models
