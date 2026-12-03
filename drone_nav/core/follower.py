"""Виконавець шляху: перетворює ламану шляху на команду горизонтальної швидкості."""
import math

from drone_nav.core.path_utils import path_length


class PathFollower:
    """Летить від вершини до вершини скороченого шляху.

    Швидкість = min(max_speed, slowdown_gain * залишок шляху до цілі), тож дрон
    гальмує лише перед контрольною точкою, а не перед кожним поворотом.
    """

    def __init__(self, max_speed, slowdown_gain=1.0, vertex_radius=0.25):
        self.max_speed = max_speed
        self.slowdown_gain = slowdown_gain
        self.vertex_radius = vertex_radius
        self.path = []
        self.index = 0

    def set_path(self, points):
        self.path = list(points)
        self.index = 1 if len(self.path) > 1 else 0

    @property
    def has_path(self):
        return bool(self.path)

    def remaining(self, position):
        if not self.path:
            return []
        return [position] + self.path[self.index:]

    def command(self, position):
        """(vx, vy) у світовій системі координат."""
        if not self.path:
            return 0.0, 0.0
        last = len(self.path) - 1
        while self.index < last and math.dist(position, self.path[self.index]) <= self.vertex_radius:
            self.index += 1
        target = self.path[self.index]
        dx, dy = target[0] - position[0], target[1] - position[1]
        distance = math.hypot(dx, dy)
        if distance < 1e-6:
            return 0.0, 0.0
        speed = min(self.max_speed, self.slowdown_gain * path_length(self.remaining(position)))
        return dx / distance * speed, dy / distance * speed

    def heading(self, position):
        """Напрям руху (рад) у світовій системі або None, якщо шляху немає."""
        vx, vy = self.command(position)
        if vx == 0.0 and vy == 0.0:
            return None
        return math.atan2(vy, vx)
