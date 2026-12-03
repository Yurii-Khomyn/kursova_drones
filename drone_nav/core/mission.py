"""Маршрут, цільові координати, швидкість руху та похибка досягнення точки."""
import math

# Базовий маршрут R09: зміщення (dx, dy) від початкового положення, м.
ROUTE_R09 = [(4.6, 0.5), (6.4, -1.4), (8.2, -0.4), (7.0, 0.8), (4.6, 1.4)]


def targets_from_offsets(start_xy, offsets):
    """x_target = x0 - dx; y_target = y0 - dy (формули 3-4 методички)."""
    x0, y0 = start_xy
    return [(x0 - dx, y0 - dy) for dx, dy in offsets]


def reach_error(actual_xy, target_xy):
    """Формула (8): евклідова відстань між фактичною і заданою позиціями."""
    return math.dist(actual_xy, target_xy)


def is_reached(actual_xy, target_xy, tolerance):
    return reach_error(actual_xy, target_xy) <= tolerance


def limited_speed(distance, max_speed, slowdown_gain=1.0):
    """Швидкість як функція відстані до цілі, не вище граничної."""
    return min(max_speed, slowdown_gain * distance)


def velocity_towards(current_xy, target_xy, max_speed, slowdown_gain=1.0):
    dx = target_xy[0] - current_xy[0]
    dy = target_xy[1] - current_xy[1]
    distance = math.hypot(dx, dy)
    if distance < 1e-9:
        return 0.0, 0.0
    speed = limited_speed(distance, max_speed, slowdown_gain)
    return dx / distance * speed, dy / distance * speed


class WaypointSequence:
    """Зберігає послідовність цілей і перемикає поточну ціль після досягнення."""

    def __init__(self, targets, tolerance):
        if not targets:
            raise ValueError("Маршрут порожній")
        self.targets = list(targets)
        self.tolerance = tolerance
        self.index = 0
        self.errors = []

    @property
    def current(self):
        return None if self.finished else self.targets[self.index]

    @property
    def finished(self):
        return self.index >= len(self.targets)

    def update(self, position_xy):
        """Повертає True, якщо поточну точку щойно досягнуто."""
        if self.finished:
            return False
        error = reach_error(position_xy, self.targets[self.index])
        if error <= self.tolerance:
            self.errors.append(error)
            self.index += 1
            return True
        return False
