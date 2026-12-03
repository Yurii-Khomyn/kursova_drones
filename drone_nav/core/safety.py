"""Перевірки безпеки: відстань до перешкод за LiDAR і блокування шляху на новій карті."""
import math


def valid_ranges(ranges, range_min, range_max):
    return [r for r in ranges if math.isfinite(r) and range_min <= r <= range_max]


def min_range(ranges, range_min, range_max):
    values = valid_ranges(ranges, range_min, range_max)
    return min(values) if values else math.inf


def min_range_in_sector(ranges, angle_min, angle_increment, range_min, range_max,
                        direction, half_width):
    """Найменша відстань у секторі ±half_width навколо direction (кути в системі LiDAR)."""
    best = math.inf
    for i, r in enumerate(ranges):
        if not (math.isfinite(r) and range_min <= r <= range_max):
            continue
        angle = angle_min + i * angle_increment
        diff = math.atan2(math.sin(angle - direction), math.cos(angle - direction))
        if abs(diff) <= half_width:
            best = min(best, r)
    return best


def yaw_from_quaternion(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def path_blocked(grid, points, skip_start=0.3):
    """Чи перетинає ламана (світові координати) зайняту клітину карти.

    Перші skip_start метрів біля дрона не перевіряються: дрон може стояти в
    безпечній зоні біля стіни, і це не означає, що шлях попереду заблоковано.
    """
    step = grid.resolution / 2
    for a, b in zip(points, points[1:]):
        n = max(1, int(math.dist(a, b) / step))
        for k in range(n + 1):
            x = a[0] + (b[0] - a[0]) * k / n
            y = a[1] + (b[1] - a[1]) * k / n
            if math.dist((x, y), points[0]) < skip_start:
                continue
            cell = grid.world_to_cell(x, y)
            if grid.in_bounds(cell) and grid.is_blocked(cell):
                return True
    return False
