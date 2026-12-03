"""Читання стін зі світу Gazebo (SDF) у прямокутники для відомої карти."""
import math
import xml.etree.ElementTree as ET

from drone_nav.core.grid_map import GridMap


def _pose(element):
    values = [float(v) for v in element.text.split()] if element is not None else [0.0] * 6
    yaw = math.radians(values[5]) if element is not None and element.get("degrees") == "true" else values[5]
    return values[0], values[1], yaw


def load_walls(sdf_text, model_name="maze"):
    """Повертає стіни як (x_min, y_min, x_max, y_max) з урахуванням товщини.

    shortcut: підтримуються лише box-колізії, повернуті на 0 або 90 градусів, як у maze.sdf.
    """
    root = ET.fromstring(sdf_text)
    model = next(m for m in root.iter("model") if m.get("name") == model_name)
    walls = []
    for link in model.iter("link"):
        lx, ly, yaw = _pose(link.find("pose"))
        for collision in link.iter("collision"):
            size = collision.find(".//box/size")
            if size is None:
                continue
            sx, sy, _ = (float(v) for v in size.text.split())
            cx, cy, _ = _pose(collision.find("pose"))
            wx = lx + cx * math.cos(yaw) - cy * math.sin(yaw)
            wy = ly + cx * math.sin(yaw) + cy * math.cos(yaw)
            half_x = abs(sx / 2 * math.cos(yaw)) + abs(sy / 2 * math.sin(yaw))
            half_y = abs(sx / 2 * math.sin(yaw)) + abs(sy / 2 * math.cos(yaw))
            walls.append((round(wx - half_x, 3), round(wy - half_y, 3),
                          round(wx + half_x, 3), round(wy + half_y, 3)))
    return walls


def walls_to_grid(walls, resolution, padding=1.0):
    """Сітка, що вміщує всі стіни (з запасом), із позначеними стінами."""
    x_min = min(w[0] for w in walls) - padding
    y_min = min(w[1] for w in walls) - padding
    x_max = max(w[2] for w in walls) + padding
    y_max = max(w[3] for w in walls) + padding
    grid = GridMap.empty(int(math.ceil((x_max - x_min) / resolution)),
                         int(math.ceil((y_max - y_min) / resolution)),
                         resolution, x_min, y_min)
    for wall in walls:
        grid.set_rect(*wall)
    return grid
