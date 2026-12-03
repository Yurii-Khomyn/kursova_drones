"""Двовимірна карта-сітка (аналог nav_msgs/OccupancyGrid) без залежності від ROS."""
import math
from dataclasses import dataclass

import numpy as np

FREE = 0
OCCUPIED = 100
UNKNOWN = -1


@dataclass
class GridMap:
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    data: np.ndarray  # форма (height, width), індекс [row, col]

    @classmethod
    def empty(cls, width, height, resolution, origin_x=0.0, origin_y=0.0):
        data = np.full((height, width), FREE, dtype=np.int16)
        return cls(width, height, resolution, origin_x, origin_y, data)

    @classmethod
    def from_flat(cls, width, height, resolution, origin_x, origin_y, flat):
        data = np.array(flat, dtype=np.int16).reshape((height, width))
        return cls(width, height, resolution, origin_x, origin_y, data)

    def in_bounds(self, cell):
        col, row = cell
        return 0 <= col < self.width and 0 <= row < self.height

    def world_to_cell(self, x, y):
        col = math.floor((x - self.origin_x) / self.resolution)
        row = math.floor((y - self.origin_y) / self.resolution)
        return col, row

    def cell_to_world(self, cell):
        col, row = cell
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (row + 0.5) * self.resolution
        return x, y

    def value(self, cell):
        col, row = cell
        return int(self.data[row, col])

    def is_blocked(self, cell, unknown_blocked=False):
        if not self.in_bounds(cell):
            return True
        v = self.value(cell)
        if v == UNKNOWN:
            return unknown_blocked
        return v >= OCCUPIED // 2

    def set_rect(self, x_min, y_min, x_max, y_max, value=OCCUPIED):
        c0, r0 = self.world_to_cell(x_min, y_min)
        c1, r1 = self.world_to_cell(x_max, y_max)
        c0, c1 = max(c0, 0), min(c1, self.width - 1)
        r0, r1 = max(r0, 0), min(r1, self.height - 1)
        if c0 <= c1 and r0 <= r1:
            self.data[r0:r1 + 1, c0:c1 + 1] = value

    def inflated(self, margin_m):
        """Нова карта, у якій зайняті клітини розширені на безпечний відступ."""
        radius = int(math.ceil(margin_m / self.resolution))
        occupied = self.data >= OCCUPIED // 2
        result = occupied.copy()
        offsets = [
            (dc, dr)
            for dr in range(-radius, radius + 1)
            for dc in range(-radius, radius + 1)
            if math.hypot(dc, dr) * self.resolution <= margin_m + 1e-9
        ]
        for dc, dr in offsets:
            src_r = slice(max(0, -dr), min(self.height, self.height - dr))
            src_c = slice(max(0, -dc), min(self.width, self.width - dc))
            dst_r = slice(max(0, dr), min(self.height, self.height + dr))
            dst_c = slice(max(0, dc), min(self.width, self.width + dc))
            result[dst_r, dst_c] |= occupied[src_r, src_c]
        new_data = self.data.copy()
        new_data[result] = OCCUPIED
        return GridMap(self.width, self.height, self.resolution,
                       self.origin_x, self.origin_y, new_data)

    def overlay(self, source, occupied_threshold=50):
        """Переносить карту SLAM (іншої роздільності й розміру) на цю сітку.

        Клітина цієї сітки стає зайнятою, якщо в неї потрапляє хоч одна зайнята клітина
        джерела, і вільною, якщо всі відомі клітини джерела в ній вільні.
        """
        rows, cols = np.nonzero(source.data >= 0)
        if rows.size == 0:
            return
        xs = source.origin_x + (cols + 0.5) * source.resolution
        ys = source.origin_y + (rows + 0.5) * source.resolution
        tc = np.floor((xs - self.origin_x) / self.resolution).astype(int)
        tr = np.floor((ys - self.origin_y) / self.resolution).astype(int)
        inside = (tc >= 0) & (tc < self.width) & (tr >= 0) & (tr < self.height)
        tc, tr = tc[inside], tr[inside]
        values = source.data[rows[inside], cols[inside]]
        free = values < occupied_threshold
        self.data[tr[free], tc[free]] = np.where(
            self.data[tr[free], tc[free]] == OCCUPIED, OCCUPIED, FREE)
        self.data[tr[~free], tc[~free]] = OCCUPIED
