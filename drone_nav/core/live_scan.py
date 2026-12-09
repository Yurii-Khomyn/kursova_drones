"""Шар живого скану поверх карти SLAM.

Cartographer зберігає точки у завершених підкартах назавжди: хибна «стіна» (відблиск,
промінь у підлогу при нахилі) лишається на карті, навіть коли дрон дивиться крізь неї.
Цей шар запам'ятовує, крізь які клітини промені LiDAR неодноразово пройшли наскрізь
(вони вільні), і в які клітини влучали нещодавно (вони зайняті).
"""
import numpy as np

from drone_nav.core.grid_map import FREE, OCCUPIED


class LiveScanLayer:
    def __init__(self, grid, confirm=3, wall_gap=0.15, max_range=8.0):
        """grid задає розмір і положення сітки; confirm - скільки проходів променя крізь
        клітину потрібно, щоб вважати її вільною; wall_gap - скільки не доходити до точки влучання."""
        self.width, self.height = grid.width, grid.height
        self.resolution = grid.resolution
        self.origin = (grid.origin_x, grid.origin_y)
        self.confirm = confirm
        self.wall_gap = wall_gap
        self.max_range = max_range
        self.free_count = np.zeros((self.height, self.width), dtype=np.int16)
        self.hit = np.zeros((self.height, self.width), dtype=bool)

    def _cells(self, xs, ys):
        cols = np.floor((xs - self.origin[0]) / self.resolution).astype(int)
        rows = np.floor((ys - self.origin[1]) / self.resolution).astype(int)
        inside = (cols >= 0) & (cols < self.width) & (rows >= 0) & (rows < self.height)
        return rows[inside], cols[inside]

    def update(self, x, y, yaw, ranges, angle_min, angle_increment, range_max):
        ranges = np.asarray(ranges, dtype=float)
        angles = yaw + angle_min + np.arange(ranges.size) * angle_increment
        valid = np.isfinite(ranges) & (ranges > 0.05)
        hit_mask = valid & (ranges < min(range_max, self.max_range))
        # Промені без влучання (inf або за межею) теж розчищають простір до max_range.
        reach = np.where(valid, np.minimum(ranges, self.max_range), self.max_range) - self.wall_gap
        step = self.resolution / 2
        steps = np.arange(step, max(float(reach.max()), step), step)
        dist = steps[None, :]
        along = dist <= reach[:, None]
        xs = (x + np.cos(angles)[:, None] * dist)[along]
        ys = (y + np.sin(angles)[:, None] * dist)[along]
        rows, cols = self._cells(xs, ys)
        passed = np.zeros_like(self.hit)
        passed[rows, cols] = True
        self.free_count[passed] += 1
        self.hit[passed] = False
        # Влучання в цьому ж скані важливіше за сусідні промені, що пройшли поруч.
        hx = x + np.cos(angles[hit_mask]) * ranges[hit_mask]
        hy = y + np.sin(angles[hit_mask]) * ranges[hit_mask]
        rows, cols = self._cells(hx, hy)
        self.free_count[rows, cols] = 0
        self.hit[rows, cols] = True

    def apply(self, grid):
        """Накладає шар на сітку з тією ж геометрією."""
        grid.data[self.free_count >= self.confirm] = FREE
        grid.data[self.hit] = OCCUPIED

