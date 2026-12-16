"""Виявлення збою SLAM: карта Cartographer раптово «стрибнула» відносно позиції ArduPilot.

Повільний дрейф карти нормальний (кілька сантиметрів на метр шляху). Різкий стрибок
позиції чи кута означає, що scan matching помилився (однакові коридори лабіринту),
і летіти за такою картою небезпечно.
"""
import math

from drone_nav.core.frames import normalize_angle


class SlamGuard:
    def __init__(self, max_jump_m=0.7, max_jump_deg=25.0, smoothing=0.05):
        self.max_jump = max_jump_m
        self.max_jump_yaw = math.radians(max_jump_deg)
        self.alpha = smoothing
        self.offset = None   # згладжений зсув карти відносно ArduPilot: (dx, dy, dyaw)

    def consistent(self, map_xy, map_yaw, ap_xy, ap_yaw):
        """True, якщо карта узгоджена з ArduPilot; згладжений зсув оновлюється лише тоді."""
        dx, dy = map_xy[0] - ap_xy[0], map_xy[1] - ap_xy[1]
        dyaw = normalize_angle(map_yaw - ap_yaw)
        if self.offset is None:
            self.offset = (dx, dy, dyaw)
            return True
        ox, oy, oyaw = self.offset
        if (math.hypot(dx - ox, dy - oy) > self.max_jump
                or abs(normalize_angle(dyaw - oyaw)) > self.max_jump_yaw):
            return False
        a = self.alpha
        self.offset = (ox + a * (dx - ox), oy + a * (dy - oy), oyaw + a * normalize_angle(dyaw - oyaw))
        return True
