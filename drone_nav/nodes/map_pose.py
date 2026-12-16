"""Позиція дрона в системі координат карти SLAM (TF map -> base_link від Cartographer).

Карта Cartographer з часом зсувається відносно позиції ArduPilot. Якщо планувати на карті,
а позицію брати з ArduPilot, стіни «з'їжджають» і досяжна точка опиняється в стіні.
Тому планувальник і місія беруть позицію з тієї ж системи координат, що й карта.
"""
import math

from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


class MapPose:
    def __init__(self, node, map_frame="map", base_frame="base_link"):
        self.map_frame = map_frame
        self.base_frame = base_frame
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)

    def pose2d(self):
        """(x, y, yaw) у системі карти або None, якщо трансформації ще немає."""
        try:
            t = self.buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def stamp_s(self):
        """Час (с, час симуляції) останньої TF map -> base_link або None."""
        try:
            t = self.buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            return None
        return t.header.stamp.sec + t.header.stamp.nanosec * 1e-9

    def xy(self):
        """(x, y) у системі карти або None, якщо трансформації ще немає."""
        pose = self.pose2d()
        return None if pose is None else pose[:2]

    def position(self, fallback_xy):
        """Позиція на карті; поки TF немає - позиція від ArduPilot."""
        xy = self.xy()
        return xy if xy is not None else fallback_xy

    @staticmethod
    def offset(map_xy, ekf_xy):
        return math.dist(map_xy, ekf_xy)
