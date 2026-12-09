"""Перехід між системою карти SLAM і локальною системою ArduPilot."""
import math


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def map_to_autopilot(vx, vy, map_yaw, autopilot_yaw):
    """Вектор швидкості з системи карти в систему ArduPilot.

    Курс дрона один і той самий фізично, тож різниця курсів у двох системах - це кут
    повороту між ними: v_ap = R(yaw_ap - yaw_map) * v_map.
    """
    delta = normalize_angle(autopilot_yaw - map_yaw)
    c, s = math.cos(delta), math.sin(delta)
    return c * vx - s * vy, s * vx + c * vy
