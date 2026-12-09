"""Відкидання променів 2D-LiDAR, що при нахилі дрона влучають у підлогу.

LiDAR лежить у площині корпусу. Коли дрон нахиляється (розгін, гальмування), промені
вперед ідуть донизу й на відстані h / sin(нахил) влучають у підлогу. Cartographer без IMU
не відрізняє такі точки від стіни, і на карті з'являються фантомні стіни поперек коридору.
"""
import math


def rotate(q, v):
    """Поворот вектора v кватерніоном q = (x, y, z, w) з корпусу дрона у світову систему."""
    qx, qy, qz, qw = q
    vx, vy, vz = v
    # t = 2 * (q_vec x v); v' = v + w * t + q_vec x t
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (vx + qw * tx + (qy * tz - qz * ty),
            vy + qw * ty + (qz * tx - qx * tz),
            vz + qw * tz + (qx * ty - qy * tx))


def remove_floor_hits(ranges, angle_min, angle_increment, orientation, altitude, floor_margin=0.4):
    """Копія ranges, у якій промені, що закінчуються нижче floor_margin над підлогою, замінено на inf."""
    result = list(ranges)
    for i, r in enumerate(ranges):
        if not math.isfinite(r):
            continue
        angle = angle_min + i * angle_increment
        dz = rotate(orientation, (math.cos(angle), math.sin(angle), 0.0))[2]
        if altitude + r * dz < floor_margin:
            result[i] = math.inf
    return result
