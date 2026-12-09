import math

import pytest

from drone_nav.core.scan_filter import remove_floor_hits, rotate

LEVEL = (0.0, 0.0, 0.0, 1.0)


def pitch_down(deg):
    """Кватерніон нахилу носом донизу (у ROS FLU: додатний поворот навколо осі y)."""
    a = math.radians(deg) / 2
    return (0.0, math.sin(a), 0.0, math.cos(a))


def test_rotate_identity_and_yaw():
    assert rotate(LEVEL, (1, 2, 3)) == pytest.approx((1, 2, 3))
    yaw90 = (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))
    assert rotate(yaw90, (1, 0, 0)) == pytest.approx((0, 1, 0), abs=1e-9)


def test_level_drone_keeps_all_ranges():
    ranges = [5.0, 8.0, 12.0, float("inf")]
    assert remove_floor_hits(ranges, 0.0, math.pi / 2, LEVEL, 2.0) == ranges


def test_pitched_drone_drops_forward_floor_hit():
    # 20 градусів носом донизу на висоті 2 м: промінь уперед влучає в підлогу на ~5.8 м
    q = pitch_down(20)
    out = remove_floor_hits([5.8, 5.8, 5.8, 5.8], 0.0, math.pi / 2, q, 2.0)
    assert math.isinf(out[0])          # уперед - підлога
    assert out[1] == 5.8 and out[3] == 5.8  # убік - не змінюється
    assert out[2] == 5.8                    # назад - промінь іде вгору


def test_near_wall_kept_when_pitched():
    assert remove_floor_hits([1.5], 0.0, 0.1, pitch_down(20), 2.0) == [1.5]
