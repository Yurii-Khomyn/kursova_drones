import math

import pytest

from drone_nav.core.frames import map_to_autopilot, normalize_angle


def test_normalize():
    assert math.isclose(normalize_angle(3 * math.pi), math.pi)
    assert math.isclose(normalize_angle(-math.pi / 2), -math.pi / 2)


def test_same_frames_unchanged():
    assert map_to_autopilot(0.8, 0.2, 1.0, 1.0) == pytest.approx((0.8, 0.2))


def test_rotated_map():
    # карта повернута на 90 градусів: курс 0 на карті = курс 90 в ArduPilot
    vx, vy = map_to_autopilot(1.0, 0.0, 0.0, math.pi / 2)
    assert vx == pytest.approx(0.0, abs=1e-9) and vy == pytest.approx(1.0)


def test_speed_preserved():
    vx, vy = map_to_autopilot(0.6, -0.3, 0.4, -2.9)
    assert math.hypot(vx, vy) == pytest.approx(math.hypot(0.6, -0.3))
