import math

from drone_nav.core.slam_guard import SlamGuard


def test_first_sample_and_small_drift_ok():
    g = SlamGuard()
    assert g.consistent((0, 0), 0.0, (0, 0), 0.0)
    for i in range(50):  # повільний дрейф 1 см за крок
        assert g.consistent((0.01 * i, 0), 0.0, (0, 0), 0.0)


def test_position_jump_detected_and_recovery():
    g = SlamGuard()
    g.consistent((0, 0), 0.0, (0, 0), 0.0)
    assert not g.consistent((1.5, 0), 0.0, (0, 0), 0.0)
    assert g.consistent((0.05, 0), 0.0, (0, 0), 0.0)  # карта повернулась у норму


def test_yaw_jump_detected():
    g = SlamGuard()
    g.consistent((0, 0), 0.0, (0, 0), 0.0)
    assert not g.consistent((0, 0), math.radians(80), (0, 0), 0.0)
    assert g.consistent((0, 0), math.radians(5), (0, 0), 0.0)


def test_constant_offset_is_normal():
    g = SlamGuard()
    assert g.consistent((2.0, 1.0), 0.3, (0, 0), 0.0)
    assert g.consistent((3.0, 1.0), 0.3, (1.0, 0), 0.0)  # дрон рухається, зсув сталий


def test_yaw_wraparound():
    g = SlamGuard()
    g.consistent((0, 0), math.pi - 0.05, (0, 0), 0.0)
    assert g.consistent((0, 0), -math.pi + 0.05, (0, 0), 0.0)
