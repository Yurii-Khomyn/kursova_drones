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


def test_loop_closure_accepted_after_settling():
    g = SlamGuard(settle_samples=5)
    g.consistent((0, 0), 0.0, (0, 0), 0.0)
    results = [g.consistent((2.0, 0), 0.0, (0, 0), 0.0) for _ in range(5)]
    assert results == [False, False, False, False, True]  # новий стабільний зсув прийнято
    assert g.consistent((2.05, 0), 0.0, (0, 0), 0.0)


def test_chaotic_jumps_never_accepted():
    g = SlamGuard(settle_samples=3)
    g.consistent((0, 0), 0.0, (0, 0), 0.0)
    for deg in (92, 75, 106, 172, 56, 88, 134):  # з реального логу збою
        assert not g.consistent((0, 0), math.radians(deg), (0, 0), 0.0)


def test_lag_guard_ok_hold_abort():
    from drone_nav.core.slam_guard import LagGuard
    g = LagGuard(max_lag_s=3.0, abort_after_s=15.0)
    assert g.update(0.5, 0.0) == LagGuard.OK
    assert g.update(5.0, 1.0) == LagGuard.HOLD
    assert g.update(5.0, 10.0) == LagGuard.HOLD
    assert g.update(5.0, 17.0) == LagGuard.ABORT


def test_lag_guard_recovers():
    from drone_nav.core.slam_guard import LagGuard
    g = LagGuard(3.0, 15.0)
    g.update(9.0, 0.0)
    assert g.update(1.0, 5.0) == LagGuard.OK
    assert g.update(9.0, 6.0) == LagGuard.HOLD  # відлік тайм-ауту почався заново
    assert g.update(9.0, 20.0) == LagGuard.HOLD
