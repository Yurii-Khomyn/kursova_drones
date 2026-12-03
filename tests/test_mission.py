import math
import pytest
from drone_nav.core.mission import (ROUTE_R09, targets_from_offsets, reach_error, is_reached,
                                    limited_speed, velocity_towards, WaypointSequence)


def test_route_has_five_points():
    assert len(ROUTE_R09) == 5 and ROUTE_R09[0] == (4.6, 0.5)


def test_targets_formula():
    t = targets_from_offsets((10.0, 2.0), [(4.6, 0.5)])
    assert t == [(pytest.approx(5.4), pytest.approx(1.5))]


def test_error_formula():
    assert reach_error((3, 4), (0, 0)) == 5


def test_is_reached_boundary():
    assert is_reached((0.2, 0), (0, 0), 0.2)
    assert not is_reached((0.21, 0), (0, 0), 0.2)


def test_speed_limited_and_slowdown():
    assert limited_speed(5.0, 0.8) == 0.8
    assert limited_speed(0.3, 0.8) == 0.3


def test_velocity_direction_and_cap():
    vx, vy = velocity_towards((0, 0), (10, 0), 0.8)
    assert vx == 0.8 and vy == 0
    vx, vy = velocity_towards((0, 0), (3, 4), 1.0)
    assert math.isclose(math.hypot(vx, vy), 1.0) and math.isclose(vx / vy, 0.75)


def test_velocity_zero_at_target():
    assert velocity_towards((1, 1), (1, 1), 0.8) == (0.0, 0.0)


def test_sequence_progress():
    seq = WaypointSequence([(1, 0), (2, 0)], 0.2)
    assert seq.current == (1, 0) and not seq.update((0, 0))
    assert seq.update((1.1, 0)) and seq.current == (2, 0)
    assert seq.update((2, 0.05)) and seq.finished and seq.current is None
    assert not seq.update((2, 0)) and len(seq.errors) == 2


def test_sequence_empty_rejected():
    with pytest.raises(ValueError):
        WaypointSequence([], 0.2)
