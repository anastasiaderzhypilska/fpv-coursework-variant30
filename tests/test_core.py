import math
import numpy as np
import pytest

from coordinates import (
    enu_to_ned,
    ned_to_enu,
    calculate_velocity,
    map_velocity_to_ned
)
from map_utils import NavigationMap
from route import calculate_targets


def test_enu_to_ned():
    assert enu_to_ned(1, 2, 3) == (2, 1, -3)


def test_ned_to_enu():
    assert ned_to_enu(2, 1, -3) == (1, 2, 3)


def test_velocity_limit():
    vx, vy = calculate_velocity(0, 0, 10, 10)
    assert math.hypot(vx, vy) == pytest.approx(0.7)


def test_velocity_near_target():
    vx, vy = calculate_velocity(0, 0, 0.1, 0)
    assert vx == pytest.approx(0.08)
    assert vy == 0


def test_velocity_at_target():
    assert calculate_velocity(1, 2, 1, 2) == (0, 0)


def test_map_velocity():
    assert map_velocity_to_ned(1, 0, 0) == (0, 1, 0)


def test_rotated_velocity():
    result = map_velocity_to_ned(1, 0, math.pi / 2)
    assert result == pytest.approx((-1, 0, 0))


def test_world_to_cell():
    nav = NavigationMap(np.zeros((10, 10)), 0.5, -2, -2)
    assert nav.world_to_cell(-1.25, -0.75) == (1, 2)


def test_cell_to_world():
    nav = NavigationMap(np.zeros((10, 10)), 0.5, -2, -2)
    assert nav.cell_to_world((1, 2)) == (-1.25, -0.75)


def test_map_bounds():
    nav = NavigationMap(np.zeros((10, 10)), 0.5, 0, 0)
    assert nav.contains((0, 0))
    assert nav.contains((9, 9))
    assert not nav.contains((-1, 0))
    assert not nav.contains((10, 0))
    assert not nav.contains((0, 10))


def test_map_expansion():
    nav = NavigationMap(np.zeros((2, 2)), 1.0, 0, 0)
    nav.expand(-1, 3, -1, 3)
    assert nav.grid.shape == (4, 4)
    assert nav.ox == -1
    assert nav.oy == -1
    assert nav.grid[0, 0] == -1
    assert nav.grid[1, 1] == 0


def test_route_r02():
    offsets = [
        (5.2, -0.1),
        (7.8, 0.8),
        (8.2, -0.4),
        (5.8, -1.1),
        (4.0, 0.2)
    ]

    expected = [
        (-5.2, 0.1),
        (-7.8, -0.8),
        (-8.2, 0.4),
        (-5.8, 1.1),
        (-4.0, -0.2)
    ]

    assert calculate_targets((0, 0), offsets) == expected


def test_relative_route():
    result = calculate_targets((2, 3), [(1, -1)])
    assert result == [(1, 4)]
