import math
import numpy as np
import pytest

from dijkstra import DijkstraPlanner


def test_straight_path():
    grid = np.zeros((10, 10))
    planner = DijkstraPlanner(resolution=1)
    path, metrics = planner.plan(grid, (1, 1), (5, 1))
    assert len(path) == 5
    assert metrics["length_m"] == pytest.approx(4)


def test_diagonal_path():
    grid = np.zeros((10, 10))
    planner = DijkstraPlanner(resolution=1)
    path, metrics = planner.plan(grid, (1, 1), (4, 4))
    assert len(path) == 4
    assert metrics["length_m"] == pytest.approx(3 * math.sqrt(2))


def test_invalid_start():
    grid = np.zeros((10, 10))
    planner = DijkstraPlanner()
    path, metrics = planner.plan(grid, (-1, 0), (5, 5))
    assert path is None
    assert metrics["status"] == "invalid_start_or_goal"


def test_invalid_goal():
    grid = np.zeros((10, 10))
    planner = DijkstraPlanner()
    path, metrics = planner.plan(grid, (0, 0), (10, 10))
    assert path is None
    assert metrics["status"] == "invalid_start_or_goal"


def test_occupied_goal():
    grid = np.zeros((10, 10))
    grid[5, 5] = 100
    planner = DijkstraPlanner(resolution=1)
    path, metrics = planner.plan(grid, (0, 0), (5, 5))
    assert path is None
    assert metrics["status"] == "invalid_start_or_goal"


def test_no_path():
    grid = np.zeros((10, 10))
    grid[:, 5] = 100
    planner = DijkstraPlanner(resolution=1)
    path, metrics = planner.plan(grid, (1, 1), (8, 8))
    assert path is None
    assert metrics["status"] == "no_path"


def test_safe_distance():
    grid = np.zeros((30, 30))
    grid[15, 15] = 100
    planner = DijkstraPlanner(resolution=0.1)
    blocked, _ = planner.prepare_map(grid)
    assert blocked[15, 15]
    assert blocked[15, 22]
    assert not blocked[15, 23]
    assert not blocked[15, 24]


def test_unknown_cost():
    grid = np.zeros((10, 10))
    grid[5, 5] = -1
    planner = DijkstraPlanner()
    blocked, costs = planner.prepare_map(grid)
    assert costs[5, 5] == 3
    assert costs[0, 0] == 1
    assert not blocked[5, 5]


def test_proximity_cost():
    grid = np.zeros((30, 30))
    grid[15, 15] = 100
    planner = DijkstraPlanner(resolution=0.1)
    _, costs = planner.prepare_map(grid)
    assert costs[15, 24] > costs[15, 29]


def test_corner_cutting():
    grid = np.zeros((2, 2))
    grid[0, 1] = 100
    grid[1, 0] = 100
    planner = DijkstraPlanner(resolution=1)
    path, metrics = planner.plan(grid, (0, 0), (1, 1))
    assert path is None
    assert metrics["status"] == "no_path"


def test_line_collision():
    blocked = np.zeros((10, 10), dtype=bool)
    blocked[5, 5] = True
    planner = DijkstraPlanner()
    assert not planner.line_is_free(blocked, (0, 0), (9, 9))


def test_free_line():
    blocked = np.zeros((10, 10), dtype=bool)
    planner = DijkstraPlanner()
    assert planner.line_is_free(blocked, (0, 0), (9, 9))


def test_smoothing():
    grid = np.zeros((10, 10))
    planner = DijkstraPlanner(resolution=1)
    path = [(0, 0), (1, 0), (2, 0), (3, 0)]
    assert planner.smooth_path(grid, path) == [(0, 0), (3, 0)]


def test_short_path():
    grid = np.zeros((10, 10))
    planner = DijkstraPlanner()
    path = [(0, 0), (1, 1)]
    assert planner.smooth_path(grid, path) == path


def test_same_start_goal():
    grid = np.zeros((10, 10))
    planner = DijkstraPlanner()
    path, metrics = planner.plan(grid, (2, 2), (2, 2))
    assert path == [(2, 2)]
    assert metrics["length_m"] == 0
