import sys
import numpy as np

sys.path.insert(0, "src")

from dijkstra import DijkstraPlanner

grid = np.zeros((100, 100), dtype=int)

grid[0:65, 50] = 100

planner = DijkstraPlanner(
    resolution=0.1,
    safe_distance=0.8
)

path, metrics = planner.plan(
    grid,
    start=(20, 30),
    goal=(80, 30)
)

print("Result:", metrics)

assert path is not None
assert path[0] == (20, 30)
assert path[-1] == (80, 30)

blocked, _ = planner.prepare_map(grid)

assert all(
    not blocked[y, x] for x, y in path
)

print("Path points:", len(path))
print("TEST PASSED")

import math

smoothed = planner.smooth_path(grid, path)

length = sum(
    math.dist(a, b) * planner.resolution
    for a, b in zip(smoothed, smoothed[1:])
)

print("Original points:", len(path))
print("Smoothed points:", len(smoothed))
print("Smoothed length:", round(length, 3), "m")

assert smoothed[0] == path[0]
assert smoothed[-1] == path[-1]

assert all(
    planner.line_is_free(blocked, a, b)
    for a, b in zip(smoothed, smoothed[1:])
)

print("SMOOTHING TEST PASSED")
