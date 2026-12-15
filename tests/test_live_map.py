import sys
import numpy as np
import yaml

sys.path.insert(0, "src")

from map_utils import NavigationMap
from dijkstra import DijkstraPlanner

d = np.load("maps/live_map.npz")

nav = NavigationMap(
    d["grid"],
    float(d["resolution"]),
    float(d["origin_x"]),
    float(d["origin_y"])
)

print("Original map:", nav.grid.shape)

nav.expand()

print("Expanded map:", nav.grid.shape)

with open("config/route.yaml") as f:
    cfg = yaml.safe_load(f)

planner = DijkstraPlanner(
    resolution=nav.resolution,
    safe_distance=cfg["safe_distance"]
)

start = nav.world_to_cell(0, 0)
success = True

for i, (dx, dy) in enumerate(cfg["waypoints"], 1):

    goal = nav.world_to_cell(-dx, -dy)

    print(f"\nP{i}: X={-dx}, Y={-dy}")
    print("Inside map:", nav.contains(goal))

    path, metrics = planner.plan(
        nav.grid, start, goal
    )

    print(metrics)

    if path is None:
        success = False
        break

    smooth = planner.smooth_path(nav.grid, path)

    print("Original points:", len(path))
    print("Smoothed points:", len(smooth))

    start = goal

print("\nLIVE MAP TEST PASSED" if success
      else "\nLIVE MAP TEST FAILED")
