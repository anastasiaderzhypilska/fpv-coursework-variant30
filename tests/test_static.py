import sys
import numpy as np
import yaml
import xml.etree.ElementTree as ET

sys.path.insert(0, "src")

from dijkstra import DijkstraPlanner

res = 0.05
ox, oy = -10.5, -9.5
width, height = 420, 380

base_grid = np.zeros((height, width), dtype=np.int8)
obstacle_grid = np.zeros_like(base_grid)

xs = ox + (np.arange(width) + 0.5) * res
ys = oy + (np.arange(height) + 0.5) * res

X, Y = np.meshgrid(xs, ys)

root = ET.parse(
    "simulation/worlds/coursework_static.sdf"
).getroot()

for model in root.findall(".//world/model"):

    name = model.get("name", "")

    if "wall" not in name and name != "static_obstacle":
        continue

    x, y, *_ = map(
        float, model.findtext("pose").split()
    )

    sx, sy, sz = map(
        float,
        model.findtext(
            ".//collision/geometry/box/size"
        ).split()
    )

    mask = (
        (abs(X-x) <= sx/2 + res/2) &
        (abs(Y-y) <= sy/2 + res/2)
    )

    if name == "static_obstacle":
        obstacle_grid[mask] = 100
    else:
        base_grid[mask] = 100

assert obstacle_grid.any(), "Obstacle missing"

assert not np.any(
    (base_grid == 100) & (obstacle_grid == 100)
), "Obstacle intersects wall"

print("OBSTACLE GEOMETRY: OK")

grid = np.maximum(base_grid, obstacle_grid)

with open("config/route.yaml") as f:
    cfg = yaml.safe_load(f)

planner = DijkstraPlanner(
    resolution=res,
    safe_distance=cfg["safe_distance"]
)

def cell(x, y):
    return (
        int(np.floor((x-ox)/res)),
        int(np.floor((y-oy)/res))
    )

start = cell(0, 0)

blocked, _ = planner.prepare_map(grid)

assert not blocked[start[1], start[0]], \
    "Start position blocked"

print("START POSITION: OK")

dx, dy = cfg["waypoints"][0]
goal = cell(-dx, -dy)

base_path, _ = planner.plan(
    base_grid, start, goal
)

assert base_path is not None, "Baseline path missing"

base_path = planner.smooth_path(
    base_grid, base_path
)

affected = any(
    not planner.line_is_free(blocked, a, b)
    for a, b in zip(base_path, base_path[1:])
)

print("BASELINE PATH BLOCKED:", affected)

assert affected, "Obstacle does not affect baseline path"

total_length = 0.0

for i, (dx, dy) in enumerate(cfg["waypoints"], 1):

    goal = cell(-dx, -dy)

    path, metrics = planner.plan(
        grid, start, goal
    )

    print(f"P{i}: {metrics}")

    assert path is not None, f"No path to P{i}"

    smooth = planner.smooth_path(grid, path)

    assert all(
        planner.line_is_free(blocked, a, b)
        for a, b in zip(smooth, smooth[1:])
    ), f"Unsafe path to P{i}"

    total_length += sum(
        np.hypot(b[0]-a[0], b[1]-a[1]) * res
        for a, b in zip(smooth, smooth[1:])
    )

    start = goal

print("Total smoothed length:", round(total_length, 3), "m")
print("ALL 5 WAYPOINTS ACCESSIBLE")
print("STATIC OBSTACLE TEST PASSED")
