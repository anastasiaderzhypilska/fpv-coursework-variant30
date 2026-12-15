import sys
import numpy as np
import yaml
import xml.etree.ElementTree as ET

sys.path.insert(0, "src")

from dijkstra import DijkstraPlanner

res = 0.05
ox, oy = -10.5, -9.5

width, height = 420, 380

grid = np.zeros((height, width), dtype=np.int8)

xs = ox + (np.arange(width) + 0.5) * res
ys = oy + (np.arange(height) + 0.5) * res

X, Y = np.meshgrid(xs, ys)

root = ET.parse(
    "simulation/worlds/coursework.sdf"
).getroot()

for model in root.findall(".//world/model"):

    if "wall" not in model.get("name", ""):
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

    grid[mask] = 100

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
success = True

for i, (dx, dy) in enumerate(cfg["waypoints"], 1):

    goal = cell(-dx, -dy)

    path, metrics = planner.plan(
        grid, start, goal
    )

    print(f"P{i}: {metrics}")

    if path is None:
        success = False
        break

    start = goal

print("MAZE TEST PASSED" if success
      else "MAZE TEST FAILED")
