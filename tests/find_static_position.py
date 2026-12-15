import sys
import math
import numpy as np
import yaml
import xml.etree.ElementTree as ET

from scipy.ndimage import distance_transform_edt

sys.path.insert(0, "src")

from dijkstra import DijkstraPlanner

res = 0.05
ox, oy = -10.5, -9.5
width, height = 420, 380

xs = ox + (np.arange(width) + 0.5) * res
ys = oy + (np.arange(height) + 0.5) * res

X, Y = np.meshgrid(xs, ys)

base_grid = np.zeros(
    (height, width), dtype=np.int8
)

root = ET.parse(
    "simulation/worlds/coursework_static.sdf"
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

    base_grid[mask] = 100

with open("config/route.yaml") as f:
    cfg = yaml.safe_load(f)

safe = cfg["safe_distance"]

planner = DijkstraPlanner(
    resolution=res,
    safe_distance=safe
)

def cell(x, y):
    return (
        math.floor((x-ox)/res),
        math.floor((y-oy)/res)
    )

start = cell(0, 0)

targets = [
    cell(-dx, -dy)
    for dx, dy in cfg["waypoints"]
]

base_path, _ = planner.plan(
    base_grid, start, targets[0]
)

assert base_path is not None

base_path = planner.smooth_path(
    base_grid, base_path
)

candidates = []

for x in np.arange(-4.5, -0.9, 0.25):
    for y in np.arange(-1.5, 1.51, 0.25):

        if math.hypot(x, y) < 1.5:
            continue

        mask = (
            (abs(X-x) <= 0.25 + res/2) &
            (abs(Y-y) <= 0.25 + res/2)
        )

        if np.any(mask & (base_grid == 100)):
            continue

        grid = base_grid.copy()
        grid[mask] = 100

        distances = distance_transform_edt(
            grid < 50
        ) * res

        blocked = distances < safe

        if distances[start[1], start[0]] < 1.1:
            continue

        if any(blocked[b, a] for a, b in targets):
            continue

        affected = any(
            not planner.line_is_free(
                blocked, a, b
            )
            for a, b in zip(
                base_path, base_path[1:]
            )
        )

        if not affected:
            continue

        path, metrics = planner.plan(
            grid, start, targets[0]
        )

        if path is None:
            continue

        candidates.append((
            float(x),
            float(y),
            metrics["length_m"]
        ))

        print(
            f"CANDIDATE: X={x:.2f} "
            f"Y={y:.2f} "
            f"Length={metrics['length_m']:.3f}",
            flush=True
        )

print("\nVALID CANDIDATES:", len(candidates))

for x, y, length in candidates:
    print(
        f"X={x:.2f}, Y={y:.2f}, "
        f"Length={length:.3f} m"
    )
