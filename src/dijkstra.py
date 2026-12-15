import heapq
import math
import time
import numpy as np
from scipy.ndimage import distance_transform_edt


class DijkstraPlanner:

    def __init__(self, resolution=0.05,
                 safe_distance=0.8,
                 unknown_cost=3.0):

        self.resolution = resolution
        self.safe_distance = safe_distance
        self.unknown_cost = unknown_cost

        self.moves = [
            (-1, 0, 1.0),
            (1, 0, 1.0),
            (0, -1, 1.0),
            (0, 1, 1.0),
            (-1, -1, math.sqrt(2)),
            (-1, 1, math.sqrt(2)),
            (1, -1, math.sqrt(2)),
            (1, 1, math.sqrt(2))
        ]

    def prepare_map(self, grid):
        grid = np.asarray(grid)
        occupied = grid >= 50

        if occupied.any():
            distance = distance_transform_edt(
                ~occupied
            ) * self.resolution

            blocked = distance < self.safe_distance
        else:
            blocked = np.zeros(grid.shape, dtype=bool)

        costs = np.ones(grid.shape)
        costs[grid < 0] = self.unknown_cost

        if occupied.any():

            preferred_distance = self.safe_distance + 0.40

            proximity = np.clip(
                (preferred_distance - distance) / 0.40,
                0.0,
                1.0
            )

            costs += 8.0 * proximity ** 2

        return blocked, costs

    def plan(self, grid, start, goal):

        started = time.perf_counter()
        blocked, costs = self.prepare_map(grid)
        height, width = blocked.shape

        def valid(p):
            x, y = p
            return (
                0 <= x < width
                and 0 <= y < height
                and not blocked[y, x]
            )

        if not valid(start) or not valid(goal):
            return None, {
                "status": "invalid_start_or_goal"
            }

        queue = [(0.0, start)]
        distances = {start: 0.0}
        parents = {}
        expanded = 0

        while queue:

            cost, current = heapq.heappop(queue)

            if cost > distances[current]:
                continue

            expanded += 1

            if current == goal:

                path = [current]

                while current in parents:
                    current = parents[current]
                    path.append(current)

                path.reverse()

                length = sum(
                    math.dist(a, b) * self.resolution
                    for a, b in zip(path, path[1:])
                )

                return path, {
                    "status": "success",
                    "length_m": length,
                    "planning_time_s":
                        time.perf_counter() - started,
                    "expanded_cells": expanded
                }

            x, y = current

            for dx, dy, step in self.moves:

                nxt = (x + dx, y + dy)

                if not valid(nxt):
                    continue

                if dx and dy:
                    if not valid((x + dx, y)):
                        continue
                    if not valid((x, y + dy)):
                        continue

                nx, ny = nxt
                new_cost = cost + step * costs[ny, nx]

                if new_cost < distances.get(
                    nxt, float("inf")
                ):
                    distances[nxt] = new_cost
                    parents[nxt] = current
                    heapq.heappush(
                        queue, (new_cost, nxt)
                    )

        return None, {
            "status": "no_path",
            "expanded_cells": expanded,
            "planning_time_s":
                time.perf_counter() - started
        }

    def line_is_free(self, blocked, a, b):

        x0, y0 = a
        x1, y1 = b

        steps = max(abs(x1-x0), abs(y1-y0)) * 4

        if steps == 0:
            return not blocked[y0, x0]

        previous = a

        for i in range(steps + 1):

            t = i / steps

            x = round(x0 + (x1-x0)*t)
            y = round(y0 + (y1-y0)*t)

            if blocked[y, x]:
                return False

            px, py = previous

            if x != px and y != py:
                if blocked[py, x] or blocked[y, px]:
                    return False

            previous = (x, y)

        return True

    def smooth_path(self, grid, path):

        if not path or len(path) < 3:
            return path

        blocked, costs = self.prepare_map(grid)

        def segment_cost(a, b):

            length = math.dist(a, b)

            if length == 0:
                return 0.0

            steps = max(
                1, math.ceil(length * 4)
            )

            total = 0.0

            for j in range(steps):

                t = (j + 0.5) / steps

                x = round(a[0] + (b[0]-a[0])*t)
                y = round(a[1] + (b[1]-a[1])*t)

                total += costs[y, x]

            return length * total / steps

        result = list(path)

        changed = True

        while changed:

            changed = False
            i = 0

            while i < len(result) - 2:

                a = result[i]
                b = result[i+1]
                c = result[i+2]

                old_cost = (
                    segment_cost(a, b)
                    + segment_cost(b, c)
                )

                new_cost = segment_cost(a, c)

                if (
                    self.line_is_free(blocked, a, c)
                    and new_cost <= old_cost + 1e-9
                ):
                    del result[i+1]
                    changed = True
                else:
                    i += 1

        return result
