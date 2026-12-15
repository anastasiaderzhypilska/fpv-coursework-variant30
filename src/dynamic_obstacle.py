import math
import random
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from pathlib import Path
from dijkstra import DijkstraPlanner
from map_utils import NavigationMap


ROOT = Path(__file__).resolve().parents[1]


class DynamicObstacle:

    def __init__(self):

        with open(ROOT / "config/dynamic_obstacle.yaml") as f:
            self.cfg = yaml.safe_load(f)

        self.settings = self.cfg["spawn"]
        self.size = self.cfg["size"]
        self.spawned = False

        self.rng = random.Random(
            self.settings["random_seed"]
        )

        self.geometry = self.load_geometry()

    def load_geometry(self):

        root = ET.parse(
            ROOT / "simulation/worlds/coursework_static.sdf"
        ).getroot()

        geometry = []

        for model in root.findall(".//world/model"):

            name = model.get("name", "")

            if "wall" not in name and name != "static_obstacle":
                continue

            x, y, *_ = map(
                float, model.findtext("pose").split()
            )

            sx, sy, _ = map(
                float,
                model.findtext(
                    ".//collision/geometry/box/size"
                ).split()
            )

            geometry.append((x, y, sx, sy))

        return geometry

    def geometry_is_safe(self, position):

        x, y = position
        sx, sy, _ = self.size
        margin = self.settings["wall_clearance"]

        if abs(x) + sx/2 + margin >= 9.85:
            return False

        if abs(y) + sy/2 + margin >= 8.85:
            return False

        for wx, wy, wsx, wsy in self.geometry:

            overlap_x = (
                abs(x-wx) <= (sx+wsx)/2 + margin
            )

            overlap_y = (
                abs(y-wy) <= (sy+wsy)/2 + margin
            )

            if overlap_x and overlap_y:
                return False

        return True

    def sample_path(self, path):

        step = self.settings["sample_step"]
        candidates = []

        for a, b in zip(path, path[1:]):

            length = math.dist(a, b)

            count = max(
                1, math.ceil(length/step)
            )

            for i in range(count+1):

                t = i/count

                candidates.append((
                    a[0] + t*(b[0]-a[0]),
                    a[1] + t*(b[1]-a[1])
                ))

        self.rng.shuffle(candidates)

        return candidates

    def distances_are_safe(self, position, drone, goals):

        distance = math.dist(position, drone)

        if distance < self.settings["min_drone_distance"]:
            return False

        if distance > self.settings["max_drone_distance"]:
            return False

        for goal in goals:

            if math.dist(position, goal) < \
                    self.settings["min_goal_distance"]:
                return False

        return True

    def build_test_map(self, position=None):

        res = 0.05
        ox, oy = -10.5, -9.5
        width, height = 420, 380

        grid = np.zeros(
            (height, width), dtype=np.int8
        )

        xs = ox + (np.arange(width)+0.5)*res
        ys = oy + (np.arange(height)+0.5)*res

        X, Y = np.meshgrid(xs, ys)

        geometry = list(self.geometry)

        if position is not None:
            geometry.append((
                position[0],
                position[1],
                self.size[0],
                self.size[1]
            ))

        for x, y, sx, sy in geometry:

            mask = (
                (abs(X-x) <= sx/2+res/2)
                & (abs(Y-y) <= sy/2+res/2)
            )

            grid[mask] = 100

        return NavigationMap(
            grid, res, ox, oy
        )

    def alternative_exists(
        self, position, drone, goals, safe_distance
    ):

        nav = self.build_test_map(position)

        planner = DijkstraPlanner(
            resolution=nav.resolution,
            safe_distance=safe_distance
        )

        start = nav.world_to_cell(*drone)

        for goal in goals:

            target = nav.world_to_cell(*goal)

            path, _ = planner.plan(
                nav.grid, start, target
            )

            if path is None:
                return False

            start = target

        return True

    @staticmethod
    def map_to_world(position, transform):

        p = transform.transform.translation
        q = transform.transform.rotation

        yaw = math.atan2(
            2 * (q.w*q.z + q.x*q.y),
            1 - 2 * (q.y*q.y + q.z*q.z)
        )

        x = position[0] - p.x
        y = position[1] - p.y

        c = math.cos(yaw)
        s = math.sin(yaw)

        return (
            c*x + s*y,
            -s*x + c*y
        )

    def choose_position(
        self, path, drone, goals,
        transform, safe_distance
    ):

        world_drone = self.map_to_world(
            drone, transform
        )

        world_goals = [
            self.map_to_world(g, transform)
            for g in goals
        ]

        candidates = self.sample_path(path)

        for candidate in candidates:

            position = self.map_to_world(
                candidate, transform
            )

            if not self.geometry_is_safe(position):
                continue

            if not self.distances_are_safe(
                position, world_drone, world_goals
            ):
                continue

            if not self.alternative_exists(
                position, world_drone,
                world_goals, safe_distance
            ):
                continue

            return position

        return None

    def spawn(self, position):

        if not self.cfg["enabled"]:
            return False

        if self.spawned:
            return False

        if not self.geometry_is_safe(position):
            raise ValueError("Unsafe obstacle position")

        x, y = position
        z = self.cfg["height"]

        model = (
            ROOT / "simulation/models/"
            "dynamic_obstacle/model.sdf"
        )

        request = (
            f'sdf_filename: "{model}", '
            f'name: "{self.cfg["name"]}", '
            f'pose: {{position: '
            f'{{x: {x}, y: {y}, z: {z}}}}}'
        )

        result = subprocess.run(
            [
                "gz", "service",
                "-s", f'/world/{self.cfg["world"]}/create',
                "--reqtype", "gz.msgs.EntityFactory",
                "--reptype", "gz.msgs.Boolean",
                "--timeout", "5000",
                "--req", request
            ],
            capture_output=True,
            text=True,
            timeout=10
        )

        if (
            result.returncode != 0
            or "data: true" not in result.stdout
        ):
            raise RuntimeError(
                "Obstacle creation failed: "
                + result.stdout + result.stderr
            )

        self.spawned = True

        print(
            f"DYNAMIC OBSTACLE CREATED: "
            f"X={x:.3f}, Y={y:.3f}, Z={z:.3f}",
            flush=True
        )

        return True

    def try_spawn(
        self, path, drone, goals,
        transform, safe_distance
    ):

        if not self.cfg["enabled"]:
            return None

        if self.spawned:
            return None

        position = self.choose_position(
            path, drone, goals,
            transform, safe_distance
        )

        if position is None:
            print(
                "DYNAMIC: No suitable position",
                flush=True
            )
            return None

        if self.spawn(position):
            return {
                "x": float(position[0]),
                "y": float(position[1]),
                "z": self.cfg["height"]
            }

        return None
