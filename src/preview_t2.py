import time
import math
import rclpy

from mission_controller import MissionController

rclpy.init()
node = MissionController()

try:
    deadline = time.monotonic() + 90

    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        pos = node.get_position()

        if node.nav is not None and pos is not None:
            break
    else:
        raise RuntimeError("Navigation unavailable")

    origin = pos[:2]
    start = origin
    total = 0.0

    for i, (dx, dy) in enumerate(
        node.cfg["waypoints"], 1
    ):
        goal = (origin[0]-dx, origin[1]-dy)

        print(f"\nTARGET P{i}: {goal}")

        path = node.plan_route(start, goal)

        if path is None:
            raise RuntimeError(f"No path to P{i}")

        length = sum(
            math.dist(a, b)
            for a, b in zip(path, path[1:])
        )

        total += length

        print("Smoothed length:", round(length, 3))
        print(f"P{i} PLANNING OK")

        start = goal

    print("\nTotal smoothed length:", round(total, 3))
    print("T2 PREVIEW PASSED")

finally:
    node.destroy_node()
    rclpy.shutdown()
