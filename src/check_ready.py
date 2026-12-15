import time
import rclpy

from mission_controller import MissionController
from autopilot import Autopilot

rclpy.init()
node = MissionController()
ap = None

try:
    deadline = time.monotonic() + 90

    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)

        pos = node.get_position()

        if (
            node.nav is not None
            and node.scan is not None
            and pos is not None
        ):
            break
    else:
        raise RuntimeError("Sensors timeout")

    print("MAP: OK")
    print("TF: OK")
    print("POSITION:", pos)

    distance = node.min_lidar_distance()

    if distance is None:
        raise RuntimeError("Invalid LiDAR data")

    print("LIDAR: OK")
    print("Minimum distance:", distance)

    if distance < node.cfg["safe_distance"]:
        raise RuntimeError("Obstacle too close")

    ap = Autopilot()
    state = ap.get_state()

    if state["armed"]:
        raise RuntimeError("Drone already armed")

    print("AUTOPILOT: OK")
    print("CONFIGURATION: OK")
    print("SYSTEM READY FOR T2")

finally:
    if ap is not None:
        ap.close()

    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()
