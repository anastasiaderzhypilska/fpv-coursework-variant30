import rclpy
import numpy as np

from pathlib import Path
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile
from rclpy.qos import DurabilityPolicy


class MapReader(Node):

    def __init__(self):
        super().__init__("coursework_map_reader")

        self.received = False

        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.subscription = self.create_subscription(
            OccupancyGrid,
            "/map",
            self.callback,
            qos
        )

    def callback(self, msg):

        width = msg.info.width
        height = msg.info.height

        grid = np.array(
            msg.data, dtype=np.int8
        ).reshape(height, width)

        Path("maps").mkdir(exist_ok=True)

        np.savez(
            "maps/live_map.npz",
            grid=grid,
            resolution=msg.info.resolution,
            origin_x=msg.info.origin.position.x,
            origin_y=msg.info.origin.position.y
        )

        print("Map received")
        print("Width:", width)
        print("Height:", height)
        print("Resolution:", msg.info.resolution)
        print("Free cells:", np.sum(grid == 0))
        print("Occupied cells:", np.sum(grid >= 50))
        print("Unknown cells:", np.sum(grid < 0))
        print("Map saved: maps/live_map.npz")

        self.received = True


def main():

    rclpy.init()
    node = MapReader()

    try:
        while rclpy.ok() and not node.received:
            rclpy.spin_once(node, timeout_sec=1.0)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
