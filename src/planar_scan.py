import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class PlanarScan(Node):

    def __init__(self):
        super().__init__("planar_scan")

        self.publisher = self.create_publisher(
            LaserScan,
            "/scan_2d",
            qos_profile_sensor_data
        )

        self.create_subscription(
            LaserScan,
            "/scan",
            self.callback,
            qos_profile_sensor_data
        )

        self.get_logger().info("PLANAR SCAN STARTED")

    def callback(self, msg):
        msg.header.frame_id = "coursework_lidar_2d"
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = PlanarScan()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
