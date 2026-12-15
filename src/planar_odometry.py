import math
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class PlanarOdometry(Node):

    def __init__(self):
        super().__init__("planar_odometry")

        self.publisher = self.create_publisher(
            Odometry, "/odom_2d", 10
        )

        self.broadcaster = TransformBroadcaster(self)

        self.create_subscription(
            Odometry,
            "/odom",
            self.callback,
            qos_profile_sensor_data
        )

        self.get_logger().info("PLANAR ODOMETRY STARTED")

    def callback(self, msg):

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        yaw = math.atan2(
            2 * (q.w*q.z + q.x*q.y),
            1 - 2 * (q.y*q.y + q.z*q.z)
        )

        out = Odometry()

        out.header = msg.header
        out.header.frame_id = "odom_2d"
        out.child_frame_id = "base_footprint"

        out.pose.pose.position.x = p.x
        out.pose.pose.position.y = p.y
        out.pose.pose.position.z = 0.0

        out.pose.pose.orientation.z = math.sin(yaw/2)
        out.pose.pose.orientation.w = math.cos(yaw/2)

        self.publisher.publish(out)

        tf = TransformStamped()
        tf.header = out.header
        tf.child_frame_id = out.child_frame_id

        tf.transform.translation.x = p.x
        tf.transform.translation.y = p.y
        tf.transform.translation.z = 0.0

        tf.transform.rotation = out.pose.pose.orientation

        self.broadcaster.sendTransform(tf)


def main():
    rclpy.init()
    node = PlanarOdometry()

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
