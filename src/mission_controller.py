#!/usr/bin/env python3

import math
import time
import yaml
import numpy as np
import rclpy

from pathlib import Path as FilePath
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.qos import qos_profile_sensor_data

from nav_msgs.msg import OccupancyGrid, Path, Odometry
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan

from tf2_ros import Buffer, TransformListener

from dijkstra import DijkstraPlanner
from map_utils import NavigationMap


class MissionController(Node):

    def __init__(self):
        super().__init__("mission_controller")

        root = FilePath(__file__).resolve().parents[1]

        with open(root / "config/route.yaml") as f:
            self.cfg = yaml.safe_load(f)

        self.nav = None
        self.map_received = None
        self.planning_metrics = []
        self.actual_distance = 0.0
        self.previous_position = None
        self.record_distance = False

        self.create_subscription(
            Odometry,
            "/odom",
            self.odom_callback,
            qos_profile_sensor_data
        )
        self.scan = None
        self.scan_received = None

        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.create_subscription(
            OccupancyGrid,
            "/map",
            self.map_callback,
            qos
        )

        self.create_subscription(
            LaserScan,
            "/scan",
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        self.path_pub = self.create_publisher(
            Path, "/planned_path", qos
        )

        print("MISSION CONTROLLER STARTED", flush=True)

    def odom_callback(self, msg):

        p = msg.pose.pose.position
        current = (p.x, p.y, p.z)

        if self.record_distance:
            if self.previous_position is not None:
                self.actual_distance += math.dist(
                    self.previous_position,
                    current
                )

            self.previous_position = current
        else:
            self.previous_position = None

    def map_callback(self, msg):

        grid = np.asarray(
            msg.data, dtype=np.int8
        ).reshape(msg.info.height, msg.info.width)

        self.nav = NavigationMap(
            grid,
            msg.info.resolution,
            msg.info.origin.position.x,
            msg.info.origin.position.y
        )

        self.nav.expand()
        self.map_received = time.monotonic()

    def scan_callback(self, msg):
        self.scan = msg
        self.scan_received = time.monotonic()

    def get_position(self):

        try:
            tf = self.tf_buffer.lookup_transform(
                "map", "base_footprint", Time()
            )

            p = tf.transform.translation

            return p.x, p.y, p.z

        except Exception:
            return None

    def min_lidar_distance(self):

        if self.scan is None:
            return None

        ranges = np.asarray(self.scan.ranges)

        valid = ranges[
            np.isfinite(ranges)
            & (ranges >= self.scan.range_min)
            & (ranges <= self.scan.range_max)
        ]

        if len(valid) == 0:
            return None

        return float(np.min(valid))

    def plan_route(self, start, goal):
        started = time.perf_counter()

        nav = self.nav

        path = None

        for margin in (0.10, 0.0):

            planner = DijkstraPlanner(
                resolution=nav.resolution,
                safe_distance=self.cfg["safe_distance"] + margin
            )

            path, metrics = planner.plan(
                nav.grid,
                nav.world_to_cell(*start),
                nav.world_to_cell(*goal)
            )

            print("Planning margin:", margin, flush=True)
            print("Planning:", metrics, flush=True)

            if path is not None:
                break

        if path is None:
            return None

        smooth = planner.smooth_path(nav.grid, path)

        points = [
            nav.cell_to_world(p) for p in smooth
        ]

        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()

        for x, y in points:

            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.1
            pose.pose.orientation.w = 1.0

            msg.poses.append(pose)

        self.path_pub.publish(msg)

        length = sum(
            math.dist(a, b)
            for a, b in zip(points, points[1:])
        )

        diagonal = sum(
            1 for a, b in zip(path, path[1:])
            if a[0] != b[0] and a[1] != b[1]
        )

        orthogonal = len(path)-1-diagonal

        record = {
            "start": start,
            "goal": goal,
            "planned_length_m": length,
            "planning_time_ms":
                (time.perf_counter()-started)*1000,
            "expanded_cells": metrics["expanded_cells"],
            "original_points": len(path),
            "diagonal_steps": diagonal,
            "orthogonal_steps": orthogonal,
            "smoothed_points": len(smooth),
            "turns_after_smoothing": max(0, len(smooth)-2)
        }

        self.planning_metrics.append(record)

        print("METRICS:", record, flush=True)

        return points


def main():

    rclpy.init()
    node = MissionController()

    try:
        deadline = time.monotonic() + 90

        while rclpy.ok():

            rclpy.spin_once(node, timeout_sec=0.2)

            pos = node.get_position()

            if (
                node.nav is not None
                and node.scan is not None
                and pos is not None
            ):
                break

            if time.monotonic() > deadline:
                raise RuntimeError("Sensors timeout")

        print("MAP READY")
        print("LIDAR READY")
        print("TF READY")
        print("Position:", pos)
        print("Min LiDAR:", node.min_lidar_distance())

        dx, dy = node.cfg["waypoints"][0]

        goal = (pos[0]-dx, pos[1]-dy)

        print("Target P1:", goal)

        points = node.plan_route(
            (pos[0], pos[1]), goal
        )

        if points is None:
            raise RuntimeError("No path")

        print("Planned points:")

        for i, (x, y) in enumerate(points, 1):
            print(f"{i}: X={x:.3f}, Y={y:.3f}")

        print("NAVIGATION TEST PASSED")
        print("Path published to /planned_path")

        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
