import math
import os
import time
import rclpy

from rclpy.time import Time
from coordinates import calculate_velocity
from coordinates import map_velocity_to_ned
from route import calculate_targets
from dijkstra import DijkstraPlanner
from dynamic_obstacle import DynamicObstacle


class ReplanRequired(Exception):
    pass


class Navigation:

    def __init__(self, controller, send_velocity):
        self.node = controller
        self.send_velocity = send_velocity
        self.cfg = controller.cfg

        self.max_speed = self.cfg["max_speed"]
        self.tolerance = self.cfg["tolerance"]
        self.safe_distance = self.cfg["safe_distance"]
        self.minimum_lidar = float("inf")
        self.total_replans = 0
        self.results = []
        self.cached_map = None
        self.cached_blocked = None

        self.dynamic = (
            DynamicObstacle()
            if os.environ.get("COURSEWORK_T4") == "1"
            else None
        )

        self.dynamic_event = None

    def stop(self):
        self.send_velocity(0.0, 0.0, 0.0)

    def get_yaw(self):
        tf = self.node.tf_buffer.lookup_transform(
            "map", "odom_2d", Time()
        )

        q = tf.transform.rotation

        return math.atan2(
            2 * (q.w*q.z + q.x*q.y),
            1 - 2 * (q.y*q.y + q.z*q.z)
        )

    def get_position(self):

        for _ in range(20):
            rclpy.spin_once(
                self.node, timeout_sec=0.0
            )

        tf = self.node.tf_buffer.lookup_transform(
            "map", "base_footprint", Time()
        )

        stamp = Time.from_msg(tf.header.stamp)

        age = (
            self.node.get_clock().now() - stamp
        ).nanoseconds / 1e9

        if age > 2.0:
            raise RuntimeError(
                f"TF timeout: {age:.2f} s"
            )

        p = tf.transform.translation
        pos = (p.x, p.y, p.z)

        if pos is None:
            raise RuntimeError("TF unavailable")

        if self.node.scan_received is None:
            raise RuntimeError("LiDAR unavailable")

        deadline = time.monotonic() + 10.0

        while True:

            scan_stamp = Time.from_msg(
                self.node.scan.header.stamp
            )

            scan_age = (
                self.node.get_clock().now() - scan_stamp
            ).nanoseconds / 1e9

            real_age = (
                time.monotonic()
                - self.node.scan_received
            )

            if 0.0 <= scan_age <= 0.5 and real_age <= 3.0:
                break

            self.stop()

            if time.monotonic() >= deadline:
                raise RuntimeError(
                    f"LiDAR timeout: "
                    f"sim_age={scan_age:.3f}, "
                    f"real_age={real_age:.3f}"
                )

            rclpy.spin_once(
                self.node, timeout_sec=0.1
            )

        if self.node.map_received is None:
            raise RuntimeError("Map unavailable")

        if time.monotonic() - self.node.map_received > 30:
            raise RuntimeError("Map timeout")

        tf = self.node.tf_buffer.lookup_transform(
            "map", "base_footprint", Time()
        )

        stamp = Time.from_msg(tf.header.stamp)

        age = (
            self.node.get_clock().now() - stamp
        ).nanoseconds / 1e9

        if age > 2.0:
            raise RuntimeError("TF timeout after LiDAR check")

        p = tf.transform.translation

        return (p.x, p.y, p.z)

    def segment_is_safe(self, start, target):

        nav = self.node.nav

        planner = DijkstraPlanner(
            resolution=nav.resolution,
            safe_distance=self.safe_distance
        )

        a = nav.world_to_cell(*start)
        b = nav.world_to_cell(*target)

        if not nav.contains(a) or not nav.contains(b):
            return False

        if self.cached_map is not nav:
            self.cached_blocked, _ = planner.prepare_map(
                nav.grid
            )
            self.cached_map = nav

        blocked = self.cached_blocked

        safe = planner.line_is_free(blocked, a, b)

        if not safe:
            print(
                f"BLOCKED SEGMENT: {start} -> {target}",
                flush=True
            )
            print(
                f"Start cell: {a}, blocked={blocked[a[1], a[0]]}",
                flush=True
            )
            print(
                f"Target cell: {b}, blocked={blocked[b[1], b[0]]}",
                flush=True
            )

        return safe

    def move_to(self, target, tolerance):

        tx, ty = target

        deadline = time.monotonic() + 600

        try:
            while time.monotonic() < deadline:

                x, y, z = self.get_position()

                distance = self.node.min_lidar_distance()

                if distance is None:
                    raise RuntimeError("Invalid LiDAR")

                self.minimum_lidar = min(
                    self.minimum_lidar, distance
                )

                if distance <= self.safe_distance:
                    raise RuntimeError(
                        f"Obstacle: {distance:.3f} m"
                    )

                error = math.hypot(tx-x, ty-y)

                print(
                    f"X={x:.3f} Y={y:.3f} "
                    f"Error={error:.3f} "
                    f"LiDAR={distance:.3f}",
                    flush=True
                )

                if error <= tolerance:
                    return error

                if not self.segment_is_safe(
                    (x, y), target
                ):
                    raise ReplanRequired(
                        "Current segment blocked"
                    )

                clearance = distance - self.safe_distance

                speed_limit = min(
                    self.max_speed,
                    max(0.0, clearance * 0.5)
                )

                vx, vy = calculate_velocity(
                    x, y, tx, ty,
                    max_speed=speed_limit
                )

                yaw = self.get_yaw()

                velocity = map_velocity_to_ned(
                    vx, vy, yaw
                )

                self.send_velocity(*velocity)
                time.sleep(0.1)

            raise RuntimeError("Movement timeout")

        finally:
            self.stop()

    def execute(self, origin):

        targets = calculate_targets(
            origin,
            self.cfg["waypoints"]
        )

        self.results.clear()
        results = self.results

        for i, goal in enumerate(targets, 1):

            self.stop()

            print(f"\nTARGET P{i}: {goal}", flush=True)

            x, y, z = self.get_position()

            replans = 0
            stalled_replans = 0
            progress_anchor = (x, y)
            waypoint_deadline = time.monotonic() + 1800

            while True:

                if time.monotonic() > waypoint_deadline:
                    raise RuntimeError("Waypoint timeout")

                self.stop()

                x, y, z = self.get_position()

                path = self.node.plan_route(
                    (x, y), goal
                )

                if path is None:

                    self.stop()

                    print(
                        f"NO PATH TO P{i}: WAITING FOR MAP UPDATE",
                        flush=True
                    )

                    retry_deadline = min(
                        time.monotonic()
                        + self.cfg["replan_timeout"],
                        waypoint_deadline
                    )

                    while (
                        path is None
                        and time.monotonic() < retry_deadline
                    ):

                        wait_until = min(
                            time.monotonic()
                            + self.cfg["replan_interval"],
                            retry_deadline
                        )

                        while time.monotonic() < wait_until:

                            self.stop()

                            rclpy.spin_once(
                                self.node,
                                timeout_sec=0.1
                            )

                        x, y, z = self.get_position()

                        distance = self.node.min_lidar_distance()

                        if distance is None:
                            raise RuntimeError("Invalid LiDAR")

                        self.minimum_lidar = min(
                            self.minimum_lidar, distance
                        )

                        if distance <= self.safe_distance:
                            raise RuntimeError(
                                "Critical obstacle proximity"
                            )

                        path = self.node.plan_route(
                            (x, y), goal
                        )

                        if path is not None:
                            print(
                                "SAFE PATH RECOVERED",
                                flush=True
                            )

                    if path is None:
                        raise RuntimeError(
                            f"No safe path to P{i}: timeout"
                        )

                if (
                    self.dynamic is not None
                    and not self.dynamic.spawned
                    and i >= 2
                ):

                    self.stop()

                    transform = self.node.tf_buffer.lookup_transform(
                        "map",
                        "odom_2d",
                        Time()
                    )

                    event = self.dynamic.try_spawn(
                        [(x, y)] + path[1:-1] + [goal],
                        (x, y),
                        targets[i-1:],
                        transform,
                        self.safe_distance
                    )

                    if event is not None:

                        event["waypoint"] = i
                        event["simulation_time_s"] = (
                            self.node.get_clock().now().nanoseconds
                            / 1e9
                        )

                        event["drone_position"] = [x, y]
                        event["original_path"] = path

                        event["replans_before_spawn"] = (
                            self.total_replans
                        )

                        self.dynamic_event = event

                        print(
                            "DYNAMIC OBSTACLE SPAWNED",
                            event,
                            flush=True
                        )

                try:
                    for point in path[1:-1]:
                        self.move_to(point, 0.02)

                    error = self.move_to(
                        goal, self.tolerance
                    )

                    self.stop()
                    break

                except ReplanRequired as exc:

                    self.stop()
                    replans += 1
                    self.total_replans += 1

                    print(
                        f"REPLANNING {replans}: {exc}",
                        flush=True
                    )

                    x, y, z = self.get_position()

                    progress = math.dist(
                        progress_anchor, (x, y)
                    )

                    if progress >= 0.20:
                        stalled_replans = 0
                        progress_anchor = (x, y)
                    else:
                        stalled_replans += 1

                    print(
                        f"PROGRESS: {progress:.3f} m, "
                        f"Stalled replans: {stalled_replans}/10, "
                        f"Total replans: {replans}/50",
                        flush=True
                    )

                    if stalled_replans >= 10:
                        raise RuntimeError(
                            "No navigation progress"
                        )

                    if replans >= 50:
                        raise RuntimeError(
                            "Total replanning limit reached"
                        )

                    deadline = time.monotonic() + 3

                    while time.monotonic() < deadline:
                        rclpy.spin_once(
                            self.node,
                            timeout_sec=0.1
                        )
                        self.stop()

            results.append({
                "point": i,
                "target": goal,
                "error_m": error,
                "replans": replans
            })

            print(
                f"P{i} REACHED: error={error:.3f} m",
                flush=True
            )

        print("ALL WAYPOINTS REACHED", flush=True)

        return results
