#!/usr/bin/env python3

import time
import math
import sys
import rclpy
import yaml
import json
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))

from mission_controller import MissionController
from navigation import Navigation
from pymavlink import mavutil

ROOT = Path(__file__).resolve().parent

with open(ROOT / "config/route.yaml") as f:
    CFG = yaml.safe_load(f)

HEIGHT = CFG["flight_height"]
MAX_SPEED = CFG["max_speed"]
TOLERANCE = CFG["tolerance"]
SAFE_DISTANCE = CFG["safe_distance"]

print("Variant:", CFG["variant"])
print("Route:", CFG["route"])
print("Planner:", CFG["planner"])
print("Max speed:", MAX_SPEED)
print("Tolerance:", TOLERANCE)
print("Safe distance:", SAFE_DISTANCE)

print("Connecting...", flush=True)

m = mavutil.mavlink_connection(
    "udpin:127.0.0.1:14551"
)

if not m.wait_heartbeat(timeout=60):
    raise RuntimeError("No heartbeat")

m.target_component = 1

print("CONNECTED", flush=True)

def command(cmd, *args):
    params = list(args) + [0] * (7-len(args))
    m.mav.command_long_send(
        m.target_system,
        m.target_component,
        cmd, 0, *params
    )

def position():
    return m.recv_match(
        type="LOCAL_POSITION_NED",
        blocking=True,
        timeout=3
    )

def send_velocity(vx, vy, vz=0.0):
    m.mav.set_position_target_local_ned_send(
        0,
        m.target_system,
        m.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        0x0DC7,
        0, 0, 0,
        vx, vy, vz,
        0, 0, 0,
        0, 0
    )


rclpy.init()
controller = MissionController()

from rclpy.parameter import Parameter

controller.set_parameters([
    Parameter(
        "use_sim_time",
        Parameter.Type.BOOL,
        True
    )
])

navigation = Navigation(
    controller, send_velocity
)

mission_started = None
mission_sim_started = None
results = []
mission_success = False
landing_confirmed = False
mission_error = None
origin = None

try:
    deadline = time.monotonic() + 90

    while time.monotonic() < deadline:
        rclpy.spin_once(controller, timeout_sec=0.2)

        pos = controller.get_position()
        distance = controller.min_lidar_distance()

        if (
            pos is not None
            and controller.nav is not None
            and distance is not None
            and distance > SAFE_DISTANCE
        ):
            break
    else:
        raise RuntimeError("Preflight checks failed")

    mission_started = None
    mission_sim_started = None
    results = []
    origin = (pos[0], pos[1])

    print("MISSION ORIGIN:", origin)

    print("Setting GUIDED mode...")
    m.set_mode_apm("GUIDED")

    deadline = time.monotonic() + 60

    while time.monotonic() < deadline:
        hb = m.recv_match(
            type="HEARTBEAT",
            condition="HEARTBEAT.get_srcComponent()==1",
            blocking=True,
            timeout=3
        )
        if hb and mavutil.mode_string_v10(hb) == "GUIDED":
            break
    else:
        raise RuntimeError("GUIDED mode failed")

    print("Waiting for sensors...")
    time.sleep(15)

    print("Arming...")
    armed = False

    for attempt in range(12):
        command(
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            1
        )

        deadline = time.monotonic() + 10

        while time.monotonic() < deadline:
            hb = m.recv_match(
                type="HEARTBEAT",
            condition="HEARTBEAT.get_srcComponent()==1",
                blocking=True,
                timeout=2
            )

            if hb and hb.base_mode & 128:
                armed = True
                break

        if armed:
            break

        print("Waiting:", attempt+1, "/12")

    if not armed:
        raise RuntimeError("Arming failed")

    print("ARMED")

    controller.record_distance = True
    controller.previous_position = None
    mission_started = time.monotonic()
    mission_sim_started = controller.get_clock().now()

    print("TAKEOFF: 3 metres")

    command(
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0, 0, 0, 0, 0, 0, HEIGHT
    )

    deadline = time.monotonic() + 240

    while time.monotonic() < deadline:
        for _ in range(10):
            rclpy.spin_once(
                controller, timeout_sec=0.0
            )

        p = position()

        if p:
            print(f"Height: {-p.z:.2f} m")

            if p.z <= -2.8:
                start = p.time_boot_ms
                break
    else:
        raise RuntimeError("Takeoff timeout")

    print("HEIGHT REACHED")
    print("HOVERING")

    deadline = time.monotonic() + 180

    while time.monotonic() < deadline:
        for _ in range(10):
            rclpy.spin_once(
                controller, timeout_sec=0.0
            )

        p = position()

        if p and p.time_boot_ms - start >= 5000:
            break
    else:
        raise RuntimeError("Hover timeout")

    print("HOVER COMPLETE")
    print("R02 MISSION START")

    results = navigation.execute(origin)

    if navigation.dynamic is not None:

        event = navigation.dynamic_event

        if event is None:
            raise RuntimeError(
                "T4 FAILED: Dynamic obstacle was not created"
            )

        event["replans_after_spawn"] = (
            navigation.total_replans
            - event["replans_before_spawn"]
        )

        if event["replans_after_spawn"] < 1:
            raise RuntimeError(
                "T4 FAILED: No replanning after obstacle spawn"
            )

        print("T4 VALIDATION PASSED", flush=True)

    mission_success = True

    print("ROUTE R02 COMPLETE")

except BaseException as exc:
    mission_error = str(exc)
    print("MISSION ERROR:", mission_error)
    raise


finally:
    navigation.stop()
    print("LANDING")
    m.set_mode_apm("LAND")

    deadline = time.monotonic() + 300

    while time.monotonic() < deadline:

        for _ in range(20):
            rclpy.spin_once(
                controller, timeout_sec=0.0
            )

        hb = m.recv_match(
            type="HEARTBEAT",
            condition="HEARTBEAT.get_srcComponent()==1",
            blocking=True,
            timeout=3
        )

        if hb and not hb.base_mode & 128:
            landing_confirmed = True
            print("LANDING COMPLETE")
            break
    else:
        print("WARNING: Landing not confirmed")

    controller.record_distance = False

    elapsed = None
    sim_elapsed = None

    if mission_started is not None:
        elapsed = time.monotonic()-mission_started

    if mission_sim_started is not None:
        sim_elapsed = (
            controller.get_clock().now()
            - mission_sim_started
        ).nanoseconds / 1e9

    report = {
        "variant": CFG["variant"],
        "route": CFG["route"],
        "planner": CFG["planner"],
        "tolerance_m": TOLERANCE,
        "safe_distance_m": SAFE_DISTANCE,
        "max_speed_m_s": MAX_SPEED,
        "origin": origin,
        "success": mission_success and landing_confirmed,
        "landing_confirmed": landing_confirmed,
        "error": mission_error,
        "mission_time_real_s": elapsed,
        "mission_time_sim_s": sim_elapsed,
        "actual_distance_m": controller.actual_distance,
        "minimum_lidar_m": (
            navigation.minimum_lidar
            if math.isfinite(navigation.minimum_lidar)
            else None
        ),
        "waypoints": navigation.results,
        "planning": controller.planning_metrics,
        "total_planned_length_m": sum(
            r["planned_length_m"]
            for r in controller.planning_metrics
        ),
        "total_planning_time_ms": sum(
            r["planning_time_ms"]
            for r in controller.planning_metrics
        ),
        "total_expanded_cells": sum(
            r["expanded_cells"]
            for r in controller.planning_metrics
        ),
        "total_replans": navigation.total_replans,
        "dynamic_enabled": navigation.dynamic is not None,
        "dynamic_obstacle": navigation.dynamic_event
    }

    log_path = ROOT / "logs/mission_results.json"
    log_path.parent.mkdir(exist_ok=True)

    with open(log_path, "w") as f:
        json.dump(report, f, indent=4)

    print("MISSION REPORT SAVED:", log_path)

    m.close()
    controller.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
