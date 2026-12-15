#!/bin/bash

pkill -f '[p]lanar_odometry.py' || true
pkill -f '[p]lanar_scan.py' || true
pkill -f '[s]lam_toolbox' || true
pkill -f '[p]arameter_bridge' || true
pkill -f '[s]tatic_transform_publisher' || true
pkill -f '[s]im_vehicle.py' || true
pkill -f '[m]avproxy.py' || true
pkill -f '[a]rducopter' || true
pkill -f '[g]z sim' || true
pkill -f '[r]viz2' || true
pkill -f '[m]icro_ros_agent' || true

sleep 3

echo "Симуляцію зупинено."
