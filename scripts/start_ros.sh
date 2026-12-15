#!/bin/bash
set -e

cd "$(dirname "$0")/.."

source /opt/ros/jazzy/setup.bash

if [ -f install/setup.bash ]; then
    source install/setup.bash
fi

mkdir -p logs

ros2 run ros_gz_bridge parameter_bridge \
    '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' \
    '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
    > logs/bridge.log 2>&1 &

ros2 run ros_gz_bridge parameter_bridge \
    '/coursework/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
    '/coursework/odometry_tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' \
    --ros-args \
    -r /coursework/odometry:=/odom \
    -r /coursework/odometry_tf:=/tf \
    > logs/odom_bridge.log 2>&1 &

sleep 5

python3 -u src/planar_odometry.py \
    --ros-args -p use_sim_time:=true \
    > logs/planar.log 2>&1 &

ros2 run tf2_ros static_transform_publisher \
    --x 0 --y 0 --z 0 \
    --roll 0 --pitch 0 --yaw 0 \
    --frame-id base_footprint \
    --child-frame-id coursework_lidar_2d \
    > logs/tf_2d.log 2>&1 &

python3 -u src/planar_scan.py \
    --ros-args -p use_sim_time:=true \
    > logs/scan_2d.log 2>&1 &

ros2 launch slam_toolbox online_async_launch.py \
    slam_params_file:="$PWD/config/slam.yaml" \
    use_sim_time:=true \
    > logs/slam.log 2>&1 &

wait
