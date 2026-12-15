#!/bin/bash
set -e

cd "$(dirname "$0")/.."

source /opt/ros/jazzy/setup.bash

GZ_DIR="${ARDUPILOT_GAZEBO_DIR:-$HOME/projects/ardupilot_gazebo}"

export GZ_CONFIG_PATH=$(find /opt/ros/jazzy/opt -type d -path '*/share/gz' | paste -sd: -)
export GZ_SIM_RESOURCE_PATH="$PWD/simulation/models:$GZ_DIR/models:$GZ_DIR/worlds"

gz sim -g --render-engine-gui ogre
