#!/bin/bash
set -e

cd "$(dirname "$0")/.."

source /opt/ros/jazzy/setup.bash

GZ_DIR="${ARDUPILOT_GAZEBO_DIR:-$HOME/projects/ardupilot_gazebo}"

export GZ_CONFIG_PATH=$(find /opt/ros/jazzy/opt -type d -path '*/share/gz' | paste -sd: -)
export GZ_SIM_SYSTEM_PLUGIN_PATH="$GZ_DIR/build"
export GZ_SIM_RESOURCE_PATH="$PWD/simulation/models:$GZ_DIR/models:$GZ_DIR/worlds"

case "${1:-base}" in
    base)
        WORLD="simulation/worlds/coursework.sdf"
        ;;
    static|dynamic)
        WORLD="simulation/worlds/coursework_static.sdf"
        ;;
    *)
        echo "Використання: $0 base|static|dynamic"
        exit 1
        ;;
esac

gz sim -s -r -v 3 --headless-rendering "$WORLD"
