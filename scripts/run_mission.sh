#!/bin/bash
set -eo pipefail

cd "$(dirname "$0")/.."

source /opt/ros/jazzy/setup.bash

if [ -f install/setup.bash ]; then
    source install/setup.bash
fi

export PYTHONPATH="$PWD/src:${PYTHONPATH:-}"

mkdir -p logs

case "${1:-base}" in
    base|static)
        export COURSEWORK_T4=0
        ;;
    dynamic)
        export COURSEWORK_T4=1
        ;;
    *)
        echo "Використання: $0 base|static|dynamic"
        exit 1
        ;;
esac

python3 -u flight_mission.py \
    --ros-args -p use_sim_time:=true \
    2>&1 | tee "logs/mission_$(date +%Y%m%d_%H%M%S).log"
