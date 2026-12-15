#!/bin/bash
set -e

ARDU_DIR="${ARDUPILOT_DIR:-$HOME/projects/ardupilot}"

export PATH="$ARDU_DIR/Tools/autotest:$PATH"

cd "$ARDU_DIR"

tail -f /dev/null | sim_vehicle.py \
    -v ArduCopter \
    -f gazebo-iris \
    --model JSON \
    --no-rebuild \
    --out=127.0.0.1:14551
