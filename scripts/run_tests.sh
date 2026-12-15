#!/bin/bash
set -euo pipefail

cd "$(dirname "$0")/.."

export PYTHONPATH="$PWD/src:${PYTHONPATH:-}"

mkdir -p results/tables

python3 -m pytest tests/test_core.py tests/test_planner.py \
    --cov=coordinates \
    --cov=map_utils \
    --cov=route \
    --cov=dijkstra \
    --cov-report=term-missing \
    --cov-report=html:htmlcov \
    -v | tee results/tables/unit_tests.txt
