#!/usr/bin/env bash
# Build the colcon workspace (low parallelism: 8 GB host).
set -eo pipefail
source /root/cnc_demo/scripts/env.sh
cd $CNC_DEMO/ros2_ws
MAKEFLAGS=-j2 colcon build --symlink-install --parallel-workers 2 --event-handlers console_cohesion- "$@"
