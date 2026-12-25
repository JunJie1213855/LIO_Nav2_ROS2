#!/usr/bin/env bash
set -e
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
ESTIMATOR="${1:-srf}"
case "$ESTIMATOR" in srf|rf2o) ;; *) echo "Usage: $0 [srf|rf2o] [launch arguments...]"; exit 2;; esac
if [ "$#" -gt 0 ]; then shift; fi
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
exec ros2 launch nav2_planner_bringup exploration_2d_launch.py estimator:="$ESTIMATOR" "$@"
