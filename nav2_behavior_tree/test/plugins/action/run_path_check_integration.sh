#!/usr/bin/env bash
set -eu
# Isolate the simulated map, transforms and action server from the navigation stack.
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=${PATH_CHECK_TEST_DOMAIN:-$((60 + $$ % 40))}
server=${PATH_CHECK_SERVER:-$(ros2 pkg prefix capella_path_check)/lib/capella_path_check/path_check}
"$server" --ros-args -r /local_costmap/costmap_raw:=/global_costmap/costmap_raw \
  -r /local_costmap/published_footprint:=/global_costmap/published_footprint &
pid=$!
trap 'kill -INT "$pid" 2>/dev/null || true; wait "$pid" || true' EXIT
export LD_LIBRARY_PATH="$(dirname "$1"):${LD_LIBRARY_PATH:-}"
"$@"
