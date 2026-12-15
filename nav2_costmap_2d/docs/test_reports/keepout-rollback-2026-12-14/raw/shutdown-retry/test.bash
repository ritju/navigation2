#!/usr/bin/env bash
set -eo pipefail
run_dir=$1
evidence=$2
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_PACKAGE_PATH CYCLONEDDS_URI
source /opt/ros/humble/setup.bash
export AMENT_PREFIX_PATH="$run_dir/install${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
export LD_LIBRARY_PATH="$run_dir/install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOG_DIR="$run_dir/ros-log-shutdown-retry"
mkdir -p "$ROS_LOG_DIR"
exec /usr/bin/python3 src/navigation2/nav2_map_server/test/stress/component_shutdown_regression.py \
  --delay-library "$run_dir/build/nav2_map_server/libmap_switch_transport_delay.so" \
  --output "$evidence"
