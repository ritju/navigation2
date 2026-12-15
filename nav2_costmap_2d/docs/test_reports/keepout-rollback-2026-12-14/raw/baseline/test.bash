#!/usr/bin/env bash
set -eo pipefail
run_dir=$1
evidence=$2
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_PACKAGE_PATH CYCLONEDDS_URI
source /opt/ros/humble/setup.bash
export AMENT_PREFIX_PATH="$run_dir/install${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
export LD_LIBRARY_PATH="$run_dir/baseline/build:$run_dir/install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=189 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOG_DIR="$run_dir/ros-log-baseline"
mkdir -p "$ROS_LOG_DIR"
ldd "$run_dir/baseline/build/test/integration/inflation_tests_exec" > "$evidence/linkage.txt"
exec ctest --test-dir "$run_dir/baseline/build" --no-tests=error -R '^inflation_tests$' \
  --output-on-failure --output-junit "$evidence/inflation-ctest.xml"
