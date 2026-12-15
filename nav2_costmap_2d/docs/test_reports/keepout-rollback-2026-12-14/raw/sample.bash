#!/usr/bin/env bash
set -eo pipefail
run_dir=$1
evidence=$2
mode=$3
sample_dir="$run_dir/sample"
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_PACKAGE_PATH CYCLONEDDS_URI
source /opt/ros/humble/setup.bash
export AMENT_PREFIX_PATH="$run_dir/install${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
export CMAKE_PREFIX_PATH="$run_dir/install${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$run_dir/install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
if [[ "$mode" == build ]]; then
  mkdir -p "$sample_dir"
  cp "$evidence/sample-CMakeLists.txt" "$sample_dir/CMakeLists.txt"
  python3 "$evidence/sample-source.py" \
    src/navigation2/nav2_costmap_2d/test/unit/keepout_filter_test.cpp "$sample_dir/keepout_grid_sample.cpp"
  cmake -S "$sample_dir" -B "$sample_dir/build" -DCMAKE_BUILD_TYPE=Release
  cmake --build "$sample_dir/build" --parallel 2
else
  export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=188 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export ROS_LOG_DIR="$run_dir/ros-log-sample"
  mkdir -p "$ROS_LOG_DIR"
  timeout 30s "$sample_dir/build/keepout_grid_sample" --gtest_filter=TestNode.testMaskRePublish \
    --gtest_output="xml:$evidence/keepout-sample.xml"
fi
