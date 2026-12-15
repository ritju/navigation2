#!/usr/bin/env bash
set -eo pipefail
run_dir=$1
revision=$2
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_PACKAGE_PATH
source /opt/ros/humble/setup.bash
export AMENT_PREFIX_PATH="$run_dir/install${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
export CMAKE_PREFIX_PATH="$run_dir/install${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$run_dir/install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
mkdir -p "$run_dir/baseline/source"
set -x
git -C src/navigation2 archive "$revision" nav2_costmap_2d | tar -x -C "$run_dir/baseline/source"
cmake -S "$run_dir/baseline/source/nav2_costmap_2d" -B "$run_dir/baseline/build" \
  -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$run_dir/baseline/install"
cmake --build "$run_dir/baseline/build" --parallel 4 --target inflation_tests_exec
