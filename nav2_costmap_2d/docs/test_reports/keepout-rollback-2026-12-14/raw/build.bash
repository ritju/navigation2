#!/usr/bin/env bash
set -eo pipefail
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_PACKAGE_PATH
source /opt/ros/humble/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL=4
export MAKEFLAGS=-j4
colcon --log-base "$1/log" build \
  --paths src/navigation2/nav2_util src/navigation2/nav2_costmap_2d src/navigation2/nav2_map_server \
  --build-base "$1/build" --install-base "$1/install" \
  --merge-install --executor sequential --event-handlers console_cohesion+ \
  --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
