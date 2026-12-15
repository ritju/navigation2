#!/usr/bin/env bash
set -eo pipefail
run_dir=$1
evidence=$2
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_PACKAGE_PATH
source /opt/ros/humble/setup.bash
export AMENT_PREFIX_PATH="$run_dir/install${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
export CMAKE_PREFIX_PATH="$run_dir/install${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$run_dir/install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
for package in nav2_util nav2_costmap_2d nav2_map_server; do
  echo "Building $package"
  package_build="$run_dir/build/$package"
  (
    set -ex
    cmake -S "src/navigation2/$package" -B "$package_build" \
      -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$run_dir/install"
    cmake --build "$package_build" --parallel 4
    cmake --install "$package_build"
  ) > "$evidence/build-cmake-$package.log" 2>&1
  echo "Built and installed $package"
done
