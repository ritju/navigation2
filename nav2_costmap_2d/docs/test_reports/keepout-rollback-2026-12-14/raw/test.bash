#!/usr/bin/env bash
set -eo pipefail
run_dir=$1
evidence=$2
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_PACKAGE_PATH CYCLONEDDS_URI
source /opt/ros/humble/setup.bash
export AMENT_PREFIX_PATH="$run_dir/install${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
export LD_LIBRARY_PATH="$run_dir/install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=187
export ROS_LOG_DIR="$run_dir/ros-log"
mkdir -p "$ROS_LOG_DIR"
{
  env | sort | awk '/^(ROS_|RMW_IMPLEMENTATION=|AMENT_PREFIX_PATH=|LD_LIBRARY_PATH=)/'
  for package in nav2_util nav2_costmap_2d nav2_map_server; do
    ros2 pkg prefix "$package"
  done
} > "$evidence/test-environment.txt"
overall=0
for package in nav2_util nav2_costmap_2d nav2_map_server; do
  test_dir="$run_dir/build/$package"
  ctest --test-dir "$test_dir" -N > "$evidence/$package-inventory.log"
  command=(ctest --test-dir "$test_dir" --no-tests=error --output-on-failure --output-junit "$evidence/$package-ctest.xml" -LE '^linter$' -j1)
  printf 'start_utc=%s\n' "$(date -u +'%FT%TZ')" > "$evidence/$package.status"
  printf 'command=' >> "$evidence/$package.status"
  printf '%q ' "${command[@]}" >> "$evidence/$package.status"
  printf '\n' >> "$evidence/$package.status"
  code=0
  "${command[@]}" > "$evidence/$package.log" 2>&1 || code=$?
  printf 'end_utc=%s\nexit_code=%s\n' "$(date -u +'%FT%TZ')" "$code" >> "$evidence/$package.status"
  if ((code != 0)); then
    overall=$code
  fi
  if [[ -d "$test_dir/test_results/$package" ]]; then
    mkdir -p "$evidence/gtest/$package"
    cp -a "$test_dir/test_results/$package/." "$evidence/gtest/$package/"
  fi
  tail -8 "$evidence/$package.log"
done
for phase in publish response shutdown; do
  test_logs="$run_dir/build/nav2_map_server/map_switch_${phase}_results"
  if [[ -d "$test_logs" ]]; then
    mkdir -p "$evidence/map-switch-$phase"
    find "$test_logs" -maxdepth 1 -type f \( -name '*.json' -o -name '*.log' \) \
      -exec cp {} "$evidence/map-switch-$phase/" \;
  fi
done
exit "$overall"
