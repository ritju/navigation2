set -e
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export B=/tmp/capella-fp-20261221
export ROS_DOMAIN_ID=99 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOG_DIR=$B/ros-logs
mkdir -p "$ROS_LOG_DIR"
export LD_LIBRARY_PATH="$B:$LD_LIBRARY_PATH"
for t in test_fast_path_corridor test_dynamic_parameters; do
  ldd "$B/test/$t" | grep libplanner_server_core
done
rc=0
ctest --test-dir "$B" -V -R '^(test_fast_path_corridor|test_dynamic_parameters)$' || rc=$?
for t in test_fast_path_corridor test_dynamic_parameters; do
  cp "$B/test_results/nav2_planner/$t.gtest.xml" "$report/raw/06-$t.xml"
done
exit "$rc"
