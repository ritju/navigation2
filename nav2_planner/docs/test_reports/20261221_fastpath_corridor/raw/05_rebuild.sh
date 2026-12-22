set -e
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export B=/tmp/capella-fp-20261221
export ROS_DOMAIN_ID=99 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOG_DIR=$B/ros-logs
mkdir -p "$ROS_LOG_DIR"
cmake --build "$B" -j3 --target planner_server test_fast_path_corridor test_dynamic_parameters
