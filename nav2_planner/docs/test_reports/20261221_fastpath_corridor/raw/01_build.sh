set -e
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export B=/tmp/capella-fp-20261221
export ROS_DOMAIN_ID=99 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOG_DIR=$B/ros-logs
mkdir -p "$ROS_LOG_DIR"
cmake -S src/navigation2/nav2_planner -B "$B" -DCMAKE_INSTALL_PREFIX="$PWD/install" -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_FLAGS_DEBUG="-O0 -g0"
cmake --build "$B" -j3 --target planner_server test_dynamic_parameters
