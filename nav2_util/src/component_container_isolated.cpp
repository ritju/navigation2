// Copyright 2021 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <chrono>
#include <csignal>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "nav2_util/component_manager_isolated.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "nav2_msgs/srv/manage_lifecycle_nodes.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{
volatile std::sig_atomic_t stop_requested = 0;

void requestStop(int signal_number)
{
  if (signal_number == SIGINT || signal_number == SIGTERM) {
    stop_requested = 1;
  }
}

bool shutdownLifecycleManagers(const rclcpp::Node::SharedPtr & container)
{
  rclcpp::NodeOptions options;
  options.use_global_arguments(false);
  options.context(container->get_node_base_interface()->get_context());
  auto client_node = std::make_shared<rclcpp::Node>(
    std::string(container->get_name()) + "_shutdown", container->get_namespace(), options);
  using Manage = nav2_msgs::srv::ManageLifecycleNodes;
  for (const auto & name : {"lifecycle_manager_navigation", "lifecycle_manager_localization"}) {
    auto client = client_node->create_client<Manage>(std::string(name) + "/manage_nodes");
    if (!client->wait_for_service(std::chrono::seconds(1))) {
      RCLCPP_INFO(container->get_logger(), "%s absent, skipping lifecycle request", name);
      continue;
    }
    if (std::string(name) == "lifecycle_manager_localization") {
      // LifecycleManager's internal GetState deadline is shorter than a large
      // LoadMap. Drain that serialized service queue before requesting cleanup.
      auto state_client = client_node->create_client<lifecycle_msgs::srv::GetState>(
        "map_server/get_state");
      if (state_client->wait_for_service(std::chrono::seconds(1))) {
        auto state = state_client->async_send_request(
          std::make_shared<lifecycle_msgs::srv::GetState::Request>());
        if (rclcpp::spin_until_future_complete(client_node, state, std::chrono::seconds(30)) !=
          rclcpp::FutureReturnCode::SUCCESS)
        {
          RCLCPP_ERROR(container->get_logger(), "Timed out waiting for in-flight map service");
          return false;
        }
      }
    }
    auto request = std::make_shared<Manage::Request>();
    request->command = Manage::Request::SHUTDOWN;
    auto future = client->async_send_request(request);
    if (rclcpp::spin_until_future_complete(client_node, future, std::chrono::seconds(30)) !=
      rclcpp::FutureReturnCode::SUCCESS || !future.get()->success)
    {
      RCLCPP_ERROR(container->get_logger(), "Lifecycle shutdown failed: %s", name);
      return false;
    }
    RCLCPP_INFO(container->get_logger(), "Lifecycle shutdown complete: %s", name);
  }
  return true;
}
}  // namespace

int main(int argc, char * argv[])
{
  // Signal handlers only set a flag. Keep ROS valid until all cleanup has finished.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, requestStop);
  std::signal(SIGTERM, requestStop);
  bool use_multi_threaded_executor{false};
  std::vector<std::string> args = rclcpp::remove_ros_arguments(argc, argv);
  for (auto & arg : args) {
    if (arg == std::string("--use_multi_threaded_executor")) {
      use_multi_threaded_executor = true;
    }
  }
  auto exec = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  rclcpp::Node::SharedPtr node;
  if (use_multi_threaded_executor) {
    using ComponentManagerIsolated =
      nav2_util::ComponentManagerIsolated<rclcpp::executors::MultiThreadedExecutor>;
    node = std::make_shared<ComponentManagerIsolated>(exec);
  } else {
    using ComponentManagerIsolated =
      nav2_util::ComponentManagerIsolated<rclcpp::executors::SingleThreadedExecutor>;
    node = std::make_shared<ComponentManagerIsolated>(exec);
  }
  exec->add_node(node);
  while (rclcpp::ok() && !stop_requested) {
    exec->spin_once(std::chrono::milliseconds(50));
  }
  RCLCPP_INFO(node->get_logger(), "Stop requested; shutting down with ROS context still valid");
  if (!rclcpp::ok() || !shutdownLifecycleManagers(node)) {
    // A failed/externally invalidated context cannot support safe component cleanup.
    // Return a failure status rather than reporting this fallback as a clean exit.
    std::_Exit(2);
  }
  exec->remove_node(node);
  node.reset();
  exec.reset();
  rclcpp::shutdown();
  return 0;
}
