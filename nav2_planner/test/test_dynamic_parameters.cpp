// Copyright (c) 2021, Samsung Research America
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
// limitations under the License. Reserved.

#include <math.h>

#include <chrono>
#include <memory>
#include <thread>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "nav2_util/lifecycle_node.hpp"
#include "nav2_planner/planner_server.hpp"
#include "rclcpp/rclcpp.hpp"

class PlannerShim : public nav2_planner::PlannerServer
{
public:
  PlannerShim()
  : nav2_planner::PlannerServer(rclcpp::NodeOptions())
  {
  }

  using PlannerServer::makeBaseFastOptions;
  using PlannerServer::costmap_ros_;
  using PlannerServer::fast_path_planner_;

  // Since we cannot call configure/activate due to costmaps
  // requiring TF
  void setDynamicCallback()
  {
    auto node = shared_from_this();
    // Add callback for dynamic parameters
    dyn_params_handler_ = node->add_on_set_parameters_callback(
      std::bind(&PlannerShim::dynamicParamsShim, this, std::placeholders::_1));
  }

  rcl_interfaces::msg::SetParametersResult
  dynamicParamsShim(std::vector<rclcpp::Parameter> parameters)
  {
    return dynamicParametersCallback(parameters);
  }
};

class RclCppFixture
{
public:
  RclCppFixture() {rclcpp::init(0, nullptr);}
  ~RclCppFixture() {rclcpp::shutdown();}
};
RclCppFixture g_rclcppfixture;

TEST(WPTest, test_dynamic_parameters)
{
  auto planner = std::make_shared<PlannerShim>();
  planner->setDynamicCallback();

  auto rec_param = std::make_shared<rclcpp::AsyncParametersClient>(
    planner->get_node_base_interface(), planner->get_node_topics_interface(),
    planner->get_node_graph_interface(),
    planner->get_node_services_interface());

  auto results = rec_param->set_parameters_atomically(
    {rclcpp::Parameter("expected_planner_frequency", 100.0)});

  rclcpp::spin_until_future_complete(
    planner->get_node_base_interface(),
    results);

  EXPECT_EQ(planner->get_parameter("expected_planner_frequency").as_double(), 100.0);

  // test edge case for = 0
  results = rec_param->set_parameters_atomically(
    {rclcpp::Parameter("expected_planner_frequency", -1.0)});

  rclcpp::spin_until_future_complete(
    planner->get_node_base_interface(),
    results);

  EXPECT_EQ(planner->get_parameter("expected_planner_frequency").as_double(), -1.0);
}

TEST(WPTest, terminalPolicyAndCorridorUpdates)
{
  auto server = std::make_shared<PlannerShim>();
  server->setDynamicCallback();
  auto map_ros = server->costmap_ros_;
  map_ros->set_parameters({
      rclcpp::Parameter("plugins", std::vector<std::string>{}),
      rclcpp::Parameter("width", 12), rclcpp::Parameter("height", 8),
      rclcpp::Parameter("resolution", 0.1),
      rclcpp::Parameter("footprint", "[[1.15,0.71],[1.15,-0.71],[-0.68,-0.71],[-0.68,0.71]]")});
  map_ros->configure();
  auto & fast = server->fast_path_planner_;
  fast = std::make_unique<nav2_planner::FastPathPlanner>();
  fast->configure(server, map_ros, nullptr, {});
  geometry_msgs::msg::PoseStamped start, goal;
  start.pose.position.x = 1.05;
  start.pose.position.y = 3.05;
  start.pose.orientation.w = 1.0;
  goal = start;
  goal.pose.position.x = 9.05;
  auto * map = map_ros->getCostmap();
  ASSERT_GE(map->getSizeInCellsX(), 110u);
  map->setCost(40, 35, 254);
  auto via = server->makeBaseFastOptions(start, goal, false, false, false);
  auto terminal = server->makeBaseFastOptions(start, goal, true, false, true);
  EXPECT_TRUE(via.allow_intrusion_exempt);
  EXPECT_FALSE(terminal.allow_intrusion_exempt);
  EXPECT_TRUE(terminal.strict_goal_footprint);
  using nav2_planner::FastPlanReason;
  ASSERT_TRUE(server->set_parameter(rclcpp::Parameter("corridor_intrusion_tol", 0.30)).successful);
  auto viz = std::make_shared<nav2_planner::PlanningDebugViz>();
  viz->configure(server, map_ros);
  viz->activate();
  fast->setDebugViz(viz);
  using Array = visualization_msgs::msg::MarkerArray;
  Array::SharedPtr snapshot;
  auto sub = server->create_subscription<Array>(
    "planning_debug/markers", rclcpp::QoS(1).reliable().transient_local(),
    [&](Array::SharedPtr msg) {snapshot = msg;});
  auto has_marker = [&](const std::string & ns) {
      if (!snapshot) {return false;}
      for (const auto & m : snapshot->markers) {
        if (m.ns == ns) {return true;}
      }
      return false;
    };
  auto flush = [&](const std::string & ns) {
      snapshot.reset();
      viz->endSession();
      for (int i = 0; i < 100 && !has_marker(ns); ++i) {
        rclcpp::spin_some(server->get_node_base_interface());
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      EXPECT_TRUE(has_marker(ns));
    };
  viz->beginSession();
  viz->setSegmentContext(0, 2, start, goal);
  auto line = fast->compute(start, goal, via);
  ASSERT_EQ(line.reason, FastPlanReason::StraightOk);
  ASSERT_FALSE(line.path.poses.empty());
  EXPECT_DOUBLE_EQ(line.path.poses.back().pose.position.x, goal.pose.position.x);
  flush("intrusion_feasible");
  EXPECT_TRUE(has_marker("intrusion_hit"));
  viz->beginSession();
  viz->setSegmentContext(0, 1, start, goal);
  EXPECT_EQ(fast->compute(start, goal, terminal).reason, FastPlanReason::NeedAstar);
  flush("intrusion_rejected");
  EXPECT_FALSE(has_marker("intrusion_feasible"));
  viz->deactivate();
  fast->setDebugViz(nullptr);
  viz->cleanup();
  ASSERT_TRUE(server->set_parameter(
      rclcpp::Parameter("corridor_lateral_extension", 0.20)).successful);
  EXPECT_EQ(fast->compute(start, goal, via).reason, FastPlanReason::NeedAstar);
  ASSERT_TRUE(server->set_parameter(
      rclcpp::Parameter("corridor_lateral_extension", 0.30)).successful);
  map->setCost(60, 21, 254);
  EXPECT_EQ(fast->compute(start, goal, via).reason, FastPlanReason::StraightOk);
  EXPECT_FALSE(server->set_parameters_atomically({
      rclcpp::Parameter("corridor_window_extension", 0.20),
      rclcpp::Parameter("corridor_lateral_extension", -1.0)}).successful);
  EXPECT_EQ(fast->compute(start, goal, via).reason, FastPlanReason::StraightOk);
  ASSERT_TRUE(server->set_parameter(
      rclcpp::Parameter("corridor_window_extension", 0.20)).successful);
  EXPECT_EQ(fast->compute(start, goal, via).reason, FastPlanReason::NeedAstar);
  fast->cleanup();
  map_ros->cleanup();
}
