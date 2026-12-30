// Copyright 2026
// Licensed under the Apache License, Version 2.0
#include <gtest/gtest.h>
#include <zlib.h>

#include <cmath>
#include <filesystem>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "nav2_smac_planner/smac_planner_hybrid.hpp"
#include "nav2_smac_planner/continuous_grid.hpp"
#include "nav2_smac_planner/footprint_sweep.hpp"

namespace
{
using namespace nav2_smac_planner;  // NOLINT
using Grid = nav2_costmap_2d::Costmap2D;
using Pose = geometry_msgs::msg::PoseStamped;

Pose pose(double x, double y, double yaw = 0)
{
  Pose p;
  p.header.frame_id = "map";
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation.z = std::sin(yaw / 2);
  p.pose.orientation.w = std::cos(yaw / 2);
  return p;
}

nav2_costmap_2d::Footprint rectangle(double front, double back, double half_width)
{
  return {pose(front, half_width).pose.position, pose(front, -half_width).pose.position,
    pose(-back, -half_width).pose.position, pose(-back, half_width).pose.position};
}

TEST(Endpoint, SubcellAndBounds)
{
  Grid grid(100, 100, 0.05, -1.0, -2.0, 0);
  GridCollisionChecker cc(&grid, 72, nullptr);
  cc.setFootprint(rectangle(0.5, 0.25, 0.1), false, 1.0);
  grid.setCost(61, 50, 254);
  EXPECT_FALSE(cc.inCollision(50, 50, 0, false));
  EXPECT_TRUE(cc.inCollision(50.75, 50, 0, false));
  EXPECT_NEAR(getWorldCoords(50.75, 50, &grid).position.x, 1.5625, 1e-9);
  grid.setCost(61, 50, 253);
  EXPECT_FALSE(cc.inCollision(50.75, 50, 0, false));
  grid.setCost(51, 50, 253);
  EXPECT_TRUE(cc.inCollision(50.75, 50, 0, false));
  EXPECT_TRUE(cc.inCollision(99.75, 50, 0, true));
  EXPECT_TRUE(cc.inCollision(50, 100, 0, true));
  EXPECT_TRUE(cc.inCollision(50, 50, 72, false));
  cc.setFootprint({}, true, 1.0);
  EXPECT_TRUE(cc.inCollision(50.75, 50, 0, false));
}

TEST(Endpoint, ThresholdAndWindow)
{
  Grid grid(200, 200, 0.05, 0, 0, 0);
  GridCollisionChecker cc(&grid, 72, nullptr);
  cc.setFootprint({}, true, 1.0);
  EndpointSweepOptions options;
  const auto start = pose(1.025, 1.025).pose.position;
  const auto goal = pose(9.025, 1.025).pose.position;
  auto check = [&](double x, double angle) {
      cc.beginSweep(options, start, goal);
      return cc.validTurn(x, 20, angle, 2, false, false,
        [=](double) {return MotionSample{x, 20, 0};});
    };
  grid.setCost(20, 20, 254);
  grid.setCost(180, 20, 254);
  grid.setCost(100, 20, 254);
  EXPECT_TRUE(check(20, options.threshold));
  EXPECT_FALSE(check(20, 0.4));
  EXPECT_FALSE(check(180, -0.4));
  EXPECT_TRUE(check(100, 0.4));
  EXPECT_EQ(cc.sweepStats().samples, 0u);
  EXPECT_TRUE(check(21, M_PI / 4));
  EXPECT_EQ(cc.sweepStats().samples, 14u);
  options.enabled = false;
  EXPECT_TRUE(check(20, M_PI / 4));
  options.step = 0;
  EXPECT_THROW(check(20, M_PI / 4), std::invalid_argument);
}

TEST(Endpoint, RotatingBodyAndArcWindows)
{
  Grid grid(200, 100, 0.05, 0, 0, 0);
  const auto fp = rectangle(1.0, 0.2, 0.1);
  const auto s = pose(2.025, 2.025);
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  auto check = [&]() {return sweep::checkEndpoints(grid, fp, false, s, path, false, 1.0, 1.5);};
  path.poses = {s, pose(2.025, 2.025, M_PI_2)};
  grid.setCost(53, 53, 254);
  auto hit = check();
  EXPECT_EQ(hit.cost, 254);
  EXPECT_EQ(hit.index, 1u);
  EXPECT_EQ(hit.distance, 0.0);
  EXPECT_NEAR(hit.yaw_to, M_PI_2, 1e-6);
  grid.setCost(53, 53, 0);
  path.poses.clear();
  for (int i = 0; i <= 60; ++i) {path.poses.push_back(pose(2.025 + i * 0.1, 2.025));}
  grid.setCost(100, 40, 254);
  EXPECT_TRUE(check().clear());
  grid.setCost(160, 41, 254);
  EXPECT_FALSE(check().clear());
  grid.setCost(160, 41, 0);
  grid.setCost(40, 41, 254);
  EXPECT_FALSE(check().clear());
}

TEST(Endpoint, PrimitiveAndAnalyticRejectOnlyTheBlockedTurn)
{
  Grid grid(200, 200, 0.05, 0, 0, 0);
  GridCollisionChecker cc(&grid, 72, nullptr);
  cc.setFootprint(rectangle(1.0, 0.25, 0.1), false, 1.0);
  unsigned int w = 200, h = 200, bins = 72;
  SearchInfo info{};
  info.minimum_turning_radius = 2;
  info.analytic_expansion_max_length = 100;
  NodeHybrid::initMotionModel(MotionModel::DUBIN, w, h, bins, info);
  NodeHybrid start(0), goal(1);
  start.pose = {100, 100, 0};
  const auto turn = NodeHybrid::motion_table.getProjections(&start).at(1);
  goal.pose = {turn._x, turn._y, turn._theta};
  // 22.5 degrees along the left arc, near the tip. Both endpoints are clear.
  grid.setCost(119, 108, 254);
  ASSERT_TRUE(start.isNodeValid(false, &cc));
  ASSERT_TRUE(goal.isNodeValid(false, &cc));
  std::map<unsigned int, NodeHybrid> graph;
  AnalyticExpansion<NodeHybrid>::NodeGetter getter =
    [&](const unsigned int & id, NodeHybrid * & n) {
      n = &graph.try_emplace(id, id).first->second;
      return true;
    };
  AnalyticExpansion<NodeHybrid> expansion(MotionModel::DUBIN, info, false, bins);
  expansion.setCollisionChecker(&cc);
  auto endpoints = pose(5.025, 5.025).pose.position;
  cc.beginSweep(EndpointSweepOptions(), endpoints, endpoints);
  NodeHybrid::NodeVector neighbors;
  start.getNeighbors(getter, &cc, false, neighbors);
  EXPECT_EQ(neighbors.size(), 2u);
  EXPECT_EQ(cc.sweepStats().rejected, 1u);
  EXPECT_TRUE(expansion.getAnalyticPath(&start, &goal, getter).empty());
  EXPECT_EQ(cc.sweepStats().analytic_rejected, 1u);
  grid.setCost(119, 108, 0);
  EXPECT_FALSE(expansion.getAnalyticPath(&start, &goal, getter).empty());
}

TEST(Endpoint, ReversingAcrossBinZero)
{
  Grid grid(200, 200, 0.05, 0, 0, 0);
  GridCollisionChecker cc(&grid, 72, nullptr);
  cc.setFootprint(rectangle(0.25, 1.0, 0.1), false, 1.0);
  unsigned int w = 200, h = 200, bins = 72;
  SearchInfo info{};
  info.minimum_turning_radius = 2;
  NodeHybrid::initMotionModel(MotionModel::REEDS_SHEPP, w, h, bins, info);
  NodeHybrid start(0);
  start.pose = {100, 100, 0};
  grid.setCost(81, 108, 254);
  std::map<unsigned int, NodeHybrid> graph;
  AnalyticExpansion<NodeHybrid>::NodeGetter getter =
    [&](const unsigned int & id, NodeHybrid * & n) {
      n = &graph.try_emplace(id, id).first->second;
      return true;
    };
  cc.beginSweep(EndpointSweepOptions(), pose(0, 0).pose.position, pose(5.025, 5.025).pose.position);
  NodeHybrid::NodeVector neighbors;
  start.getNeighbors(getter, &cc, false, neighbors);
  EXPECT_EQ(neighbors.size(), 5u);
  EXPECT_EQ(cc.sweepStats().rejected, 1u);
  for (auto * node : neighbors) {EXPECT_NE(node->getMotionPrimitiveIndex(), 4u);}
}

// Reproduce the recorded 5 cm simulation grid, without ROS topics or sensor updates.
TEST(Endpoint, PluginFallsBackToVerifiedRawPath)
{
  if (!std::filesystem::exists(ENDPOINT_FIXTURE)) {
    GTEST_SKIP() << "Local replay snapshot missing: " << ENDPOINT_FIXTURE;
  }
  rclcpp::init(0, nullptr);
  struct Shutdown {~Shutdown() {rclcpp::shutdown();}} shutdown;
  auto map = std::make_shared<nav2_costmap_2d::Costmap2DROS>("global_costmap");
  map->set_parameters({
      rclcpp::Parameter("plugins", std::vector<std::string>()),
      rclcpp::Parameter("robot_base_frame", "map"),
      rclcpp::Parameter("footprint_padding", 0.0),
      rclcpp::Parameter("footprint", "[[1.16,0.72],[1.16,-0.72],[-0.69,-0.72],[-0.69,0.72]]")});
  map->on_configure(rclcpp_lifecycle::State());
  auto grid = map->getCostmap();
  grid->resizeMap(1245, 757, 0.05000000074505806, -13.8, -24.6);
  auto file = gzopen(ENDPOINT_FIXTURE, "rb");
  ASSERT_NE(file, nullptr);
  const auto count = gzread(file, grid->getCharMap(), 1245 * 757);
  gzclose(file);
  ASSERT_EQ(count, 1245 * 757);
  // This search node used to pass only because its continuous XY was truncated.
  GridCollisionChecker cc(grid, 72, nullptr);
  const auto footprint = map->getRobotFootprint();
  cc.setFootprint(footprint, false, 1.0);
  EXPECT_FALSE(cc.inCollision(385, 486, 62, true));
  EXPECT_TRUE(cc.inCollision(385.88269043, 486.15975952, 62, true));
  const Pose start = pose(5.393190436, -0.20999763, -0.00270444);
  const Pose goal = pose(18.1139164, -0.22479749, -0.00499998);
  auto plan = [&](bool smooth, bool enabled) {
      auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("hybrid_replay");
      node->declare_parameter("p.minimum_turning_radius", 0.1);
      node->declare_parameter("p.tolerance", 0.5);
      node->declare_parameter("p.cost_penalty", 3.5);
      node->declare_parameter("p.reverse_penalty", 1.0);
      node->declare_parameter("p.change_penalty", 0.2);
      node->declare_parameter("p.non_straight_penalty", 1.2);
      node->declare_parameter("p.retrospective_penalty", 0.025);
      node->declare_parameter("p.analytic_expansion_ratio", 3.5);
      node->declare_parameter("p.analytic_expansion_max_length", 5.0);
      node->declare_parameter("p.lookup_table_size", 10.0);
      node->declare_parameter("p.max_planning_time", 15.0);
      node->declare_parameter("p.allow_unknown", true);
      node->declare_parameter("p.smooth_path", smooth);
      node->declare_parameter("p.enable_endpoint_sweep", enabled);
      SmacPlannerHybrid plugin;
      plugin.configure(node, "p", nullptr, map);
      plugin.activate();
      auto path = plugin.createPlan(start, goal);
      plugin.deactivate();
      plugin.cleanup();
      return path;
    };
  const auto raw = plan(false, true);
  const auto selected = plan(true, true);
  const auto blocked = plan(true, false);
  const auto fp = map->getRobotFootprint();
  const bool radius = map->getUseRadius();
  auto check = [&](const nav_msgs::msg::Path & path) {
      return sweep::checkEndpoints(*grid, fp, radius, start, path, true, 1., 1.5);
    };
  EXPECT_TRUE(check(raw).clear());
  EXPECT_TRUE(check(selected).clear());
  EXPECT_TRUE(blocked.poses.empty());
  EXPECT_EQ(raw.poses.size(), selected.poses.size());
  for (size_t i = 0; i < std::min(raw.poses.size(), selected.poses.size()); ++i) {
    ASSERT_EQ(raw.poses[i].pose, selected.poses[i].pose) << i;
  }
  map->on_cleanup(rclcpp_lifecycle::State());
}
}  // namespace
