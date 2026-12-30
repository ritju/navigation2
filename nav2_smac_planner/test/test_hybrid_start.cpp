// Copyright 2026
// Licensed under the Apache License, Version 2.0
#include <gtest/gtest.h>
#include <zlib.h>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <limits>
#include <map>
#include <memory>
#include <vector>

#include "nav2_smac_planner/continuous_grid.hpp"
#include "nav2_smac_planner/footprint_sweep.hpp"
#include "nav2_smac_planner/smac_planner_hybrid.hpp"

namespace
{
using namespace nav2_smac_planner;  // NOLINT
using Grid = nav2_costmap_2d::Costmap2D;
using Pose = geometry_msgs::msg::PoseStamped;

Pose pose(double x, double y, double yaw)
{
  Pose p;
  p.header.frame_id = "map";
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation.z = std::sin(yaw / 2);
  p.pose.orientation.w = std::cos(yaw / 2);
  return p;
}

TEST(HybridStart, NearestHeadingAndWrap)
{
  EXPECT_EQ(nearestStartBin(3.1343229734860674, 72), 36u);
  EXPECT_EQ(nearestStartBin(-0.001, 72), 0u);
  EXPECT_EQ(nearestStartBin(2 * M_PI - 0.001, 72), 0u);
  EXPECT_EQ(nearestStartBin(-M_PI_2, 16), 12u);
  EXPECT_EQ(nearestStartBin(M_PI / 72, 72), 1u);
  EXPECT_THROW(nearestStartBin(0, 0), std::invalid_argument);
  EXPECT_THROW(nearestStartBin(std::numeric_limits<double>::infinity(), 72), std::invalid_argument);
}

TEST(HybridStart, CellEdgesAndFloatRounding)
{
  Grid grid(100, 70, 0.1, -1, -4, 0);
  unsigned int x, y;
  EXPECT_FALSE(gridCell(-0.5001, 3, &grid, x, y));
  EXPECT_FALSE(gridCell(99.5, 0, &grid, x, y));
  EXPECT_FALSE(gridCell(0, 69.5, &grid, x, y));
  EXPECT_FALSE(gridCell(NAN, 1, &grid, x, y));
  ASSERT_TRUE(gridCell(-0.5, 2.5, &grid, x, y));
  EXPECT_EQ(x, 0u);
  EXPECT_EQ(y, 3u);
  GridCollisionChecker cc(&grid, 72, nullptr);
  cc.setFootprint({}, true, 0);
  EXPECT_FALSE(cc.inCollision(-0.4, 2.5, 0, true));
  grid.setCost(0, 3, 253);
  EXPECT_TRUE(cc.inCollision(-0.4, 2.5, 0, true));
  const auto last = continuousStartAxis(9.0 - 1e-10, -1, grid.getResolution(), 99);
  ASSERT_TRUE(gridCell(last, 0, &grid, x, y));
  EXPECT_EQ(x, 99u);
}

TEST(HybridStart, PrimitiveAndAnalyticUseTheSameCellAsThePose)
{
  Grid grid(100, 100, 0.1, 0, 0, 0);
  GridCollisionChecker cc(&grid, 72, nullptr);
  cc.setFootprint({}, true, 0);
  unsigned int w = 100, h = 100, bins = 72;
  SearchInfo info{};
  info.minimum_turning_radius = 2;
  info.analytic_expansion_max_length = 100;
  NodeHybrid::initMotionModel(MotionModel::DUBIN, w, h, bins, info);
  NodeHybrid start(0), goal(1);
  start.pose = {10.25, 10.75, 0};
  goal.pose = {28.25, 10.75, 0};
  std::map<unsigned int, NodeHybrid> graph;
  AnalyticExpansion<NodeHybrid>::NodeGetter getter =
    [&](const unsigned int & id, NodeHybrid * & n) {
      n = &graph.try_emplace(id, id).first->second;
      return true;
    };
  NodeHybrid::NodeVector neighbors;
  start.getNeighbors(getter, &cc, false, neighbors);
  ASSERT_EQ(neighbors.size(), 3u);
  auto check = [&](NodeHybrid * node, const NodeHybrid::Coordinates & p) {
      const auto world = getWorldCoords(p.x, p.y, &grid);
      unsigned int x, y;
      ASSERT_TRUE(grid.worldToMap(world.position.x, world.position.y, x, y));
      EXPECT_EQ(node->getIndex(), NodeHybrid::getIndex(x, y, p.theta));
    };
  for (auto * n : neighbors) {check(n, n->pose);}
  AnalyticExpansion<NodeHybrid> expansion(MotionModel::DUBIN, info, false, bins);
  expansion.setCollisionChecker(&cc);
  const auto path = expansion.getAnalyticPath(&start, &goal, getter);
  ASSERT_GT(path.size(), 2u);
  for (const auto & n : path) {check(n.node, n.proposed_coords);}
  grid.setCost(12, 11, 253);
  neighbors.clear();
  start.getNeighbors(getter, &cc, false, neighbors);
  EXPECT_STREQ(cc.startAttempts()[0].reason, "center");
  EXPECT_EQ(cc.startAttempts()[0].center, 253);
  EXPECT_TRUE(expansion.getAnalyticPath(&start, &goal, getter).empty());
}

// The snapshot was taken at sim time 6588 s, after the request at 6521 s.
TEST(HybridStart, RecordedFirstExpansion)
{
  if (!std::filesystem::exists(START_FIXTURE)) {
    GTEST_SKIP() << "Local replay snapshot missing: " << START_FIXTURE;
  }
  unsigned int w = 1245, h = 757, bins = 72;
  Grid grid(w, h, 0.05000000074505806, -13.8, -24.6, 0);
  auto file = gzopen(START_FIXTURE, "rb");
  ASSERT_NE(file, nullptr);
  const auto count = gzread(file, grid.getCharMap(), w * h);
  gzclose(file);
  ASSERT_EQ(count, static_cast<int>(w * h));
  GridCollisionChecker cc(&grid, bins, nullptr);
  cc.setFootprint({
      pose(1.16, 0.72, 0).pose.position, pose(1.16, -0.72, 0).pose.position,
      pose(-0.69, -0.72, 0).pose.position, pose(-0.69, 0.72, 0).pose.position}, false, 1.0);
  SearchInfo info{};
  info.minimum_turning_radius = 0.1 / grid.getResolution();
  NodeHybrid::initMotionModel(MotionModel::DUBIN, w, h, bins, info);
  const auto s = pose(7.491885294747536, -0.14374686878706178, 3.1343229734860674);
  const auto & p = s.pose.position;
  unsigned int mx, my;
  ASSERT_TRUE(grid.worldToMap(p.x, p.y, mx, my));
  auto expand = [&](float x, float y, unsigned int bin) {
      cc.beginSweep({}, p, pose(17.061195, -2.349909, 0).pose.position);
      NodeHybrid start(NodeHybrid::getIndex(mx, my, bin));
      start.pose = {x, y, static_cast<float>(bin)};
      EXPECT_TRUE(start.isNodeValid(true, &cc));
      std::map<unsigned int, NodeHybrid> graph;
      AnalyticExpansion<NodeHybrid>::NodeGetter getter =
        [&](const unsigned int & id, NodeHybrid * & n) {
          n = &graph.try_emplace(id, id).first->second;
          return true;
        };
      NodeHybrid::NodeVector neighbors;
      start.getNeighbors(getter, &cc, true, neighbors);
      const auto projected = NodeHybrid::motion_table.getProjections(&start);
      for (size_t i = 0; i < projected.size(); ++i) {
        const auto & a = cc.startAttempts()[i];
        const auto q = getWorldCoords(projected[i]._x, projected[i]._y, &grid).position;
        std::printf("FIRST bin=%u primitive=%zu x=%.8f y=%.8f center=%d body=%d reason=%s\n",
          bin, i, q.x, q.y, a.center, a.footprint, a.reason);
      }
      return neighbors.size();
    };
  EXPECT_EQ(expand(mx, my, 35), 0u);
  EXPECT_STREQ(cc.startAttempts()[0].reason, "footprint");
  EXPECT_EQ(cc.startAttempts()[0].footprint, 254);
  EXPECT_EQ(expand(
      continuousStartAxis(p.x, grid.getOriginX(), grid.getResolution(), mx),
      continuousStartAxis(p.y, grid.getOriginY(), grid.getResolution(), my),
      nearestStartBin(tf2::getYaw(s.pose.orientation), bins)), 1u);
  EXPECT_STREQ(cc.startAttempts()[0].reason, "ok");
  EXPECT_EQ(cc.startAttempts()[0].footprint, 253);
}

TEST(HybridStart, PluginRetainsXYAndChecksEntryOnOriginalMap)
{
  rclcpp::init(0, nullptr);
  struct Shutdown {~Shutdown() {rclcpp::shutdown();}} shutdown;
  auto map = std::make_shared<nav2_costmap_2d::Costmap2DROS>("global_costmap");
  map->set_parameters({
      rclcpp::Parameter("plugins", std::vector<std::string>()),
      rclcpp::Parameter("robot_base_frame", "map"),
      rclcpp::Parameter("footprint_padding", 0.0),
      rclcpp::Parameter("footprint", "[[0.6,0.4],[0.6,-0.4],[-0.3,-0.4],[-0.3,0.4]]")});
  map->on_configure(rclcpp_lifecycle::State());
  auto * grid = map->getCostmap();
  const auto start = pose(1.438, -0.166, -0.021);
  const auto goal = pose(5.025, -0.166, 0.0);
  for (auto res : {0.05, 0.1, 0.075, 0.025}) {
    const int factor = res == 0.025 ? 2 : 1;
    grid->resizeMap(320, 200, res, -1.17, -2.31);
    std::fill_n(grid->getCharMap(), 320 * 200, 0);
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("start_replay");
    node->declare_parameter("p.minimum_turning_radius", 0.1);
    node->declare_parameter("p.lookup_table_size", 1.1);
    node->declare_parameter("p.smooth_path", false);
    node->declare_parameter("p.enable_endpoint_sweep", false);
    node->declare_parameter("p.downsample_costmap", factor > 1);
    node->declare_parameter("p.downsampling_factor", factor);
    SmacPlannerHybrid plugin;
    plugin.configure(node, "p", nullptr, map);
    plugin.activate();
    const auto path = plugin.createPlan(start, goal);
    EXPECT_GE(path.poses.size(), 2u) << res;
    if (!path.poses.empty()) {
      const auto & first = path.poses.front().pose;
      const auto & request = start.pose.position;
      const double error = std::hypot(first.position.x - request.x, first.position.y - request.y);
      std::printf("PLUGIN res=%.4f factor=%d x=%.9f y=%.9f yaw=%.5f error_m=%.10f points=%zu\n",
        res, factor, first.position.x, first.position.y, tf2::getYaw(first.orientation),
        error, path.poses.size());
      EXPECT_LT(error, 1e-6);
      EXPECT_NEAR(tf2::getYaw(first.orientation), 0.0, 1e-6);
    }
    // Lethal cell inside the body, off the center and perimeter. The entry
    // sweep must still reject it when search-time turn sampling is off.
    unsigned int x, y;
    ASSERT_TRUE(grid->worldToMap(1.7, 0, x, y));
    grid->setCost(x, y, 254);
    EXPECT_TRUE(plugin.createPlan(start, goal).poses.empty());
    plugin.deactivate();
    plugin.cleanup();
  }
  map->on_cleanup(rclcpp_lifecycle::State());
}

TEST(HybridStart, RecordedPluginRequest)
{
  if (!std::filesystem::exists(START_FIXTURE)) {
    GTEST_SKIP() << "Local replay snapshot missing: " << START_FIXTURE;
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
  auto * grid = map->getCostmap();
  grid->resizeMap(1245, 757, 0.05000000074505806, -13.8, -24.6);
  auto file = gzopen(START_FIXTURE, "rb");
  ASSERT_NE(file, nullptr);
  const auto count = gzread(file, grid->getCharMap(), 1245 * 757);
  gzclose(file);
  ASSERT_EQ(count, 1245 * 757);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("recorded_start");
  node->declare_parameter("p.minimum_turning_radius", 0.1);
  node->declare_parameter("p.lookup_table_size", 10.0);
  node->declare_parameter("p.cost_penalty", 3.5);
  node->declare_parameter("p.reverse_penalty", 1.0);
  node->declare_parameter("p.change_penalty", 0.2);
  node->declare_parameter("p.non_straight_penalty", 1.2);
  node->declare_parameter("p.retrospective_penalty", 0.025);
  node->declare_parameter("p.analytic_expansion_ratio", 3.5);
  node->declare_parameter("p.analytic_expansion_max_length", 5.0);
  node->declare_parameter("p.tolerance", 0.5);
  node->declare_parameter("p.max_planning_time", 15.0);
  node->declare_parameter("p.allow_unknown", true);
  node->declare_parameter("p.smooth_path", true);
  SmacPlannerHybrid plugin;
  plugin.configure(node, "p", nullptr, map);
  plugin.activate();
  const auto start = pose(7.491885294747536, -0.14374686878706178, 3.1343229734860674);
  const auto goal = pose(17.061195373535156, -2.3499093055725098, -0.6004099845754504);
  const auto old = getWorldCoords(425, 489, grid).position;
  EXPECT_TRUE(plugin.createPlan(pose(old.x, old.y, 175 * M_PI / 180), goal).poses.empty());
  const auto path = plugin.createPlan(start, goal);
  EXPECT_GT(path.poses.size(), 1u);
  if (!path.poses.empty()) {
    const auto & first = path.poses.front().pose.position;
    const auto & last = path.poses.back().pose.position;
    EXPECT_NEAR(first.x, start.pose.position.x, 1e-6);
    EXPECT_NEAR(first.y, start.pose.position.y, 1e-6);
    EXPECT_LT(std::hypot(last.x - goal.pose.position.x, last.y - goal.pose.position.y), 0.5);
    EXPECT_TRUE(sweep::checkEndpoints(
        *grid, map->getRobotFootprint(), false, start, path, true, 1.0, 1.5).clear());
    for (const auto & p : path.poses) {
      std::printf("REPLAY %.7f %.7f %.7f\n", p.pose.position.x, p.pose.position.y,
        tf2::getYaw(p.pose.orientation));
    }
    std::fflush(stdout);
  }
  plugin.deactivate();
  plugin.cleanup();
  map->on_cleanup(rclcpp_lifecycle::State());
}
}  // namespace
