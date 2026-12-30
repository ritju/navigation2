// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <zlib.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <string>
#include <thread>
#include <vector>
#include "nav2_smac_planner/footprint_sweep.hpp"
#include "nav2_smac_planner/smac_planner_hybrid.hpp"

namespace
{
using namespace nav2_smac_planner;  // NOLINT
using Pose = geometry_msgs::msg::PoseStamped;
using Markers = visualization_msgs::msg::MarkerArray;
using namespace std::chrono_literals;  // NOLINT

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

class Replay : public SmacPlannerHybrid
{
public:
  const AdaptiveSearch & search() const {return _collision_checker.adaptive;}
  const StartAttempts & first() {return _collision_checker.startAttempts();}
};

void configureReplay(rclcpp_lifecycle::LifecycleNode & node, bool enabled)
{
  node.declare_parameter("p.enable_adaptive_motion_primitives", enabled);
  node.declare_parameter("p.hybrid_iteration_marker_limit", 2048);
  node.declare_parameter("p.minimum_turning_radius", 0.1);
  node.declare_parameter("p.angle_quantization_bins", 72);
  node.declare_parameter("p.cache_obstacle_heuristic", true);
  node.declare_parameter("p.tail_trim_length", 2.0);
  node.declare_parameter("p.smoother.max_iterations", 1000);
  node.declare_parameter("p.smoother.w_smooth", 0.3);
  node.declare_parameter("p.smoother.w_data", 0.2);
  node.declare_parameter("p.smoother.tolerance", 1.e-10);
  node.declare_parameter("p.smoother.do_refinement", true);
  node.declare_parameter("p.lookup_table_size", 20.0);
  node.declare_parameter("p.cost_penalty", 3.5);
  node.declare_parameter("p.reverse_penalty", 1.5);
  node.declare_parameter("p.change_penalty", 0.0);
  node.declare_parameter("p.non_straight_penalty", 1.2);
  node.declare_parameter("p.retrospective_penalty", 0.025);
  node.declare_parameter("p.analytic_expansion_ratio", 3.5);
  node.declare_parameter("p.analytic_expansion_max_length", 5.0);
  node.declare_parameter("p.tolerance", 0.5);
  node.declare_parameter("p.max_planning_time", 7.);
  node.declare_parameter("p.max_iterations", 5000000);
  node.declare_parameter("p.allow_unknown", true);
  node.declare_parameter("p.smooth_path", true);
  node.declare_parameter("p.enable_endpoint_sweep", true);
  node.declare_parameter("p.sweep_angle_threshold", 0.26);
  node.declare_parameter("p.sweep_angle_step", 0.05);
}

// Replay the captured global costmap, including inflation and keepouts. No map
// updates, transforms or robot commands are needed.
TEST(AdaptiveReplay, Waypoints24To25)
{
  if (!std::filesystem::exists(ADAPTIVE_FIXTURE)) {
    GTEST_SKIP() << "Local replay snapshot missing: " << ADAPTIVE_FIXTURE;
  }
  rclcpp::init(0, nullptr);
  struct Shutdown {~Shutdown() {rclcpp::shutdown();}} shutdown;
  auto map = std::make_shared<nav2_costmap_2d::Costmap2DROS>("global_costmap");
  map->set_parameters({
      rclcpp::Parameter("plugins", std::vector<std::string>()),
      rclcpp::Parameter("robot_base_frame", "map"),
      rclcpp::Parameter("footprint_padding", 0.01),
      rclcpp::Parameter("footprint", "[[1.15,0.65],[1.15,-0.65],[-0.68,-0.65],[-0.68,0.65]]")});
  map->on_configure(rclcpp_lifecycle::State());
  auto * grid = map->getCostmap();
  constexpr int width = 6178, height = 5388;
  grid->resizeMap(width, height, 0.10000000149011612, -324.28, -416.28);
  auto file = gzopen(ADAPTIVE_FIXTURE, "rb");
  ASSERT_NE(file, nullptr);
  const auto bytes = gzread(file, grid->getCharMap(), width * height);
  ASSERT_EQ(gzclose(file), Z_OK);
  ASSERT_EQ(bytes, width * height);
  const double yaw = std::atan2(0.918677, -7.947077);
  const auto goal = pose(-139.584385, -183.983015, yaw);
  const auto start = pose(-131.637308, -184.901692, yaw);
  auto listener = std::make_shared<rclcpp::Node>("iteration_observer");
  for (bool enabled : {false, true}) {
    rclcpp::NodeOptions options;
    if (const char * params = std::getenv("ADAPTIVE_REPLAY_PARAMS")) {
      options.arguments({"--ros-args", "--params-file", params, "-p",
        std::string("p.enable_adaptive_motion_primitives:=") + (enabled ? "true" : "false")});
    }
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("adaptive_replay", options);
    configureReplay(*node, enabled);
    Replay plugin;
    plugin.configure(node, "p", nullptr, map);
    plugin.activate();
    ASSERT_EQ(node->get_parameter("p.enable_adaptive_motion_primitives").as_bool(), enabled);
    std::printf("PROFILE %d lookup=%.1f change=%.2f threshold=%.8f step=%.8f\n", enabled,
      node->get_parameter("p.lookup_table_size").as_double(),
      node->get_parameter("p.change_penalty").as_double(),
      node->get_parameter("p.sweep_angle_threshold").as_double(),
      node->get_parameter("p.sweep_angle_step").as_double());
    for (int shift : {0, 2}) {
      const auto from = pose(
        start.pose.position.x - shift * std::cos(yaw),
        start.pose.position.y - shift * std::sin(yaw), yaw);
      for (int run = 0; run < 6; ++run) {
        const auto t = std::chrono::steady_clock::now();
        const auto path = plugin.createPlan(from, goal);
        const double ms =
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count();
        const auto & s = plugin.search().stats;
        const bool clear = sweep::checkEndpoints(
          *grid, map->getRobotFootprint(), false, from, path, true, 1, 1.5, true).clear();
        std::printf("BENCH %d %d %d %.5f %zu %zu %zu %zu %zu %zu %zu %zu %zu %d\n",
          enabled, shift, run, ms, s.expanded, s.triggered, s.attempts[0], s.attempts[1],
          s.samples, s.improved, s.used, path.poses.size(), s.valid[0], clear);
        EXPECT_TRUE(plugin.search().trace.empty());
        if (!enabled && !shift) {
          EXPECT_TRUE(path.poses.empty());
          EXPECT_EQ(s.expanded, 9u);
        } else {
          EXPECT_TRUE(clear);
          if (!path.poses.empty()) {
            const auto & p = path.poses.back().pose.position;
            EXPECT_LT(std::hypot(p.x - goal.pose.position.x, p.y - goal.pose.position.y), 0.5);
          }
        }
        if (enabled && !shift) {EXPECT_GT(s.used, 0u);}
      }
    }
    Markers::SharedPtr msg;
    auto subscription = listener->create_subscription<Markers>(
      "planning_debug/hybrid_iterations", 1, [&](Markers::SharedPtr m) {msg = m;});
    for (int i = 0; i < 100 && !subscription->get_publisher_count(); ++i) {
      std::this_thread::sleep_for(10ms);
    }
    nav_msgs::msg::Path path;
    for (int i = 0; i < 5; ++i) {
      const auto t = std::chrono::steady_clock::now();
      path = plugin.createPlan(start, goal);
      const auto ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t).count();
      std::printf("SUBSCRIBED %d %d %.5f %zu\n", enabled, i, ms, plugin.search().trace.size());
    }
    for (int i = 0; i < 100 && !msg; ++i) {
      rclcpp::spin_some(listener);
      std::this_thread::sleep_for(10ms);
    }
    EXPECT_STREQ(plugin.first()[0].reason, "ok");
    EXPECT_STREQ(plugin.first()[1].reason, "footprint");
    EXPECT_STREQ(plugin.first()[2].reason, "sweep");
    const auto & trace = plugin.search().trace;
    EXPECT_FALSE(trace.empty());
    EXPECT_LE(trace.size(), 2048u);
    EXPECT_TRUE(msg);
    if (msg && msg->markers.size() == 6) {
      EXPECT_EQ(msg->markers[0].points.size(), trace.size());
      EXPECT_EQ(msg->markers[0].colors.size(), trace.size());
      EXPECT_EQ(msg->markers[4].points.size(), path.poses.size());
      EXPECT_EQ(!msg->markers[1].points.empty(), enabled);
      EXPECT_EQ(msg->markers[0].header.frame_id, "map");
      std::printf("MARKER %d %s\n", enabled, msg->markers[5].text.c_str());
    } else {
      ADD_FAILURE() << "Missing iteration markers";
    }
    for (const auto & v : trace) {
      std::printf("TRACE %d %zu %.6f %.6f %.1f %u %u\n",
        enabled, v.iteration, v.x, v.y, v.heading, v.attempts, v.valid);
    }
    for (const auto & p : path.poses) {
      std::printf("PATH %d %.8f %.8f %.8f\n", enabled, p.pose.position.x, p.pose.position.y,
        tf2::getYaw(p.pose.orientation));
    }
    std::fflush(stdout);
    plugin.deactivate();
    plugin.cleanup();
  }
  map->on_cleanup(rclcpp_lifecycle::State());
}

// Full plugin simulation: walls begin well beyond the start window. A corridor
// shifts laterally by one metre along the middle four metres.
TEST(AdaptiveReplay, OffsetCorridorAndOpenSpace)
{
  rclcpp::init(0, nullptr);
  struct Shutdown {~Shutdown() {rclcpp::shutdown();}} shutdown;
  auto map = std::make_shared<nav2_costmap_2d::Costmap2DROS>("global_costmap");
  map->set_parameters({
      rclcpp::Parameter("plugins", std::vector<std::string>()),
      rclcpp::Parameter("robot_base_frame", "map"),
      rclcpp::Parameter("footprint_padding", 0.01),
      rclcpp::Parameter("footprint", "[[1.15,0.65],[1.15,-0.65],[-0.68,-0.65],[-0.68,0.65]]")});
  map->on_configure(rclcpp_lifecycle::State());
  auto * grid = map->getCostmap();
  const auto from = pose(2.05, 3.05, 0);
  const auto to = pose(16.05, 4.05, 0);
  for (bool enabled : {false, true}) {
    grid->resizeMap(190, 80, 0.1, 0, 0);
    std::fill_n(grid->getCharMap(), 190 * 80, 0);
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("corridor_replay");
    node->declare_parameter("p.minimum_turning_radius", .1);
    node->declare_parameter("p.analytic_expansion_max_length", 2.0);
    node->declare_parameter("p.lookup_table_size", 3.1);
    node->declare_parameter("p.cache_obstacle_heuristic", false);
    node->declare_parameter("p.enable_adaptive_motion_primitives", enabled);
    node->declare_parameter("p.smooth_path", false);
    node->declare_parameter("p.max_iterations", 150000);
    node->declare_parameter("p.max_planning_time", 3.);
    Replay plugin;
    plugin.configure(node, "p", nullptr, map);
    plugin.activate();
    for (int i = 0; i < 11; ++i) {
      const auto t = std::chrono::steady_clock::now();
      const auto path = plugin.createPlan(from, pose(16.05, 3.05, 0));
      const auto ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count();
      EXPECT_FALSE(path.poses.empty());
      EXPECT_EQ(plugin.search().stats.triggered, 0u);
      EXPECT_EQ(plugin.search().stats.samples, 0u);
      std::printf("OPEN %d %d %.5f %zu\n", enabled, i, ms, plugin.search().stats.expanded);
    }
    for (int x = 55; x < 133; ++x) {
      const int center = 30 + std::clamp((x - 67) / 4, 0, 10);
      for (int y = 0; y < 80; ++y) {
        if (std::abs(y - center) > 10) {grid->setCost(x, y, 254);}
      }
    }
    const auto path = plugin.createPlan(from, to);
    const auto & s = plugin.search().stats;
    const auto result = sweep::checkEndpoints(
      *grid, map->getRobotFootprint(), false, from, path, true, 1., 1.5, true);
    std::printf("CORRIDOR %d %zu %zu %zu %zu %d hit=%d,%d\n", enabled, s.expanded,
      s.triggered, s.used, path.poses.size(), result.clear(), result.mx, result.my);
    if (enabled) {
      EXPECT_GT(s.used, 0u);
      EXPECT_TRUE(result.clear());
      for (const auto & p : path.poses) {
        std::printf("OFFSET %.8f %.8f %.8f\n", p.pose.position.x, p.pose.position.y,
          tf2::getYaw(p.pose.orientation));
      }
    } else {
      EXPECT_TRUE(path.poses.empty());
    }
    std::fflush(stdout);
    plugin.deactivate();
    plugin.cleanup();
  }
  map->on_cleanup(rclcpp_lifecycle::State());
}
}  // namespace
