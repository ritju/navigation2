// Copyright 2026
// Licensed under the Apache License, Version 2.0

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "nav2_planner/planner_server.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace nav2_planner
{
namespace
{
using namespace std::chrono_literals;
using Path = nav_msgs::msg::Path;
using Grid = nav2_costmap_2d::Costmap2D;
using Footprint = nav2_costmap_2d::Footprint;
using Kind = GetPlanKind;

TerminalPose pose(double x, double y = 2.05, double yaw = 0)
{
  TerminalPose p;
  p.header.frame_id = "map";
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation.z = std::sin(yaw / 2);
  p.pose.orientation.w = std::cos(yaw / 2);
  return p;
}

Path path(std::initializer_list<TerminalPose> points)
{
  Path p;
  p.header.frame_id = "map";
  p.poses = points;
  return p;
}

Footprint rectangle()
{
  return {pose(-0.2, -0.2).pose.position, pose(0.6, -0.2).pose.position,
    pose(0.6, 0.2).pose.position, pose(-0.2, 0.2).pose.position};
}

class Geometry : public ::testing::Test
{
protected:
  Grid grid{100, 60, 0.1, 0, 0, 0};
  TerminalPose start = pose(1.05);
  Path line = path({pose(7.05)});
  Footprint fp = rectangle();

  TerminalCheck check(Kind kind = Kind::Straight, bool unknown = false)
  {
    return checkTerminalSegment(grid, fp, false, start, line, kind, unknown);
  }
};

TEST_F(Geometry, ThresholdAndEntireFilledBody)
{
  for (auto x : {8, 10, 33, 70, 76}) {
    for (auto y : {18, 19, 20, 21, 22}) {
      grid.setCost(x, y, 252);
      EXPECT_TRUE(check().clear());
      for (auto cost : {253, 254, 255}) {
        grid.setCost(x, y, cost);
        auto r = check();
        EXPECT_EQ(r.status, CheckStatus::Blocked);
        EXPECT_EQ(r.cost, cost);
        EXPECT_EQ(r.mx, x);
        EXPECT_EQ(r.my, y);
      }
      grid.setCost(x, y, 0);
    }
  }
}

TEST_F(Geometry, HybridCenterAndUnknown)
{
  grid.setCost(30, 22, 253);
  EXPECT_TRUE(check(Kind::Hybrid).clear());
  grid.setCost(30, 20, 253);
  EXPECT_FALSE(check(Kind::Hybrid).clear());
  grid.setCost(30, 20, 255);
  EXPECT_FALSE(check(Kind::Hybrid).clear());
  EXPECT_TRUE(check(Kind::Hybrid, true).clear());
  EXPECT_FALSE(check(Kind::Straight, true).clear());
  grid.setCost(30, 22, 254);
  EXPECT_EQ(check(Kind::Hybrid, true).cost, 254);
}

TEST_F(Geometry, ShortEntryAndDiagonalCorner)
{
  start = pose(1.05, 1.05);
  line = path({pose(1.15, 1.15)});
  grid.setCost(11, 10, 253);
  EXPECT_FALSE(check(Kind::Hybrid).clear());
  EXPECT_STREQ(check(Kind::Hybrid).part, "center");
}

TEST_F(Geometry, ReverseAsymmetricBody)
{
  start = pose(1.05, 2.05, M_PI);
  line = path({pose(7.05, 2.05, M_PI)});
  grid.setCost(75, 20, 253);
  EXPECT_TRUE(check().clear());
  grid.setCost(5, 20, 253);
  EXPECT_EQ(check().mx, 5);
}

TEST_F(Geometry, TurnBetweenFreeEndpoints)
{
  grid.setCost(74, 24, 253);
  EXPECT_TRUE(check().clear());
  auto q = pose(0, 0, M_PI_2).pose.orientation;
  const auto result = checkTerminalSegment(grid, fp, false, start, line, Kind::Straight, false, &q);
  EXPECT_STREQ(result.part, "goal_turn");
  EXPECT_EQ(result.cost, 253);
  start = pose(7.05, 2.05, M_PI_2);
  EXPECT_STREQ(check().part, "entry_turn");
}

TEST_F(Geometry, ShortestAngleAcrossPi)
{
  start = pose(3, 2, M_PI - 0.01);
  line = path({pose(3, 2, -M_PI + 0.01)});
  grid.setCost(30, 24, 254);
  EXPECT_TRUE(check(Kind::Hybrid).clear());
}

TEST_F(Geometry, CurveAvoidsChordObstacle)
{
  grid.setCost(40, 20, 254);
  EXPECT_FALSE(check(Kind::Hybrid).clear());
  line = path({pose(3, 3), pose(5, 3), pose(7.05)});
  EXPECT_TRUE(check(Kind::Hybrid).clear());
  grid.setCost(40, 31, 254);
  EXPECT_FALSE(check(Kind::Hybrid).clear());
}

TEST_F(Geometry, InvalidGeometryAndBounds)
{
  line = path({pose(9.7)});
  EXPECT_EQ(check().status, CheckStatus::Outside);
  line = path({pose(4)});
  line.poses.back().header.frame_id = "odom";
  EXPECT_EQ(check().status, CheckStatus::Invalid);
  line = path({pose(NAN)});
  EXPECT_EQ(check().status, CheckStatus::Invalid);
  line = path({pose(1.05)});
  EXPECT_TRUE(check().clear());
  fp.clear();
  EXPECT_EQ(check().status, CheckStatus::Invalid);
}

TEST_F(Geometry, OutputSpacingIndependent)
{
  const auto sparse = check();
  line.poses.clear();
  for (int k = 1; k <= 120; ++k) {
    line.poses.push_back(pose(1.05 + 0.05 * k));
  }
  EXPECT_EQ(check().checked, sparse.checked);
  grid.setCost(31, 20, 253);
  EXPECT_STREQ(check().part, "center");
  grid.setCost(31, 20, 0);
  line.poses[45].pose.position.y = 3.0;
  grid.setCost(33, 30, 253);
  EXPECT_FALSE(check().clear());
}

TEST_F(Geometry, RadiusAndDynamicFootprint)
{
  grid.setCost(40, 24, 253);
  EXPECT_TRUE(check().clear());
  EXPECT_FALSE(checkTerminalSegment(grid, fp, true, start, line, Kind::Straight, false).clear());
  fp[2].y = 0.55;
  EXPECT_FALSE(check().clear());
}

TEST_F(Geometry, SupercoverAgainstIndependentCellIntersection)
{
  // Liang-Barsky intersection against every closed cell, including corner contacts.
  for (const auto & end : {pose(3.15, 4.15), pose(2.05, 1.05), pose(1.05, 3.9)}) {
    line = path({end});
    for (int x = 8; x <= 32; ++x) {
      for (int y = 9; y <= 42; ++y) {
        double lo = 0, hi = 1;
        auto clip = [&](double a, double b, int cell) {
            if (b == a) {return a >= cell * 0.1 && a <= (cell + 1) * 0.1;}
            auto u = (cell * 0.1 - a) / (b - a);
            auto v = ((cell + 1) * 0.1 - a) / (b - a);
            lo = std::max(lo, std::min(u, v));
            hi = std::min(hi, std::max(u, v));
            return lo <= hi + 1e-10;
          };
        bool intersects = clip(1.05, end.pose.position.x, x) && clip(2.05, end.pose.position.y, y);
        grid.setCost(x, y, 253);
        ASSERT_EQ(!check(Kind::Hybrid).clear(), intersects) << x << " " << y;
        grid.setCost(x, y, 0);
      }
    }
  }
}

class Tail : public Geometry
{
protected:
  SegmentPlan plan;
  int attempts{0};
  std::vector<size_t> checked;
  Path replacement;

  void SetUp() override
  {
    plan.append({0, start, pose(3), Kind::Straight, path({pose(2), pose(3)})});
    plan.append({2, pose(3), pose(5), Kind::Straight, path({pose(4), pose(5)})});
    plan.append({3, pose(5), pose(7), Kind::Straight, path({pose(7)})});
  }

  bool finish()
  {
    return plan.finalize(
      [&](const PlannedSegment & s) {
        checked.push_back(s.index);
        return checkTerminalSegment(grid, fp, false, s.start, s.path, s.kind, false);
      },
      [&](const PlannedSegment &) {++attempts; return replacement;},
      []() {return false;});
  }
};

TEST_F(Tail, CrossBoundaryTruncation)
{
  plan.popPose();
  plan.popPose();
  EXPECT_EQ(plan.last().index, 2u);
  EXPECT_TRUE(plan.last().truncated);
  EXPECT_EQ(plan.size(), 3u);
  grid.setCost(49, 20, 253);
  EXPECT_TRUE(finish());
  EXPECT_EQ(attempts, 0);
  EXPECT_DOUBLE_EQ(plan.takePath().poses.back().pose.position.x, 4.0);
}

TEST_F(Tail, DiscontinuousStart)
{
  EXPECT_THROW(
    plan.append({5, pose(8), pose(9), Kind::Straight, path({pose(9)})}),
    std::invalid_argument);
  EXPECT_EQ(plan.size(), 5u);
}

TEST_F(Tail, RepairedTailOnly)
{
  grid.setCost(65, 22, 253);
  replacement = path({pose(6), pose(7)});
  ASSERT_TRUE(finish());
  EXPECT_EQ(checked, (std::vector<size_t>{3, 3}));
  EXPECT_EQ(plan.last().kind, Kind::Hybrid);
  EXPECT_EQ(plan.size(), 6u);
  EXPECT_EQ(attempts, 1);
}

TEST_F(Tail, BadReplacementThenTwoRollbacks)
{
  grid.setCost(65, 20, 254);
  grid.setCost(41, 22, 253);
  replacement = path({pose(7)});
  ASSERT_TRUE(finish());
  EXPECT_EQ(checked, (std::vector<size_t>{3, 3, 2, 0}));
  EXPECT_EQ(attempts, 1);
  EXPECT_EQ(plan.last().index, 0u);
  EXPECT_EQ(plan.takePath().poses.size(), 2u);
}

TEST_F(Tail, AllBlocked)
{
  for (int x : {20, 40, 60}) {
    grid.setCost(x, 20, 253);
  }
  EXPECT_FALSE(finish());
  EXPECT_TRUE(plan.empty());
  EXPECT_EQ(attempts, 1);
}

TEST_F(Tail, CancellationAfterRepair)
{
  EXPECT_FALSE(
    plan.finalize(
      [](const PlannedSegment &) {TerminalCheck c; c.status = CheckStatus::Blocked; return c;},
      [&](const PlannedSegment &) {++attempts; return path({pose(7)});},
      [&]() {return attempts > 0;}));
  EXPECT_EQ(plan.last().kind, Kind::Straight);
  EXPECT_EQ(plan.size(), 5u);
}

TEST_F(Tail, InvalidInputDoesNotDropGoals)
{
  fp.clear();
  EXPECT_FALSE(finish());
  EXPECT_EQ(attempts, 0);
  EXPECT_EQ(plan.size(), 5u);
}

// Use the real server, pluginlib Hybrid and a deterministic in-memory grid.
// Activate the action servers directly so no sensor or map-update thread changes the input.
class TestServer : public PlannerServer
{
public:
  using PlannerServer::makeBaseFastOptions;
  using PlannerServer::finalizePlan;
  void initialize()
  {
    set_parameter(rclcpp::Parameter("GridBased.plugin", "nav2_smac_planner/SmacPlannerHybrid"));
    costmap_ros_->set_parameters(
        {
          rclcpp::Parameter("plugins", std::vector<std::string>()),
          rclcpp::Parameter("robot_base_frame", "map"),
          rclcpp::Parameter("width", 12), rclcpp::Parameter("height", 6),
          rclcpp::Parameter("origin_x", -1.0), rclcpp::Parameter("origin_y", -1.0),
          rclcpp::Parameter("footprint_padding", 0.0),
          rclcpp::Parameter("footprint", "[[-0.2,-0.2],[0.6,-0.2],[0.6,0.2],[-0.2,0.2]]")});
    configure();
    if (!debug_viz_) {throw std::runtime_error("server failed to configure");}
    plan_publisher_->on_activate();
    debug_viz_->activate();
    action_server_pose_->activate();
    action_server_poses_->activate();
  }
  void stop()
  {
    action_server_pose_->deactivate();
    action_server_poses_->deactivate();
    debug_viz_->deactivate();
    plan_publisher_->on_deactivate();
    cleanup();
  }
  Grid & grid() {return *costmap_;}
  FastPlanResult fast(const TerminalPose & start, const TerminalPose & goal, bool terminal = true)
  {
    auto opt = makeBaseFastOptions(start, goal, true, true, terminal);
    return fast_path_planner_->compute(start, goal, opt);
  }
};

class Server : public ::testing::Test
{
protected:
  static inline std::shared_ptr<TestServer> server;
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
    server = std::make_shared<TestServer>();
    server->initialize();
  }
  static void TearDownTestSuite()
  {
    server->stop();
    server.reset();
    rclcpp::shutdown();
  }
  void SetUp() override
  {
    auto & m = server->grid();
    m.resetMap(0, 0, m.getSizeInCellsX(), m.getSizeInCellsY());
  }
  TerminalPose s = pose(1.05), g = pose(7.05);
};

TEST_F(Server, StrictOnlyAtTerminal)
{
  auto & grid = server->grid();
  grid.setCost(50, 32, 253);
  auto mid = server->fast(s, g, false);
  EXPECT_EQ(mid.reason, FastPlanReason::StraightOk);
  auto terminal = server->fast(s, g);
  EXPECT_EQ(terminal.reason, FastPlanReason::NeedAstar);
  EXPECT_TRUE(terminal.path.poses.empty());
  EXPECT_EQ(terminal.snapped_goal, g);
  grid.setCost(50, 32, 254);
  EXPECT_EQ(server->fast(s, g).reason, FastPlanReason::NeedAstar);
}

TEST_F(Server, Snap254ButNever253)
{
  auto & grid = server->grid();
  grid.setCost(80, 30, 253);
  auto result = server->fast(s, g);
  EXPECT_EQ(result.reason, FastPlanReason::NeedAstar);
  EXPECT_EQ(result.snapped_goal, g);
  grid.setCost(80, 30, 254);
  result = server->fast(s, g);
  EXPECT_NE(result.snapped_goal.pose.position, g.pose.position);
  for (int x = 70; x < 90; ++x) {
    for (int y = 20; y < 40; ++y) {
      grid.setCost(x, y, 254);
    }
  }
  EXPECT_EQ(server->fast(s, g).reason, FastPlanReason::GoalUnreachable);
}

TEST_F(Server, HybridWindowsDoNotRelaxStraightChecks)
{
  Path candidate;
  candidate.header.frame_id = "map";
  for (int i = 0; i <= 60; ++i) {candidate.poses.push_back(pose(1.05 + 0.1 * i));}
  auto & grid = server->grid();
  grid.setCost(50, 30, 254);  // x=4.05, outside both Hybrid windows
  SegmentPlan plan;
  plan.append({0, s, g, Kind::Hybrid, candidate});
  ASSERT_TRUE(server->finalizePlan(plan, 1, "", []() {return false;}));
  EXPECT_EQ(plan.last().path, candidate);
  EXPECT_NE(server->fast(s, g).reason, FastPlanReason::StraightOk);
}

TEST_F(Server, RealHybridFallbackAndMetadata)
{
  auto opts = server->makeBaseFastOptions(s, g, true, true, true);
  GetPlanMeta meta;
  auto clear = server->getPlan(s, g, "", opts, &meta);
  ASSERT_FALSE(clear.poses.empty());
  EXPECT_EQ(meta.kind, Kind::Straight);
  server->grid().setCost(50, 32, 253);
  auto detour = server->getPlan(s, g, "", opts, &meta);
  EXPECT_EQ(meta.kind, Kind::Hybrid);
  EXPECT_EQ(meta.planning_goal, g);
  ASSERT_FALSE(detour.poses.empty());
  SegmentPlan plan;
  plan.append({0, s, meta.planning_goal, meta.kind, detour});
  EXPECT_TRUE(server->finalizePlan(plan, 1, "", []() {return false;}));
  EXPECT_THROW(server->getPlan(s, g, "unknown", opts, &meta), std::invalid_argument);
}

TEST_F(Server, ReverseAndZeroLength)
{
  s = pose(1.05, 2.05, M_PI);
  g = pose(7.05, 2.05, M_PI);
  auto opt = server->makeBaseFastOptions(s, g, true, true, true);
  opt.allow_reverse = true;
  GetPlanMeta meta;
  auto reverse = server->getPlan(s, g, "GridBased", opt, &meta);
  ASSERT_EQ(meta.kind, Kind::Straight);
  ASSERT_FALSE(reverse.poses.empty());
  EXPECT_NEAR(std::abs(tf2::getYaw(reverse.poses.back().pose.orientation)), M_PI, 1e-6);
  EXPECT_EQ(server->fast(s, pose(1.05)).reason, FastPlanReason::NeedAstar);
  EXPECT_EQ(server->fast(s, s).reason, FastPlanReason::StraightOk);
}

TEST_F(Server, SweepEvidence)
{
  auto & m = server->grid();
  std::ofstream csv;
  if (const auto file = std::getenv("TERMINAL_TRACE")) {
    csv.open(file);
    ASSERT_TRUE(csv.good());
    csv << "row,x,y,res,cost,sx,sy,gx,gy,decision,points,part,hitx,hity,checked\n";
  }
  const auto clear = server->fast(s, g);
  ASSERT_EQ(clear.reason, FastPlanReason::StraightOk);
  for (int y = 42; y >= 18; --y) {
    m.setCost(50, y, 253);
    const auto result = server->fast(s, g);
    const auto evidence = checkTerminalSegment(
      m, rectangle(), false, s, clear.path, Kind::Straight, false);
    const bool pass = result.reason == FastPlanReason::StraightOk;
    EXPECT_EQ(pass, y < 28 || y > 32) << y;
    EXPECT_EQ(pass, evidence.clear());
    EXPECT_EQ(result.snapped_goal, g);
    double wx, wy;
    m.mapToWorld(50, y, wx, wy);
    if (csv.is_open()) {
      csv << y << "," << wx << "," << wy << "," << m.getResolution() << ","
          << static_cast<int>(m.getCost(50, y)) << "," << s.pose.position.x << ","
          << s.pose.position.y << "," << g.pose.position.x << "," << g.pose.position.y
          << "," << (pass ? "StraightOk" : "NeedAstar") << "," << result.path.poses.size()
          << "," << evidence.part << "," << evidence.hit.x << "," << evidence.hit.y
          << "," << evidence.checked << "\n";
    }
    m.setCost(50, y, 0);
  }
}

TEST_F(Server, SingleActionTerminalFallback)
{
  using Action = nav2_msgs::action::ComputePathToPose;
  using Markers = visualization_msgs::msg::MarkerArray;
  auto node = std::make_shared<rclcpp::Node>("terminal_pose_client");
  auto client = rclcpp_action::create_client<Action>(node, "compute_path_to_pose");
  bool rejected = false;
  auto sub = node->create_subscription<Markers>(
    "planning_debug/markers", rclcpp::QoS(1).transient_local().reliable(),
    [&](Markers::SharedPtr msg) {
      for (const auto & marker : msg->markers) {
        if (marker.ns == "terminal/straight_rejected/label" &&
        marker.text.find("body 253") != std::string::npos)
        {
          rejected = true;
        }
      }
    });
  ASSERT_TRUE(client->wait_for_action_server(5s));
  server->grid().setCost(85, 30, 253);  // front overhang beyond the centerline endpoint
  Action::Goal goal;
  goal.start = s;
  goal.use_start = true;
  goal.goal = g;
  auto sent = client->async_send_goal(goal);
  ASSERT_EQ(
    rclcpp::spin_until_future_complete(node, sent, 5s),
    rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_NE(sent.get(), nullptr);
  auto result = client->async_get_result(sent.get());
  ASSERT_EQ(
    rclcpp::spin_until_future_complete(node, result, 15s),
    rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  ASSERT_FALSE(result.get().result->path.poses.empty());
  for (int i = 0; i < 100 && !rejected; ++i) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_TRUE(rejected);
}

TEST_F(Server, ThroughActionAndRviz)
{
  using Action = nav2_msgs::action::ComputePathThroughPoses;
  using Markers = visualization_msgs::msg::MarkerArray;
  auto client_node = std::make_shared<rclcpp::Node>("terminal_test_client");
  auto client = rclcpp_action::create_client<Action>(client_node, "compute_path_through_poses");
  bool hit = false, repaired = false;
  auto sub = client_node->create_subscription<Markers>(
    "planning_debug/markers", rclcpp::QoS(1).transient_local().reliable(),
    [&](Markers::SharedPtr msg) {
      for (const auto & marker : msg->markers) {
        if (marker.ns == "terminal/final/hit" && marker.id == 0) {
          hit = true;
          EXPECT_NEAR(marker.pose.position.x, 4.05, 1e-6);
          EXPECT_NEAR(marker.pose.position.y, 2.25, 1e-6);
        }
        if (marker.ns == "terminal/repair/heading" && marker.id == 0) {repaired = true;}
      }
    });
  ASSERT_TRUE(client->wait_for_action_server(5s));
  auto & grid = server->grid();
  grid.setCost(50, 32, 253);
  for (int x = 95; x < 120; ++x) {
    for (int y = 20; y <= 40; ++y) {
      grid.setCost(x, y, 254);
    }
  }
  Action::Goal goal;
  goal.start = s;
  goal.use_start = true;
  goal.goals = {g, pose(9.5), pose(10.0)};
  goal.planner_id = "GridBased";
  auto sent = client->async_send_goal(goal);
  ASSERT_EQ(
    rclcpp::spin_until_future_complete(client_node, sent, 5s),
    rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_NE(sent.get(), nullptr);
  auto result = client->async_get_result(sent.get());
  ASSERT_EQ(
    rclcpp::spin_until_future_complete(client_node, result, 15s),
    rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  const auto & planned = result.get().result->path;
  ASSERT_FALSE(planned.poses.empty());
  EXPECT_NEAR(planned.poses.back().pose.position.x, 7.05, 0.15);
  for (int i = 0; i < 100 && !(hit && repaired); ++i) {
    rclcpp::spin_some(client_node);
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_TRUE(hit);
  EXPECT_TRUE(repaired);
  if (const auto file = std::getenv("TERMINAL_PATH_TRACE")) {
    std::ofstream csv(file);
    ASSERT_TRUE(csv.good());
    csv << "x,y,yaw\n";
    for (auto & p : planned.poses) {
      csv << p.pose.position.x << "," << p.pose.position.y << ","
          << tf2::getYaw(p.pose.orientation) << "\n";
    }
  }
}
}  // namespace
}  // namespace nav2_planner
