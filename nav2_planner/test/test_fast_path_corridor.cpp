// Copyright 2026
// Licensed under the Apache License, Version 2.0

#include <cmath>
#include <iostream>
#include <memory>
#include <string>

#include "gtest/gtest.h"
#include "nav2_planner/fast_path_planner.hpp"

namespace nav2_planner
{

class FastPathTest : public ::testing::Test
{
protected:
  using Hit = FastPathPlanner::CorridorHit;
  using Pose = geometry_msgs::msg::PoseStamped;
  using Marker = visualization_msgs::msg::Marker;
  nav2_costmap_2d::Costmap2D map{120, 120, 0.1, 0, 0, 0};
  FastPathPlanner planner;
  Pose start, goal;
  std::shared_ptr<PlanningDebugViz> viz = std::make_shared<PlanningDebugViz>();

  void SetUp() override
  {
    start.pose.position.x = 1.05;
    start.pose.position.y = 3.05;
    start.pose.orientation.w = 1;
    goal = start;
    goal.pose.position.x = 9.05;
    planner.costmap_ = &map;
    planner.footprint_y_min_ = -0.72;
    planner.footprint_y_max_ = 0.72;
    planner.footprint_back_x_ = -0.69;
    planner.footprint_front_x_ = 1.16;
    planner.setCorridorIntrusionTol(0.30);
    planner.setDebugViz(viz);
    viz->clock_ = std::make_shared<rclcpp::Clock>();
  }

  void cell(int x, int dy, unsigned char cost = 254)
  {
    map.setCost(x, 30 + dy, cost);
  }

  Hit scan(bool allow = true, bool strict = false)
  {
    return planner.checkCorridor(start, goal, strict, allow);
  }

  visualization_msgs::msg::MarkerArray markers(const Hit & hit, double yaw = 0.0)
  {
    return viz->intrusionMarkers(start, yaw, planner.halfWidth(), hit.samples);
  }

  bool rotate(Hit & hit, bool allow)
  {
    auto adjusted = goal;
    planner.setLineRotateGoalShiftTol(1.0);
    return planner.tryRotateGoal(start, goal, adjusted, hit, false, allow);
  }

  void shortenBody() {planner.footprint_front_x_ = 0.51;}
};

TEST_F(FastPathTest, StraightAndOuterOnlyStayFree)
{
  EXPECT_FALSE(scan().blocked);
  cell(40, -9);
  cell(41, 8);
  cell(50, 0, 253);
  cell(51, 0, 255);
  auto hit = scan();
  EXPECT_FALSE(hit.blocked);
  EXPECT_EQ(hit.n_exempt, 0);
  EXPECT_TRUE(hit.samples.empty());
}

TEST_F(FastPathTest, ShallowAndStrict)
{
  cell(40, 5);
  const auto hit = scan();
  ASSERT_FALSE(hit.blocked);
  ASSERT_EQ(hit.samples.size(), 1u);
  EXPECT_NEAR(hit.samples.front().depth, 0.24, 1e-6);
  EXPECT_NEAR(hit.samples.front().shift_min, -0.3, 1e-6);
  EXPECT_NEAR(hit.samples.front().shift_max, -0.24, 1e-6);
  EXPECT_TRUE(scan(false).blocked);
  EXPECT_TRUE(scan(true, true).blocked);
  EXPECT_TRUE(scan(false, true).blocked);
  planner.setCorridorIntrusionTol(0.0);
  EXPECT_TRUE(scan().blocked);
}

TEST_F(FastPathTest, ScanDistanceDoesNotMoveInnerSamples)
{
  cell(40, 5);
  planner.setCorridorLateralExtension(0.21);
  auto hit = scan();
  EXPECT_TRUE(hit.blocked);
  EXPECT_NEAR(hit.intrusion, 0.24, 1e-6);
  planner.setCorridorLateralExtension(0.24);
  EXPECT_FALSE(scan().blocked);
  planner.setCorridorLateralExtension(0.45);
  EXPECT_FALSE(scan().blocked);
  cell(40, -10);
  EXPECT_TRUE(scan().blocked);
}

TEST_F(FastPathTest, HardBlocksAndDeepRotationCandidate)
{
  cell(40, 4);
  auto deep = scan();
  ASSERT_TRUE(deep.blocked);
  EXPECT_TRUE(deep.clearance_ok);
  EXPECT_EQ(deep.samples.front().rejection, "DEPTH");
  cell(50, 0);
  EXPECT_EQ(scan().samples.at(0).rejection, "CENTER");
  cell(40, -5);
  EXPECT_TRUE(scan().both_sides);
  cell(40, 4, 0);
  EXPECT_EQ(scan().samples.at(0).rejection, "CENTER");
}

TEST_F(FastPathTest, DelayedOppositeConstraintsInBothOrders)
{
  cell(40, 5);
  cell(43, -5);
  auto hit = scan();
  EXPECT_TRUE(hit.blocked);
  EXPECT_FALSE(hit.clearance_ok);
  EXPECT_EQ(hit.samples.at(0).rejection, "WINDOW");
  cell(43, -5, 0);
  cell(43, -9);
  EXPECT_TRUE(scan().blocked);
  cell(43, -9, 0);
  cell(37, -9);
  EXPECT_TRUE(scan().blocked);
  cell(37, -9, 0);
  cell(43, 5);
  EXPECT_EQ(scan().n_exempt, 2);
  EXPECT_FALSE(scan().blocked);
}

TEST_F(FastPathTest, RotationRechecksExemptionPolicy)
{
  cell(60, 5);
  cell(80, -10);
  auto strict = scan(false);
  ASSERT_TRUE(strict.blocked);
  ASSERT_TRUE(strict.clearance_ok);
  auto permissive = strict;
  EXPECT_FALSE(rotate(strict, false));
  EXPECT_TRUE(rotate(permissive, true));
  EXPECT_GT(permissive.n_exempt, 0);
}

TEST_F(FastPathTest, LaterObstacleNarrowsReportedShift)
{
  cell(40, -6);
  cell(46, 10);
  const auto hit = scan();
  ASSERT_FALSE(hit.blocked);
  ASSERT_EQ(hit.samples.size(), 1u);
  const auto & sample = hit.samples.front();
  EXPECT_NEAR(sample.shift_min, 0.10, 1e-6);
  EXPECT_NEAR(sample.shift_max, 0.20, 1e-6);
  EXPECT_NEAR(sample.window_end, 3.6, 1e-6);
}

TEST_F(FastPathTest, LengthSweep)
{
  cell(40, 5);
  for (double extra : {0.0, 0.2}) {
    planner.setCorridorWindowExtension(extra);
    for (int gap = 1; gap <= 30; ++gap) {
      cell(40 + gap, -9);
      auto hit = scan();
      ASSERT_EQ(hit.samples.size(), 1u);
      const auto & sample = hit.samples.front();
      std::cout << "WINDOW_DATA," << extra << "," << gap * 0.1 << "," << hit.blocked
                << "," << sample.depth << "," << sample.shift_min << "," << sample.shift_max
                << std::endl;
      EXPECT_EQ(hit.blocked, gap * 0.1 <= 1.85 + 2 * extra);
      cell(40 + gap, -9, 0);
    }
  }
  planner.setCorridorWindowExtension(0.0);
  cell(55, -9);
  EXPECT_TRUE(scan().blocked);
  shortenBody();
  EXPECT_FALSE(scan().blocked);
}

TEST_F(FastPathTest, FrontOverhangAndSegmentEnd)
{
  cell(97, 5);
  EXPECT_FALSE(scan().blocked);
  EXPECT_TRUE(scan(false, true).blocked);
  cell(90, -9);
  cell(88, 5);
  EXPECT_TRUE(scan().blocked);
}

TEST_F(FastPathTest, DiagonalAndDebugOff)
{
  goal.pose.position.y += 8.0;
  // This cell fell between longitudinal samples with a full grid step.
  cell(37, 33);
  const auto deep = scan();
  ASSERT_TRUE(deep.blocked);
  EXPECT_NEAR(deep.intrusion, 0.34, 1e-6);
  cell(37, 33, 0);
  cell(37, 34);
  const auto hit = scan();
  ASSERT_GT(hit.n_exempt, 0);
  EXPECT_FALSE(hit.blocked);
  viz->setEnabled(false);
  const auto quiet = scan();
  EXPECT_EQ(quiet.n_exempt, hit.n_exempt);
  EXPECT_TRUE(quiet.samples.empty());
  EXPECT_FALSE(quiet.blocked);
  cell(45, 38);
  EXPECT_TRUE(scan().blocked);
}

TEST_F(FastPathTest, AcceptedAndRejectedMarkers)
{
  cell(40, 5);
  auto hit = scan();
  ASSERT_EQ(hit.samples.size(), 1u);
  auto out = markers(hit);
  ASSERT_EQ(out.markers.size(), 5u);
  EXPECT_EQ(out.markers[0].ns, "intrusion_hit");
  EXPECT_EQ(out.markers[0].type, Marker::SPHERE_LIST);
  EXPECT_NEAR(out.markers[0].points.at(0).x, 4.05, 1e-6);
  EXPECT_NEAR(out.markers[0].points.at(0).y, 3.53, 1e-6);
  EXPECT_NEAR(out.markers[1].points.at(0).y, 3.77, 1e-6);
  EXPECT_EQ(out.markers[2].ns, "intrusion_feasible");
  EXPECT_NEAR(out.markers[2].points.at(0).y, 2.75, 1e-6);
  EXPECT_NEAR(out.markers[2].points.at(1).y, 2.81, 1e-6);
  EXPECT_EQ(out.markers[3].ns, "intrusion_window");
  EXPECT_NE(out.markers.back().text.find("EXEMPT"), std::string::npos);
  cell(43, -9);
  auto rejected = scan();
  ASSERT_EQ(rejected.samples.size(), 1u);
  out = markers(rejected);
  EXPECT_EQ(out.markers[0].ns, "intrusion_rejected");
  EXPECT_NE(out.markers.back().text.find("REJECT WINDOW"), std::string::npos);
  for (const auto & marker : out.markers) {
    EXPECT_NE(marker.ns, "intrusion_feasible");
  }
}

}  // namespace nav2_planner
