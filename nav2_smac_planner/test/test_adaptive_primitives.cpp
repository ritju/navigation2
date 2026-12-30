// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <cmath>
#include <map>
#include <vector>
#include "nav2_smac_planner/continuous_grid.hpp"
#include "nav2_smac_planner/footprint_sweep.hpp"
#include "nav2_smac_planner/node_hybrid.hpp"

namespace
{
using namespace nav2_smac_planner;  // NOLINT
using Grid = nav2_costmap_2d::Costmap2D;
using S = PrimitiveStatus;

TEST(Adaptive, OnlyActualCollisionsCount)
{
  for (int a = 0; a < static_cast<int>(S::Count); ++a) {
    for (int b = 0; b < static_cast<int>(S::Count); ++b) {
      for (int c = 0; c < static_cast<int>(S::Count); ++c) {
        S group[] = {static_cast<S>(a), static_cast<S>(b), static_cast<S>(c)};
        int physical = 0;
        for (auto s : group) {
          if (s == S::Center || s == S::Sweep || s == S::Footprint) {++physical;}
        }
        EXPECT_EQ(shouldSupplement(group), physical >= 2);
      }
    }
  }
}

TEST(Adaptive, AngleValidationAndFiltering)
{
  AdaptiveOptions opt;
  opt.enabled = true;
  AdaptiveSearch search;
  for (const std::vector<double> & list : std::vector<std::vector<double>>{
      {}, {0}, {-1}, {NAN}, {180}, {10, 10}, {10, 15}, {15, 10, 5}})
  {
    opt.angles = list;
    EXPECT_THROW(search.configure(opt, 72, 18, 1.414, 1), std::invalid_argument);
  }
  opt.angles = {15, 14};
  search.configure(opt, 72, 18, 1.414, 1);
  EXPECT_EQ(search.levels, 1u);
  search.configure(opt, 72, 3, 1.414, 1);
  EXPECT_EQ(search.levels, 0u);
  opt.angles = {15, 10};
  search.configure(opt, 72, 3, 1.414, 1);
  EXPECT_EQ(search.levels, 1u);
  EXPECT_EQ(search.arcs[0].bins, 2);
  opt.enabled = false;
  search.configure(opt, 72, 18, 1.414, 1);
  EXPECT_EQ(search.levels, 0u);
}

class Expansion : public ::testing::Test
{
protected:
  Grid grid{200, 200, 0.1, 0, 0, 0};
  GridCollisionChecker cc{&grid, 72, nullptr};
  NodeHybrid current{0};
  NodeHybrid::NodeVector nodes;
  std::map<unsigned int, NodeHybrid> graph;

  void prepare(MotionModel model = MotionModel::DUBIN, double resolution = .1)
  {
    grid.resizeMap(200, 200, resolution, 0, 0);
    std::fill_n(grid.getCharMap(), 40000, 0);
    cc.setFootprint({}, true, 1);
    unsigned int w = 200, h = 200, bins = 72;
    SearchInfo info{};
    info.minimum_turning_radius = .1 / resolution;
    info.change_penalty = .3;
    info.reverse_penalty = 2;
    info.non_straight_penalty = 1.2;
    NodeHybrid::initMotionModel(model, w, h, bins, info);
    current.pose = {100, 100, 0};
    current.setAccumulatedCost(0);
    const auto & table = NodeHybrid::motion_table;
    AdaptiveOptions options;
    options.enabled = true;
    cc.adaptive.configure(
      options, bins, table.projections[1]._theta, table.projections[0]._x, info.minimum_turning_radius);
    geometry_msgs::msg::Point from, to;
    from.x = 2;
    to.x = 18;
    from.y = to.y = 10;
    cc.beginSweep({}, from, to);
  }

  void expand()
  {
    std::function<bool(const unsigned int &, NodeHybrid * &)> getter =
      [&](const unsigned int & id, NodeHybrid * & n) {
        n = &graph.try_emplace(id, id).first->second;
        return true;
      };
    nodes.clear();
    cc.adaptive.reset(16);
    current.getNeighbors(getter, &cc, false, nodes);
  }
};

TEST_F(Expansion, ConstantChordContinuousRadiusAndHeadingWrap)
{
  for (double res : {0.05, 0.075, 0.1}) {
    prepare(MotionModel::REEDS_SHEPP, res);
    const auto & table = NodeHybrid::motion_table;
    ASSERT_EQ(cc.adaptive.levels, 2u);
    for (const auto & arc : cc.adaptive.arcs) {
      const double angle = arc.bins * table.bin_size;
      EXPECT_NEAR(arc.radius * std::sin(angle), arc.dx, 1e-5);
      EXPECT_NEAR(arc.radius * (1 - std::cos(angle)), arc.dy, 1e-5);
      EXPECT_NEAR(std::hypot(arc.dx, arc.dy), table.projections[0]._x, 1e-5);
      EXPECT_GE(std::abs(arc.radius) * res, .1);
    }
  }
  current.pose.theta = 71;
  grid.setCost(101, 99, 254);
  grid.setCost(101, 101, 254);
  expand();
  ASSERT_EQ(cc.adaptive.stats.triggered, 1u);
  ASSERT_EQ(nodes.size(), 6u);
  EXPECT_EQ(nodes[4]->pose.theta, 2);
  EXPECT_EQ(nodes[5]->pose.theta, 68);
  EXPECT_EQ(cc.adaptive.trace[0].attempts, 3);
}

TEST_F(Expansion, NoExtraForOneObstacleVisitedOrUnknown)
{
  prepare();
  expand();
  ASSERT_EQ(nodes.size(), 3u);
  EXPECT_EQ(cc.adaptive.stats.attempts[0], 0u);
  grid.setCost(101, 101, 253);
  grid.setCost(101, 99, 255);
  expand();
  EXPECT_EQ(cc.adaptive.stats.triggered, 0u);
  EXPECT_EQ(cc.adaptive.stats.outcomes[static_cast<size_t>(S::Unknown)], 1u);
  graph.at(NodeHybrid::getIndex(101, 99, 54)).visited();
  grid.setCost(101, 99, 254);
  expand();
  EXPECT_EQ(cc.adaptive.stats.triggered, 0u);
  EXPECT_EQ(cc.adaptive.stats.outcomes[static_cast<size_t>(S::Visited)], 1u);
}

TEST_F(Expansion, MiddleOfCorridorAndOneSidedRetry)
{
  prepare();
  // At x=10 m, both ends of this 16 m segment are 8 m away. Only the
  // 15 degree left candidate rounds into the upper obstacle. 10 degrees clears it.
  current.pose.y = 100.34f;
  grid.setCost(101, 101, 254);
  grid.setCost(101, 99, 254);
  expand();
  const auto & s = cc.adaptive.stats;
  EXPECT_EQ(s.triggered, 1u);
  EXPECT_EQ(s.attempts[0], 2u);
  EXPECT_EQ(s.attempts[1], 1u);
  EXPECT_EQ(s.valid[0], 1u);
  EXPECT_EQ(s.valid[1], 1u);
  ASSERT_EQ(nodes.size(), 3u);
  EXPECT_EQ(nodes[0]->getMotionPrimitiveIndex(), 0u);
  EXPECT_EQ(nodes[1]->getMotionPrimitiveIndex(), 7u);
  EXPECT_EQ(nodes[2]->getMotionPrimitiveIndex(), 10u);
  EXPECT_GT(s.samples, 0u);
}

TEST_F(Expansion, IndependentReverseAndSteeringCosts)
{
  prepare(MotionModel::REEDS_SHEPP);
  grid.setCost(99, 101, 254);
  grid.setCost(99, 99, 254);
  expand();
  ASSERT_EQ(nodes.size(), 6u);
  ASSERT_EQ(cc.adaptive.trace[0].attempts, 12);
  EXPECT_LT(nodes[4]->pose.x, current.pose.x);
  EXPECT_GT(nodes[4]->pose.y, current.pose.y);
  EXPECT_EQ(nodes[4]->pose.theta, 69);
  current.setMotionPrimitiveIndex(1);
  auto * n = nodes[4];
  const float chord = NodeHybrid::travel_distance_cost;
  EXPECT_NEAR(current.getTraversalCost(n), 3 * chord, 1e-5);
  n->setMotionPrimitiveIndex(6);
  EXPECT_NEAR(current.getTraversalCost(n), 1.2 * chord, 1e-5);
  n->setMotionPrimitiveIndex(10);
  EXPECT_NEAR(current.getTraversalCost(n), 1.2 * chord, 1e-5);
}

TEST_F(Expansion, RejectedGDoesNotOverwriteEarlierPose)
{
  prepare();
  expand();
  auto * n = nodes.front();
  n->pose.x = 101.2f;
  n->getCost() = 30;
  n->setMotionPrimitiveIndex(7);
  n->setAccumulatedCost(0.01f);
  expand();
  EXPECT_EQ(nodes.size(), 2u);
  EXPECT_FLOAT_EQ(n->pose.x, 101.2f);
  EXPECT_EQ(n->getCost(), 30);
  EXPECT_EQ(n->getMotionPrimitiveIndex(), 7u);
}

TEST_F(Expansion, ExtraSweepAlwaysChecksInteriorWithoutChangingEndpointCost)
{
  prepare();
  EndpointSweepOptions opt;
  opt.enabled = false;
  geometry_msgs::msg::Point origin;
  cc.beginSweep(opt, origin, origin);
  grid.setCost(100, 100, 254);
  grid.setCost(101, 100, 23);
  ASSERT_EQ(cc.checkPose(101.4, 100.18, 3, false), S::Valid);
  auto sample = [](double t) {
      return MotionSample{99.4 + 2 * t, 100, .17 * t};
    };
  EXPECT_EQ(cc.checkTurn(99.4, 100, .17, 2, false, false, false, sample), S::Valid);
  EXPECT_EQ(cc.checkTurn(99.4, 100, .17, 2, false, false, true, sample), S::Sweep);
  EXPECT_EQ(cc.getCost(), 23);
  grid.setCost(100, 100, 255);
  EXPECT_EQ(cc.checkTurn(99.4, 100, .17, 2, false, false, true, sample), S::Unknown);
  EXPECT_EQ(cc.checkTurn(99.4, 100, .17, 2, true, false, true, sample), S::Valid);
}

TEST_F(Expansion, WholeOutputRejectsMiddleHitAndTracksPrefix)
{
  prepare();
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  for (int x = 1; x < 19; ++x) {
    geometry_msgs::msg::PoseStamped p;
    p.header = path.header;
    p.pose.orientation.w = 1;
    p.pose.position.x = x;
    p.pose.position.y = 10.05;
    path.poses.push_back(p);
  }
  nav2_costmap_2d::Footprint footprint(4);
  for (size_t i = 0; i < 4; ++i) {
    footprint[i].x = (i < 2) ? 0.1 : -0.1;
    footprint[i].y = (i == 0 || i == 3) ? 0.1 : -0.1;
  }
  grid.setCost(105, 100, 254);
  EXPECT_TRUE(sweep::checkEndpoints(grid, footprint, true, path.poses[0], path, false, 1, 1.5).clear());
  EXPECT_FALSE(sweep::checkEndpoints(
      grid, footprint, true, path.poses[0], path, false, 1, 1.5, true).clear());
  NodeHybrid middle(1), goal(2);
  middle.parent = &current;
  middle.setMotionPrimitiveIndex(6);
  goal.parent = &middle;
  NodeHybrid::CoordinateVector out;
  EXPECT_TRUE(goal.backtracePath(out, &cc.adaptive.stats));
  EXPECT_EQ(cc.adaptive.stats.used, 1u);
}

TEST_F(Expansion, OffDiagonalPolygonUsesActualEdgeCells)
{
  prepare();
  nav2_costmap_2d::Footprint body(4);
  for (size_t i = 0; i < 4; ++i) {
    body[i].x = i < 2 ? .4 : -.3;
    body[i].y = i == 0 || i == 3 ? .2 : -.2;
  }
  cc.setFootprint(body, false, 1);
  auto sample = [](double) {return MotionSample{152, 38, 0};};
  grid.setCost(156, 38, 254);
  EXPECT_EQ(cc.checkTurn(152, 38, .17, 1.4, false, false, true, sample), S::Sweep);
  grid.setCost(156, 38, 253);
  EXPECT_EQ(cc.checkTurn(152, 38, .17, 1.4, false, false, true, sample), S::Valid);
  grid.setCost(156, 38, 255);
  EXPECT_EQ(cc.checkTurn(152, 38, .17, 1.4, false, false, true, sample), S::Unknown);
  EXPECT_EQ(cc.checkTurn(152, 38, .17, 1.4, true, false, true, sample), S::Valid);
}

TEST(Adaptive, MarkerSamplingBoundAndReset)
{
  AdaptiveSearch search;
  search.reset(0);
  EXPECT_EQ(search.record(0, 0, 0), nullptr);
  search.reset(17);
  for (int i = 0; i < 100000; ++i) {search.record(i, 0, 0);}
  ASSERT_LE(search.trace.size(), 17u);
  ASSERT_FALSE(search.trace.empty());
  EXPECT_EQ(search.trace.front().iteration, 1u);
  EXPECT_EQ(search.stats.expanded, 100000u);
  search.reset(0);
  EXPECT_EQ(search.stats.expanded, 0u);
  EXPECT_TRUE(search.trace.empty());
}
}  // namespace
