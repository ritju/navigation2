// Copyright (c) 2020, Samsung Research America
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
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_smac_planner/constants.hpp"
#include "nav2_smac_planner/adaptive_primitives.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#ifndef NAV2_SMAC_PLANNER__COLLISION_CHECKER_HPP_
#define NAV2_SMAC_PLANNER__COLLISION_CHECKER_HPP_

namespace nav2_smac_planner
{

struct EndpointSweepOptions
{
  bool enabled{true};
  double start_length{1.0}, goal_length{1.5};  // meters
  double threshold{M_PI / 12.0}, step{M_PI / 60.0};  // radians

  bool valid() const
  {
    return std::isfinite(start_length) && start_length > 0 &&
           std::isfinite(goal_length) && goal_length > 0 &&
           threshold >= 0 && threshold <= M_PI && step >= 1e-3 && step <= M_PI;
  }
};

// One entry per Dubins / Reeds-Shepp primitive, captured only for the root.
struct StartAttempt
{
  const char * reason{nullptr};
  int center{-1}, footprint{-1};
};
using StartAttempts = std::array<StartAttempt, 6>;

struct MotionSample {double x, y, yaw;};

struct SweepStats
{
  size_t primitives{0}, analytic{0}, samples{0}, rejected{0}, analytic_rejected{0};
};

/**
 * @class nav2_smac_planner::GridCollisionChecker
 * @brief A costmap grid collision checker
 */
class GridCollisionChecker
  : public nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *>
{
public:
  /**
   * @brief A constructor for nav2_smac_planner::GridCollisionChecker
   * for use when regular bin intervals are appropriate
   * @param costmap The costmap to collision check against
   * @param num_quantizations The number of quantizations to precompute footprint
   * @param node Node to extract clock and logger from
   * orientations for to speed up collision checking
   */
  GridCollisionChecker(
    nav2_costmap_2d::Costmap2D * costmap,
    unsigned int num_quantizations,
    rclcpp_lifecycle::LifecycleNode::SharedPtr node);

  /**
   * @brief A constructor for nav2_smac_planner::GridCollisionChecker
   * for use when irregular bin intervals are appropriate
   * @param costmap The costmap to collision check against
   * @param angles The vector of possible angle bins to precompute for
   * orientations for to speed up collision checking, in radians
   */
  // GridCollisionChecker(
  //   nav2_costmap_2d::Costmap2D * costmap,
  //   std::vector<float> & angles);

  /**
   * @brief Set the footprint to use with collision checker
   * @param footprint The footprint to collision check against
   * @param radius Whether or not the footprint is a circle and use radius collision checking
   */
  void setFootprint(
    const nav2_costmap_2d::Footprint & footprint,
    const bool & radius,
    const double & possible_inscribed_cost);

  /**
   * @brief Check if in collision with costmap and footprint at pose
   * @param x X coordinate of pose to check against
   * @param y Y coordinate of pose to check against
   * @param theta Angle bin number of pose to check against (NOT radians)
   * @param traverse_unknown Whether or not to traverse in unknown space
   * @return boolean if in collision or not.
   */
  bool inCollision(
    const float & x,
    const float & y,
    const float & theta,
    const bool & traverse_unknown);

  /**
   * @brief Check if in collision with costmap and footprint at pose
   * @param i Index to search collision status of
   * @param traverse_unknown Whether or not to traverse in unknown space
   * @return boolean if in collision or not.
   */
  bool inCollision(
    const unsigned int & i,
    const bool & traverse_unknown);

  AdaptiveSearch adaptive;
  PrimitiveStatus checkPose(
    float x, float y, float bin, bool allow_unknown, bool require_inside = false);

  // Enabled only by Hybrid, reset for each new search. Coordinates are continuous cells.
  void beginSweep(
    const EndpointSweepOptions & options, const geometry_msgs::msg::Point & start,
    const geometry_msgs::msg::Point & goal);
  StartAttempts & startAttempts() {return start_attempts_;}
  const SweepStats & sweepStats() const {return stats_;}

  // Interpolator supplies continuous (x, y, yaw in radians) along the actual motion.
  // A path-length bound includes arcs crossing a window even if both ends are outside.
  template<typename Interpolate>
  bool validTurn(
    double x, double y, double delta, double length, bool unknown, bool analytic,
    Interpolate interpolate)
  {
    return checkTurn(x, y, delta, length, unknown, analytic, false, interpolate) ==
           PrimitiveStatus::Valid;
  }

  template<typename Interpolate>
  PrimitiveStatus checkTurn(
    double x, double y, double delta, double length, bool unknown, bool analytic, bool extra,
    Interpolate interpolate)
  {
    using S = PrimitiveStatus;
    if (!extra) {
      if (!sweep_enabled_ || std::abs(delta) <= options_.threshold + 1e-7) {return S::Valid;}
      const auto near = [&](const geometry_msgs::msg::Point & point, double range) {
          const double dx = x - point.x, dy = y - point.y;
          const double r = range / costmap_->getResolution() + length;
          return dx * dx + dy * dy <= r * r;
        };
      if (!near(start_, options_.start_length) && !near(goal_, options_.goal_length)) {
        return S::Valid;
      }
    }
    ++(analytic ? stats_.analytic : stats_.primitives);
    double intervals = std::ceil(std::abs(delta) / options_.step);
    if (extra) {
      const double cells = body_radius_ / costmap_->getResolution();
      intervals = std::max(intervals, std::ceil(2 * (length + cells * std::abs(delta))));
    }
    if (!std::isfinite(intervals) || intervals >= std::numeric_limits<int>::max()) {
      return S::Invalid;
    }
    const int n = std::max(2, static_cast<int>(intervals));
    for (int i = 1; i < n; ++i) {
      const auto p = interpolate(static_cast<double>(i) / n);
      ++stats_.samples;
      if (extra) {++adaptive.stats.samples;}
      const auto status = sampleStatus(p.x, p.y, p.yaw, unknown, extra);
      if (status != S::Valid) {
        ++stats_.rejected;
        if (analytic) {++stats_.analytic_rejected;}
        return status;
      }
    }
    return S::Valid;
  }

  /**
   * @brief Get cost at footprint pose in costmap
   * @return the cost at the pose in costmap
   */
  float getCost();

  /**
   * @brief Get the angles of the precomputed footprint orientations
   * @return the ordered vector of angles corresponding to footprints
   */
  std::vector<float> & getPrecomputedAngles()
  {
    return angles_;
  }

private:
  PrimitiveStatus sampleStatus(double x, double y, double yaw, bool unknown, bool extra);
  double body_radius_{0};
  bool sweep_enabled_{false};
  EndpointSweepOptions options_;
  geometry_msgs::msg::Point start_, goal_;
  SweepStats stats_;
  StartAttempts start_attempts_{};

protected:
  std::vector<nav2_costmap_2d::Footprint> oriented_footprints_;
  nav2_costmap_2d::Footprint unoriented_footprint_;
  double footprint_cost_;
  bool footprint_is_radius_;
  std::vector<float> angles_;
  double possible_inscribed_cost_{-1};
  rclcpp::Logger logger_{rclcpp::get_logger("SmacPlannerCollisionChecker")};
  rclcpp::Clock::SharedPtr clock_;
};

}  // namespace nav2_smac_planner

#endif  // NAV2_SMAC_PLANNER__COLLISION_CHECKER_HPP_
