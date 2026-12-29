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

#include "nav2_smac_planner/collision_checker.hpp"
#include "nav2_smac_planner/continuous_grid.hpp"

namespace nav2_smac_planner
{

GridCollisionChecker::GridCollisionChecker(
  nav2_costmap_2d::Costmap2D * costmap,
  unsigned int num_quantizations,
  rclcpp_lifecycle::LifecycleNode::SharedPtr node)
: FootprintCollisionChecker(costmap)
{
  if (node) {
    clock_ = node->get_clock();
    logger_ = node->get_logger();
  }

  // Convert number of regular bins into angles
  float bin_size = 2 * M_PI / static_cast<float>(num_quantizations);
  angles_.reserve(num_quantizations);
  for (unsigned int i = 0; i != num_quantizations; i++) {
    angles_.push_back(bin_size * i);
  }
}

// GridCollisionChecker::GridCollisionChecker(
//   nav2_costmap_2d::Costmap2D * costmap,
//   std::vector<float> & angles)
// : FootprintCollisionChecker(costmap),
//   angles_(angles)
// {
// }

void GridCollisionChecker::setFootprint(
  const nav2_costmap_2d::Footprint & footprint,
  const bool & radius,
  const double & possible_inscribed_cost)
{
  possible_inscribed_cost_ = possible_inscribed_cost;
  footprint_is_radius_ = radius;

  // Use radius, no caching required
  if (radius) {
    return;
  }

  // No change, no updates required
  if (footprint == unoriented_footprint_) {
    return;
  }

  oriented_footprints_.clear();
  oriented_footprints_.reserve(angles_.size());
  double sin_th, cos_th;
  geometry_msgs::msg::Point new_pt;
  const unsigned int footprint_size = footprint.size();

  // Precompute the orientation bins for checking to use
  for (unsigned int i = 0; i != angles_.size(); i++) {
    sin_th = sin(angles_[i]);
    cos_th = cos(angles_[i]);
    nav2_costmap_2d::Footprint oriented_footprint;
    oriented_footprint.reserve(footprint_size);

    for (unsigned int j = 0; j < footprint_size; j++) {
      new_pt.x = footprint[j].x * cos_th - footprint[j].y * sin_th;
      new_pt.y = footprint[j].x * sin_th + footprint[j].y * cos_th;
      oriented_footprint.push_back(new_pt);
    }

    oriented_footprints_.push_back(oriented_footprint);
  }

  unoriented_footprint_ = footprint;
}

bool GridCollisionChecker::inCollision(
  const float & x,
  const float & y,
  const float & angle_bin,
  const bool & traverse_unknown)
{
  // Use exactly the same sub-cell position as the emitted path. Costmap2D::mapToWorld
  // accepts integer indices and would silently truncate the fractional components.
  unsigned int mx, my;
  if (!gridCell(x, y, costmap_, mx, my) ||
    (!footprint_is_radius_ && !(angle_bin >= 0 && angle_bin < oriented_footprints_.size())))
  {
    return true;
  }
  const auto pos = getWorldCoords(x, y, costmap_).position;
  footprint_cost_ = costmap_->getCost(mx, my);

  if (!footprint_is_radius_) {
    if (possible_inscribed_cost_ <= 0 && clock_) {
      RCLCPP_ERROR_THROTTLE(
        logger_, *clock_, 1000,
        "未找到膨胀层，或膨胀参数不足以支持 "
        "非圆形碰撞检查。强烈建议将膨胀"
        "半径至少设置为机器人最大横截面的一半。请参阅"
        "github.com/ros-planning/navigation2/tree/main/nav2_smac_planner#potential-fields "
        "for full instructions.");
    }

    if (footprint_cost_ == UNKNOWN && !traverse_unknown) {
      return true;
    }

    if (footprint_cost_ == INSCRIBED || footprint_cost_ == OCCUPIED) {
      return true;
    }

    // Always check the oriented footprint, even when the center cell cost is low.
    // Use precomputed oriented footprints are done on initialization,
    // offset by translation value to collision check
    geometry_msgs::msg::Point new_pt;
    const nav2_costmap_2d::Footprint & oriented_footprint = oriented_footprints_[angle_bin];
    nav2_costmap_2d::Footprint current_footprint;
    current_footprint.reserve(oriented_footprint.size());
    for (unsigned int i = 0; i < oriented_footprint.size(); ++i) {
      new_pt.x = pos.x + oriented_footprint[i].x;
      new_pt.y = pos.y + oriented_footprint[i].y;
      current_footprint.push_back(new_pt);
    }

    footprint_cost_ = footprintCost(current_footprint);

    if (footprint_cost_ == UNKNOWN && traverse_unknown) {
      return false;
    }

    // if occupied or unknown and not to traverse unknown space
    return footprint_cost_ >= OCCUPIED;
  } else {
    // if radius, then we can check the center of the cost assuming inflation is used

    if (footprint_cost_ == UNKNOWN && traverse_unknown) {
      return false;
    }

    // if occupied or unknown and not to traverse unknown space
    return static_cast<double>(footprint_cost_) >= INSCRIBED;
  }
}

bool GridCollisionChecker::inCollision(
  const unsigned int & i,
  const bool & traverse_unknown)
{
  footprint_cost_ = costmap_->getCost(i);
  if (footprint_cost_ == UNKNOWN && traverse_unknown) {
    return false;
  }

  // if occupied or unknown and not to traverse unknown space
  return footprint_cost_ >= INSCRIBED;
}

void GridCollisionChecker::beginSweep(
  const EndpointSweepOptions & options, const geometry_msgs::msg::Point & start,
  const geometry_msgs::msg::Point & goal)
{
  if (!options.valid()) {throw std::invalid_argument("Invalid Hybrid endpoint sweep parameters");}
  options_ = options;
  sweep_enabled_ = options.enabled;
  stats_ = {};
  start_attempts_ = {};
  auto to_grid = [&](geometry_msgs::msg::Point p) {
      p.x = (p.x - costmap_->getOriginX()) / costmap_->getResolution() - 0.5;
      p.y = (p.y - costmap_->getOriginY()) / costmap_->getResolution() - 0.5;
      return p;
    };
  start_ = to_grid(start);
  goal_ = to_grid(goal);
}

bool GridCollisionChecker::sampleBlocked(double x, double y, double yaw, bool unknown)
{
  const auto p = getWorldCoords(x, y, costmap_).position;
  unsigned int mx, my;
  if (!gridCell(x, y, costmap_, mx, my)) {return true;}
  const auto cost = costmap_->getCost(mx, my);
  if (cost == UNKNOWN ? !unknown : cost >= INSCRIBED) {return true;}
  if (footprint_is_radius_) {return false;}
  // Do not overwrite the child node's traversal cost or round yaw to a search bin.
  const auto body = footprintCostAtPose(p.x, p.y, yaw, unoriented_footprint_);
  return body == UNKNOWN ? !unknown : body >= OCCUPIED;
}

float GridCollisionChecker::getCost()
{
  // Assumes inCollision called prior
  return static_cast<float>(footprint_cost_);
}

}  // namespace nav2_smac_planner
