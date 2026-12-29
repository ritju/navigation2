// Copyright 2026
// Licensed under the Apache License, Version 2.0

#include "nav2_planner/terminal_segment.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <stdexcept>
#include <utility>

#include "nav2_costmap_2d/cost_values.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace nav2_planner
{
namespace
{
using nav2_smac_planner::sweep::Sweep;
using nav2_smac_planner::sweep::State;
using nav2_smac_planner::sweep::state;
}  // namespace

bool validTerminalPose(const TerminalPose & p)
{
  const auto & q = p.pose.orientation;
  const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  return std::isfinite(p.pose.position.x) && std::isfinite(p.pose.position.y) &&
         std::isfinite(norm) && norm > 1e-12;
}

TerminalCheck checkTerminalSegment(
  const nav2_costmap_2d::Costmap2D & map, const nav2_costmap_2d::Footprint & footprint,
  bool use_radius, const TerminalPose & start, const nav_msgs::msg::Path & path,
  GetPlanKind kind, bool allow_unknown, const geometry_msgs::msg::Quaternion * goal_orientation)
{
  const bool straight = kind == GetPlanKind::Straight;
  Sweep sweep(map, straight, allow_unknown);
  if (kind == GetPlanKind::Failed || path.poses.empty() || !validTerminalPose(start) ||
    start.header.frame_id != path.header.frame_id || !sweep.setup(footprint, use_radius))
  {
    return TerminalCheck();
  }
  for (const auto & p : path.poses) {
    if (!validTerminalPose(p) ||
      (!p.header.frame_id.empty() && p.header.frame_id != path.header.frame_id))
    {
      return TerminalCheck();
    }
  }
  State prev = state(start);
  if (straight) {
    State aligned = prev;
    aligned.yaw = state(path.poses.front()).yaw;
    if (std::abs(aligned.yaw - prev.yaw) > 1e-9 &&
      (!sweep.link(prev, aligned, "entry_turn") ||
      !sweep.link(prev, state(path.poses.front()), "entry_link")))
    {
      return sweep.result;
    }
    prev = aligned;
  }
  // Collapse only constant-heading collinear translations. The entire centerline
  // is checked first, and overlap between successive padded footprints is scanned once.
  const auto end = state(path.poses.back());
  const double dx = end.x - prev.x, dy = end.y - prev.y;
  const double length = std::hypot(dx, dy);
  const bool collapse = straight && length > 0 && std::all_of(
    path.poses.begin(), path.poses.end(), [&](const auto & p) {
      const double x = p.pose.position.x - prev.x, y = p.pose.position.y - prev.y;
      const double along = (x * dx + y * dy) / length;
      return along >= -1e-10 && along <= length + 1e-10 &&
      std::abs(x * dy - y * dx) <= 1e-10 * length &&
      p.pose.orientation == path.poses.front().pose.orientation;
    });
  for (size_t i = collapse ? path.poses.size() - 1 : 0; i < path.poses.size(); ++i) {
    const auto next = state(path.poses[i]);
    if (!sweep.link(prev, next, "body")) {return sweep.result;}
    prev = next;
  }
  if (straight && goal_orientation) {
    auto goal = path.poses.back();
    goal.pose.orientation = *goal_orientation;
    if (!validTerminalPose(goal)) {return TerminalCheck();}
    if (std::abs(state(goal).yaw - prev.yaw) > 1e-9) {
      sweep.link(prev, state(goal), "goal_turn");
    }
  }
  return sweep.result;
}

void SegmentPlan::append(PlannedSegment segment)
{
  if (segment.path.poses.empty()) {throw std::invalid_argument("Empty segment");}
  if (!empty()) {
    const auto & prior = last().path;
    if (prior.header.frame_id != segment.start.header.frame_id ||
      prior.poses.back().pose != segment.start.pose)
    {
      throw std::invalid_argument("Discontinuous segment start");
    }
  }
  poses_ += segment.path.poses.size();
  segments_.push_back(std::move(segment));
}

void SegmentPlan::popPose()
{
  if (empty()) {return;}
  auto & tail = segments_.back();
  tail.path.poses.pop_back();
  --poses_;
  tail.truncated = true;
  if (tail.path.poses.empty()) {segments_.pop_back();}
}

nav_msgs::msg::Path SegmentPlan::takePath()
{
  nav_msgs::msg::Path result;
  if (!empty()) {
    result.header = last().path.header;
    result.poses.reserve(poses_);
    for (auto & s : segments_) {
      result.poses.insert(
        result.poses.end(), std::make_move_iterator(s.path.poses.begin()),
        std::make_move_iterator(s.path.poses.end()));
    }
  }
  segments_.clear();
  poses_ = 0;
  return result;
}

bool SegmentPlan::finalize(
  const std::function<TerminalCheck(const PlannedSegment &)> & check,
  const std::function<nav_msgs::msg::Path(const PlannedSegment &)> & repair,
  const std::function<bool()> & stopped)
{
  bool attempted = false;
  while (!empty() && !stopped()) {
    auto & tail = segments_.back();
    auto report = check(tail);
    if (report.status == CheckStatus::Invalid || stopped()) {return false;}
    if (report.clear()) {return true;}
    if (!attempted) {
      attempted = true;
      auto path = repair(tail);
      if (stopped()) {return false;}
      if (!path.poses.empty()) {
        PlannedSegment replacement{
          tail.index, tail.start, tail.planning_goal, GetPlanKind::Hybrid,
          std::move(path), tail.truncated};
        report = check(replacement);
        if (report.status == CheckStatus::Invalid || stopped()) {return false;}
        if (report.clear()) {
          poses_ -= tail.path.poses.size();
          tail = std::move(replacement);
          poses_ += tail.path.poses.size();
          return true;
        }
      }
    }
    poses_ -= tail.path.poses.size();
    segments_.pop_back();
  }
  return false;
}
}  // namespace nav2_planner
