// Copyright 2026
// Licensed under the Apache License, Version 2.0

#ifndef NAV2_PLANNER__TERMINAL_SEGMENT_HPP_
#define NAV2_PLANNER__TERMINAL_SEGMENT_HPP_

#include <functional>
#include <string>
#include <vector>

#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_smac_planner/footprint_sweep.hpp"

namespace nav2_planner
{
using TerminalPose = geometry_msgs::msg::PoseStamped;
enum class GetPlanKind {Failed, Straight, Hybrid};
using CheckStatus = nav2_smac_planner::sweep::CheckStatus;
using TerminalCheck = nav2_smac_planner::sweep::Result;

bool validTerminalPose(const TerminalPose & pose);

// Caller holds the costmap mutex for both the padded footprint and cell reads.
// goal_orientation is only set for an intact, explicitly requested terminal straight.
TerminalCheck checkTerminalSegment(
  const nav2_costmap_2d::Costmap2D & map, const nav2_costmap_2d::Footprint & footprint,
  bool use_radius, const TerminalPose & start, const nav_msgs::msg::Path & path,
  GetPlanKind kind, bool allow_unknown,
  const geometry_msgs::msg::Quaternion * goal_orientation = nullptr);

struct PlannedSegment
{
  size_t index;
  TerminalPose start, planning_goal;
  GetPlanKind kind;
  nav_msgs::msg::Path path;
  bool truncated{false};
};

// Keep the segment boundaries until commit. A start-occupied retry can consume
// an entire segment, including a one-pose segment, without leaving stale offsets.
class SegmentPlan
{
public:
  bool empty() const {return segments_.empty();}
  size_t segmentCount() const {return segments_.size();}
  size_t size() const {return poses_;}
  const PlannedSegment & last() const {return segments_.back();}
  void append(PlannedSegment segment);
  void popPose();
  nav_msgs::msg::Path takePath();

  // Recheck each newly exposed tail. At most one extra plugin call per request.
  bool finalize(
    const std::function<TerminalCheck(const PlannedSegment &)> & check,
    const std::function<nav_msgs::msg::Path(const PlannedSegment &)> & repair,
    const std::function<bool()> & stopped);

private:
  size_t poses_{0};
  std::vector<PlannedSegment> segments_;
};
}  // namespace nav2_planner
#endif  // NAV2_PLANNER__TERMINAL_SEGMENT_HPP_
