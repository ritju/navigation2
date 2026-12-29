// Copyright (c) 2026 Capella
// SPDX-License-Identifier: Apache-2.0

#ifndef NAV2_BEHAVIOR_TREE__PATH_CHECK_UPDATE_HPP_
#define NAV2_BEHAVIOR_TREE__PATH_CHECK_UPDATE_HPP_

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_behavior_tree/mission_path_sync.hpp"
#include "nav2_util/geometry_utils.hpp"

namespace nav2_behavior_tree::path_check
{

using Goals = std::vector<geometry_msgs::msg::PoseStamped>;
inline constexpr char kUpdateKey[] = "path_check_update";

inline uint64_t missionId(const BT::Blackboard::Ptr & board)
{
  uint64_t id = 0;  // Older trees only have the goal stamp.
  board->get(kNavMissionGenerationIdKey, id);
  return id;
}

// Positions are relative to the live queue at writeback, including z=-1 occurrences.
struct Removal
{
  size_t index;
  geometry_msgs::msg::PoseStamped goal;
};
using Batch = std::vector<Removal>;

struct Update
{
  uint64_t mission_id{};
  builtin_interfaces::msg::Time tail_stamp{};
  std::vector<Batch> batches;

  bool matches(uint64_t id, const Goals & goals) const
  {
    return mission_id == id && !goals.empty() && tail_stamp == goals.back().header.stamp;
  }
};

// PathCheck erases occupied poses in order and returns the unchecked suffix unchanged.
// While the action runs RemovePassedGoals may have already consumed a prefix.
inline bool diff(
  const Goals & request, const Goals & result, const Goals & live,
  double check_distance, Batch & removed)
{
  removed.clear();
  if (live.empty() || live.size() > request.size() || result.size() > request.size() ||
    !std::equal(live.rbegin(), live.rend(), request.rbegin()))
  {
    return false;
  }
  const size_t passed = request.size() - live.size();
  // Negative distance checks every goal. For legacy nonnegative distances, add the distance from the last survivor and
  // stop AFTER the first over-limit pose. Reject a truncated unchecked suffix.
  double distance = 0.0;
  auto kept = result.begin();
  for (size_t i = 0; i < request.size(); ++i) {
    if (check_distance >= 0.0 && distance > check_distance) {
      return std::equal(request.begin() + i, request.end(), kept, result.end());
    }
    if (check_distance >= 0.0 && kept != result.begin()) {
      distance += nav2_util::geometry_utils::euclidean_distance((kept - 1)->pose, request[i].pose);
    }
    if (kept != result.end() && *kept == request[i]) {
      ++kept;
    } else if (i >= passed) {
      removed.push_back({i - passed, request[i]});
    }
  }
  return kept == result.end();
}

inline bool applyRemovals(Goals & goals, const Batch & removed)
{
  for (const auto & item : removed) {
    if (item.index >= goals.size() || goals[item.index] != item.goal) {
      return false;
    }
  }
  size_t next = 0;
  size_t write = 0;
  for (size_t i = 0; i < goals.size(); ++i) {
    if (next < removed.size() && removed[next].index == i) {
      ++next;
      continue;
    }
    if (write != i) {
      goals[write] = std::move(goals[i]);
    }
    ++write;
  }
  goals.resize(write);
  return true;
}

}  // namespace nav2_behavior_tree::path_check

#endif  // NAV2_BEHAVIOR_TREE__PATH_CHECK_UPDATE_HPP_
