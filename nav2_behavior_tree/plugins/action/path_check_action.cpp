// Copyright (c) 2018 Intel Corporation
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
// limitations under the License.

#include <string>
#include <memory>
#include <utility>

#include "nav2_behavior_tree/plugins/action/path_check_action.hpp"
#include "nav2_behavior_tree/path_check_update.hpp"

namespace nav2_behavior_tree
{

PathCheckAction::PathCheckAction(
  const std::string & xml_tag_name,
  const std::string & action_name,
  const BT::NodeConfiguration & conf)
: BtActionNode<capella_ros_msg::action::PathCheck>(xml_tag_name, action_name, conf),
  check_distance_(8.0)
{

}

void PathCheckAction::on_tick()
{
  getInput("check_distance", check_distance_);
  goal_.input_goals.clear();
  getInput("input_goals", goal_.input_goals);
  request_mission_id_ = path_check::missionId(config().blackboard);
  goal_.distance = check_distance_;
}

BT::NodeStatus PathCheckAction::on_success()
{
  const auto & request = goal_.input_goals;
  const auto & result = result_.result->output_goals;
  const auto & board = config().blackboard;
  Goals live;
  if (request.empty() || !getInput("input_goals", live) || live.empty() ||
    path_check::missionId(board) != request_mission_id_ ||
    request.back().header.stamp != live.back().header.stamp)
  {
    RCLCPP_WARN(node_->get_logger(), "PathCheckAction: stale mission or garbage insertion, ignored");
    return BT::NodeStatus::SUCCESS;
  }

  path_check::Batch removed;
  if (!path_check::diff(request, result, live, goal_.distance, removed)) {
    RCLCPP_WARN(node_->get_logger(), "PathCheckAction: incompatible queue or result, ignored");
    return BT::NodeStatus::SUCCESS;
  }
  if (!removed.empty()) {
    path_check::Update pending;
    if (!board->get(path_check::kUpdateKey, pending) || !pending.matches(request_mission_id_, live)) {
      pending = {request_mission_id_, live.back().header.stamp, {}};
    }
    path_check::applyRemovals(live, removed);
    pending.batches.push_back(std::move(removed));
    board->set(path_check::kUpdateKey, pending);
  }
  setOutput("output_goals", live);
  return BT::NodeStatus::SUCCESS;
}

}  // namespace nav2_behavior_tree

#include "behaviortree_cpp_v3/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  BT::NodeBuilder builder =
    [](const std::string & name, const BT::NodeConfiguration & config)
    {
      return std::make_unique<nav2_behavior_tree::PathCheckAction>(name, "path_check", config);
    };

  factory.registerBuilder<nav2_behavior_tree::PathCheckAction>("PathCheck", builder);
}
