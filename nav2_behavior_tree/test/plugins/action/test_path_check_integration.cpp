// Copyright (c) 2026 Capella
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>
#include <chrono>
#include <functional>
#include <iostream>
#include <memory>
#include <sstream>
#include <thread>
#include <vector>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tf2_ros/static_transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "nav2_behavior_tree/path_check_update.hpp"
#include "nav2_behavior_tree/plugins/action/insert_garbage_pose_action.hpp"
#include "nav2_behavior_tree/plugins/action/path_check_action.hpp"
#include "nav2_behavior_tree/plugins/action/remove_passed_goals_action.hpp"

namespace
{
using namespace std::chrono_literals;
using nav2_behavior_tree::path_check::Goals;
using IndexMsg = capella_ros_msg::msg::PassedPosesIndex;
using Map = nav2_msgs::msg::Costmap;
using Polygon = geometry_msgs::msg::PolygonStamped;

// Inject a deterministic queue change between the real ROS request and its writeback.
class CheckedAction : public nav2_behavior_tree::PathCheckAction
{
public:
  using PathCheckAction::PathCheckAction;
  std::function<void()> before_write;
  BT::NodeStatus on_success() override
  {
    if (before_write) {
      before_write();
    }
    return PathCheckAction::on_success();
  }
};

std::string ids(const Goals & goals)
{
  std::ostringstream out;
  for (const auto & goal : goals) {
    out << (out.tellp() ? "," : "") << goal.pose.position.z;
  }
  return out.str();
}

class PathCheckIntegration : public ::testing::Test
{
protected:
  // Keep DDS discovery alive across cases. Each case still owns fresh BT nodes and a board.
  inline static rclcpp::Node::SharedPtr node;
  static void SetUpTestSuite()
  {
    node = std::make_shared<rclcpp::Node>("path_check_test");
    auto client = rclcpp_action::create_client<capella_ros_msg::action::PathCheck>(node, "path_check");
    ASSERT_TRUE(client->wait_for_action_server(5s));
  }

  static void TearDownTestSuite()
  {
    node.reset();
  }

  std::shared_ptr<tf2_ros::Buffer> tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  BT::Blackboard::Ptr board = BT::Blackboard::create();
  geometry_msgs::msg::TransformStamped robot;
  tf2_ros::TransformListener listener{*tf, node, true};
  tf2_ros::StaticTransformBroadcaster broadcaster{node};
  rclcpp::Publisher<Map>::SharedPtr map_pub =
    node->create_publisher<Map>("/global_costmap/costmap_raw", rclcpp::QoS(1).transient_local());
  rclcpp::Publisher<Polygon>::SharedPtr footprint_pub =
    node->create_publisher<Polygon>("/global_costmap/published_footprint", 1);
  std::vector<uint32_t> passed;
  size_t report_count{0};
  rclcpp::Subscription<IndexMsg>::SharedPtr sub = node->create_subscription<IndexMsg>(
    "passed_pose_indexes", 5, [this](IndexMsg::SharedPtr msg) {
      passed = msg->indexes;
      ++report_count;
    });
  BT::Tree remove_tree, check_tree;
  CheckedAction * checker{};
  Goals original;

  void SetUp() override
  {
    robot.header.frame_id = "map";
    robot.child_frame_id = "base_link";
    robot.transform.rotation.w = 1.0;
    broadcaster.sendTransform(robot);
    moveTo(0);
    board->set("node", node);
    board->set("tf_buffer", tf);
    board->set("bt_loop_duration", 10ms);
    board->set("server_timeout", 1000ms);
    nav2_behavior_tree::bumpNavMissionGenerationId(board);
    for (int i = 0; i < 10; ++i) {
      auto & goal = original.emplace_back();
      goal.header.frame_id = "map";
      goal.header.stamp.sec = 123;
      goal.pose.orientation.w = 1;
      goal.pose.position.x = i + 1;
      goal.pose.position.z = i;
    }
    board->set("goals", original);
    board->set("tail_max", 0.0);
    board->set("check_distance", 5.5f);
    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<nav2_behavior_tree::RemovePassedGoals>("RemovePassedGoals");
    factory.registerBuilder<CheckedAction>(
      "PathCheck", [this](const std::string & name, const BT::NodeConfiguration & config) {
        auto action = std::make_unique<CheckedAction>(name, "path_check", config);
        checker = action.get();
        return action;
      });
    remove_tree = factory.createTreeFromText(R"(
      <root><BehaviorTree ID="Remove">
        <RemovePassedGoals input_goals="{goals}" output_goals="{goals}"
          output_gpp_goals="{gpp_goals}" radius="0.5"
          pass_tail_relax_remaining_path_max_m="{tail_max}" pass_tail_relax_radius_m="1.0"/>
      </BehaviorTree></root>)", board);
    check_tree = factory.createTreeFromText(R"(
      <root><BehaviorTree ID="Check">
        <PathCheck input_goals="{goals}" output_goals="{goals}" check_distance="{check_distance}"/>
      </BehaviorTree></root>)", board);
    removeAndExpect(original);
  }

  void moveTo(double x)
  {
    robot.transform.translation.x = x;
    ASSERT_TRUE(tf->setTransform(robot, "fixture", true));
  }

  void removeAndExpect(const Goals & expected)
  {
    ASSERT_EQ(remove_tree.tickRoot(), BT::NodeStatus::SUCCESS);
    EXPECT_EQ(board->get<Goals>("goals"), expected);
    EXPECT_EQ(board->get<Goals>("gpp_goals"), expected);
  }

  void publishScene(std::initializer_list<int> occupied)
  {
    Map map;
    map.header.frame_id = "map";
    map.metadata.size_x = 112;
    map.metadata.size_y = 32;
    map.metadata.resolution = 0.125;
    // Include the whole robot footprint at x=0 for the insertion plugin.
    map.metadata.origin.position.x = -1;
    map.metadata.origin.position.y = -2;
    map.metadata.origin.orientation.w = 1;
    map.data.resize(map.metadata.size_x * map.metadata.size_y, 0);
    // Occupancy indices refer to the fixture queue, including any inserted G/E.
    const auto & meta = map.metadata;
    for (int index : occupied) {
      const auto & p = original.at(index).pose.position;
      const int col = static_cast<int>((p.x - meta.origin.position.x) / meta.resolution);
      const int row = static_cast<int>((p.y - meta.origin.position.y) / meta.resolution);
      for (int dx = -2; dx <= 2; ++dx) {
        map.data.at(row * meta.size_x + col + dx) = 254;
      }
    }
    Polygon footprint;
    footprint.header.frame_id = "map";
    for (int i = 0; i < 4; ++i) {
      auto & p = footprint.polygon.points.emplace_back();
      p.x = (i == 0 || i == 3) ? -0.125 : 0.125;
      p.y = i < 2 ? -0.125 : 0.125;
    }
    for (int i = 0; i < 100 &&
      (!map_pub->get_subscription_count() || !footprint_pub->get_subscription_count()); ++i)
    {
      std::this_thread::sleep_for(20ms);
    }
    ASSERT_GT(map_pub->get_subscription_count(), 0u);
    ASSERT_GT(footprint_pub->get_subscription_count(), 0u);
    for (int i = 0; i < 5; ++i) {
      map.header.stamp = node->now();
      map_pub->publish(map);
      footprint_pub->publish(footprint);
      std::this_thread::sleep_for(40ms);
    }
  }

  void check(std::initializer_list<int> occupied)
  {
    ASSERT_NO_FATAL_FAILURE(publishScene(occupied));
    BT::NodeStatus status = BT::NodeStatus::RUNNING;
    for (int i = 0; i < 200 && status == BT::NodeStatus::RUNNING; ++i) {
      status = check_tree.tickRoot();
      std::this_thread::sleep_for(10ms);
    }
    ASSERT_EQ(status, BT::NodeStatus::SUCCESS);
  }

  void scenario(std::initializer_list<int> occupied, std::initializer_list<int> kept)
  {
    Goals expected;
    for (int i : kept) {
      expected.push_back(original[i]);
    }
    check(occupied);
    const auto checked = board->get<Goals>("goals");
    EXPECT_EQ(checked, expected);
    removeAndExpect(expected);
    removeAndExpect(expected);
    std::cout << "TRACE case=" << ::testing::UnitTest::GetInstance()->current_test_info()->name()
              << " input=" << ids(original) << " expected=" << ids(expected)
              << " checked=" << ids(checked) << " remaining=" << ids(board->get<Goals>("goals"))
              << " gpp=" << ids(board->get<Goals>("gpp_goals")) << std::endl;
  }

  void insertGarbage(bool coincident = false, size_t target = 1)
  {
    using Insert = nav2_behavior_tree::InsertGarbagePose;
    using Detection = capella_ros_msg::msg::GarbageDetect;
    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<Insert>("InsertGarbagePose");
    board->set("extension", coincident ? 1.0 : 0.5);
    auto tree = factory.createTreeFromText(R"(
      <root><BehaviorTree ID="Insert">
        <InsertGarbagePose input_goals="{goals}" output_goals="{goals}"
          footprint_topic="/global_costmap/published_footprint"
          garbage_topic="test_garbage" garbage_extend_m="{extension}" clip_extend_m="0.5"
          enable_visualization="false"/>
      </BehaviorTree></root>)", board);
    auto pub = node->create_publisher<Detection>("test_garbage", 10);
    ASSERT_NO_FATAL_FAILURE(publishScene({}));
    rclcpp::spin_some(node);
    ASSERT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
    ASSERT_GT(pub->get_subscription_count(), 0u);
    Detection detection;
    const auto before = board->get<Goals>("goals");
    detection.pose = original.at(target);
    detection.pose.pose.position.z = 0;
    detection.class_id = Detection::DRY_GARBAGE;
    for (int i = 0; i < 2; ++i) {
      detection.pose.header.stamp = node->now();
      pub->publish(detection);
    }
    for (int i = 0; i < 100 && board->get<Goals>("goals") == before; ++i) {
      std::this_thread::sleep_for(10ms);
      ASSERT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
    }
    const auto inserted = board->get<Goals>("goals");
    ASSERT_EQ(inserted.size(), original.size() - target + 1);
    ASSERT_NE(inserted.back().header.stamp, before.back().header.stamp);
    ASSERT_EQ(inserted[0].pose.position.z, Insert::kGarbageSentinelPoseZ);
    ASSERT_EQ(inserted[1].pose.position.z, Insert::kGarbageSentinelPoseZ);
    const double x = detection.pose.pose.position.x;
    ASSERT_DOUBLE_EQ(inserted[0].pose.position.x, x);
    ASSERT_DOUBLE_EQ(inserted[1].pose.position.x, x + (coincident ? 1.0 : 0.5));
    for (size_t i = 2; i < inserted.size(); ++i) {
      EXPECT_EQ(inserted[i].pose, original.at(target + i - 1).pose);
    }
    removeAndExpect(inserted);
    original = inserted;
  }

  // Check the publication count too: repeated or empty progress messages are errors.
  void expectReports(size_t count)
  {
    ASSERT_GT(sub->get_publisher_count(), 0u);
    for (int i = 0; i < 20; ++i) {
      rclcpp::spin_some(node);
      std::this_thread::sleep_for(5ms);
    }
    EXPECT_EQ(report_count, count);
    std::cout << "QUEUE case=" << ::testing::UnitTest::GetInstance()->current_test_info()->name()
              << " x=" << robot.transform.translation.x
              << " goals=[" << ids(board->get<Goals>("goals"))
              << "] gpp=[" << ids(board->get<Goals>("gpp_goals"))
              << "] reports=" << report_count
              << " passed=" << ::testing::PrintToString(passed) << std::endl;
  }

  void expectProgress(std::vector<uint32_t> expected)
  {
    for (int i = 0; i < 100 && passed != expected; ++i) {
      rclcpp::spin_some(node);
      std::this_thread::sleep_for(5ms);
    }
    EXPECT_EQ(passed, expected);
    std::cout << "PROGRESS passed=" << ::testing::PrintToString(passed) << std::endl;
  }
};

TEST_F(PathCheckIntegration, NoOccupancy)
{
  scenario({}, {0, 1, 2, 3, 4, 5, 6, 7, 8, 9});
  expectReports(0);
}

TEST_F(PathCheckIntegration, AllOccupied)
{
  nav_msgs::msg::Path path;
  path.poses = original;
  board->set("path", path);
  nav2_behavior_tree::markPathSyncedToCurrentMission(board);
  check({0, 1, 2, 3, 4, 5, 6, 7, 8, 9});
  EXPECT_TRUE(board->get<Goals>("goals").empty());
  // Only Remove owns the GPP window.
  EXPECT_EQ(board->get<Goals>("gpp_goals"), original);
  removeAndExpect({});
  removeAndExpect({});
  EXPECT_EQ(board->get<nav_msgs::msg::Path>("path"), path);
  EXPECT_TRUE(nav2_behavior_tree::isPathReadyForCurrentMission(board));
  expectReports(0);
}

TEST_F(PathCheckIntegration, AllRemainingOccupiedAfterProgress)
{
  moveTo(1.1);
  removeAndExpect(Goals(original.begin() + 1, original.end()));
  expectProgress({0});
  check({1, 2, 3, 4, 5, 6, 7, 8, 9});
  removeAndExpect({});
  expectReports(1);
  nav2_behavior_tree::bumpNavMissionGenerationId(board);
  board->set("goals", original);
  removeAndExpect(original);
}

TEST_F(PathCheckIntegration, PassInsertedGarbageAndExtension)
{
  ASSERT_NO_FATAL_FAILURE(insertGarbage());
  check({});
  removeAndExpect(original);
  expectReports(0);
  moveTo(2.1);
  removeAndExpect(Goals(original.begin() + 1, original.end()));
  expectReports(0);
  moveTo(2.6);
  removeAndExpect(Goals(original.begin() + 2, original.end()));
  expectReports(0);
  moveTo(original[2].pose.position.x + 0.1);
  removeAndExpect(Goals(original.begin() + 3, original.end()));
  expectProgress({2});
  expectReports(1);
}

TEST_F(PathCheckIntegration, InsertAfterProgressPreservesOriginalIndexes)
{
  moveTo(1.1);
  removeAndExpect(Goals(original.begin() + 1, original.end()));
  expectProgress({0});

  // Clip indexes 1..3. The surviving goals at x=5 and x=6 keep indexes 4 and 5.
  ASSERT_NO_FATAL_FAILURE(insertGarbage(false, 3));
  check({});
  removeAndExpect(original);
  expectReports(1);
  moveTo(4.1);
  removeAndExpect(Goals(original.begin() + 1, original.end()));
  moveTo(4.6);
  removeAndExpect(Goals(original.begin() + 2, original.end()));
  expectReports(1);
  moveTo(5.1);
  removeAndExpect(Goals(original.begin() + 3, original.end()));
  expectProgress({0, 4});
  moveTo(6.1);
  removeAndExpect(Goals(original.begin() + 4, original.end()));
  expectProgress({0, 4, 5});
  expectReports(3);
}

TEST_F(PathCheckIntegration, InsertBetweenCheckAndRemoveKeepsProgress)
{
  moveTo(1.1);
  removeAndExpect(Goals(original.begin() + 1, original.end()));
  expectProgress({0});
  check({1, 2});
  ASSERT_EQ(board->get<Goals>("goals"), Goals(original.begin() + 3, original.end()));

  // The refreshed queue already excludes both blocked goals. Do not replay the old batch.
  ASSERT_NO_FATAL_FAILURE(insertGarbage(false, 4));
  check({1});  // Block the new extension only.
  auto expected = original;
  expected.erase(expected.begin() + 1);
  removeAndExpect(expected);
  moveTo(5.1);
  removeAndExpect(Goals(original.begin() + 2, original.end()));
  expectReports(1);
  moveTo(6.1);
  removeAndExpect(Goals(original.begin() + 3, original.end()));
  expectProgress({0, 5});
  expectReports(2);
}

TEST_F(PathCheckIntegration, PreemptClearsProgressEvenWithIdenticalStamp)
{
  moveTo(1.1);
  removeAndExpect(Goals(original.begin() + 1, original.end()));
  expectProgress({0});
  nav2_behavior_tree::bumpNavMissionGenerationId(board);
  const Goals next(original.begin() + 1, original.end());
  board->set("goals", next);
  removeAndExpect(next);
  moveTo(2.1);
  removeAndExpect(Goals(next.begin() + 1, next.end()));
  expectProgress({1});
  expectReports(2);
}

TEST_F(PathCheckIntegration, LegacyStampChangeClearsProgress)
{
  board->set(nav2_behavior_tree::kNavMissionGenerationIdKey, uint64_t{0});
  removeAndExpect(original);
  moveTo(1.1);
  removeAndExpect(Goals(original.begin() + 1, original.end()));
  expectProgress({0});
  Goals next(original.begin() + 1, original.end());
  for (auto & goal : next) {
    ++goal.header.stamp.sec;
  }
  board->set("goals", next);
  removeAndExpect(next);
  moveTo(2.1);
  removeAndExpect(Goals(next.begin() + 1, next.end()));
  expectProgress({1});
  expectReports(2);
}

TEST_F(PathCheckIntegration, OccupiedGarbageThenPassExtension)
{
  ASSERT_NO_FATAL_FAILURE(insertGarbage());
  check({0});  // Occupy G at x=2 m, leave E at x=2.5 m free.
  removeAndExpect(Goals(original.begin() + 1, original.end()));
  expectReports(0);
  moveTo(2.6);
  removeAndExpect(Goals(original.begin() + 2, original.end()));
  expectReports(0);
  moveTo(original[2].pose.position.x + 0.1);
  removeAndExpect(Goals(original.begin() + 3, original.end()));
  expectProgress({2});
  expectReports(1);
}

TEST_F(PathCheckIntegration, OccupiedExtensionOnly)
{
  ASSERT_NO_FATAL_FAILURE(insertGarbage());
  check({1});
  auto expected = original;
  expected.erase(expected.begin() + 1);
  removeAndExpect(expected);
  expectReports(0);
  moveTo(2.1);
  removeAndExpect(Goals(original.begin() + 2, original.end()));
  expectReports(0);
  moveTo(3.1);
  removeAndExpect(Goals(original.begin() + 3, original.end()));
  expectProgress({2});
  expectReports(1);
}

TEST_F(PathCheckIntegration, ExtensionCoincidesWithTaskGoal)
{
  ASSERT_NO_FATAL_FAILURE(insertGarbage(true));
  check({});
  moveTo(2.1);
  removeAndExpect(Goals(original.begin() + 1, original.end()));
  expectReports(0);
  moveTo(3.1);
  removeAndExpect(Goals(original.begin() + 3, original.end()));
  expectProgress({2});
  expectReports(1);
}

TEST_F(PathCheckIntegration, OccupiedGarbageExtensionAndCoincidentGoal)
{
  ASSERT_NO_FATAL_FAILURE(insertGarbage(true));
  check({0, 1});  // Both E and the regular goal are at x=3 m.
  removeAndExpect(Goals(original.begin() + 3, original.end()));
  expectReports(0);
}

TEST_F(PathCheckIntegration, LastGarbagePassed)
{
  auto garbage = original.front();
  garbage.pose.position.z = nav2_behavior_tree::InsertGarbagePose::kGarbageSentinelPoseZ;
  nav2_behavior_tree::bumpNavMissionGenerationId(board);
  board->set("goals", Goals{garbage});
  removeAndExpect({garbage});
  check({});
  moveTo(1.1);
  removeAndExpect({});
  removeAndExpect({});
  expectReports(0);
}

TEST_F(PathCheckIntegration, TailPassGarbagePreservesExistingProgress)
{
  const auto sentinel = nav2_behavior_tree::InsertGarbagePose::kGarbageSentinelPoseZ;
  Goals mixed{original[0], original[1], original[2]};
  mixed[1].pose.position.z = sentinel;
  nav2_behavior_tree::bumpNavMissionGenerationId(board);
  board->set("goals", mixed);
  removeAndExpect(mixed);
  check({});
  moveTo(1.1);
  removeAndExpect({mixed[1], mixed[2]});
  expectProgress({0});
  board->set("tail_max", 2.0);
  moveTo(1.9);
  removeAndExpect({mixed[2]});
  expectReports(1);
  EXPECT_EQ(passed, std::vector<uint32_t>{0});
}

TEST_F(PathCheckIntegration, AllOccupiedWithInsertedGarbage)
{
  ASSERT_NO_FATAL_FAILURE(insertGarbage());
  expectReports(0);
  check({0, 1, 2, 3, 4, 5, 6, 7, 8, 9});
  removeAndExpect({});
  removeAndExpect({});
  expectReports(0);
}

TEST_F(PathCheckIntegration, PreemptAllOccupiedResult)
{
  checker->before_write = [this]() {nav2_behavior_tree::bumpNavMissionGenerationId(board);};
  check({0, 1, 2, 3, 4, 5, 6, 7, 8, 9});
  EXPECT_EQ(board->get<Goals>("goals"), original);
  removeAndExpect(original);
}

// Index 9 is deliberately occupied beyond the check distance and must survive.
TEST_F(PathCheckIntegration, FullScanRemovesOccupiedTail)
{
  board->set("check_distance", -1.0f);
  scenario({2, 9}, {0, 1, 3, 4, 5, 6, 7, 8});
}

TEST_F(PathCheckIntegration, Single)
{
  scenario({2, 9}, {0, 1, 3, 4, 5, 6, 7, 8, 9});
}

TEST_F(PathCheckIntegration, Separated)
{
  scenario({1, 4, 9}, {0, 2, 3, 5, 6, 7, 8, 9});
}

TEST_F(PathCheckIntegration, Consecutive)
{
  scenario({1, 2, 3, 9}, {0, 4, 5, 6, 7, 8, 9});
}

TEST_F(PathCheckIntegration, ProgressDuringCheck)
{
  checker->before_write = [this]() {
      moveTo(1.1);
      removeAndExpect(Goals(original.begin() + 1, original.end()));
      expectProgress({0});
    };
  check({1, 2, 9});
  removeAndExpect(Goals(original.begin() + 3, original.end()));
  moveTo(4.1);
  removeAndExpect(Goals(original.begin() + 4, original.end()));
  expectProgress({0, 3});
}

TEST_F(PathCheckIntegration, SameStampPreemption)
{
  checker->before_write = [this]() {nav2_behavior_tree::bumpNavMissionGenerationId(board);};
  check({1});
  EXPECT_EQ(board->get<Goals>("goals"), original);
  removeAndExpect(original);
}

TEST_F(PathCheckIntegration, PreemptBeforeConsumption)
{
  check({2});
  ASSERT_EQ(board->get<Goals>("goals").size(), 9u);
  nav2_behavior_tree::bumpNavMissionGenerationId(board);
  board->set("goals", original);
  removeAndExpect(original);
}

TEST_F(PathCheckIntegration, ReloadNewMissionEvenWithIdenticalStamp)
{
  check({2});
  removeAndExpect(board->get<Goals>("goals"));
  nav2_behavior_tree::bumpNavMissionGenerationId(board);
  board->set("goals", original);
  removeAndExpect(original);
}

TEST_F(PathCheckIntegration, GarbageInsertionDuringCheck)
{
  auto inserted = original;
  inserted.insert(inserted.begin(), original.front());
  inserted.front().pose.position.z = -1;
  inserted.front().pose.position.x = 0.8;
  for (auto & pose : inserted) {
    pose.header.stamp.sec++;
  }
  checker->before_write = [this, inserted]() {board->set("goals", inserted);};
  check({2});
  removeAndExpect(inserted);
}

TEST_F(PathCheckIntegration, TwoChecksBeforeRemove)
{
  check({3});
  check({1});
  auto expected = original;
  expected.erase(expected.begin() + 3);
  expected.erase(expected.begin() + 1);
  removeAndExpect(expected);
  EXPECT_TRUE(board->get<nav2_behavior_tree::path_check::Update>(
    nav2_behavior_tree::path_check::kUpdateKey).batches.empty());
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
