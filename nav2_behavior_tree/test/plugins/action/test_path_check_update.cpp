// Copyright (c) 2026 Capella
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>
#include <initializer_list>

#include "nav2_behavior_tree/path_check_update.hpp"

namespace
{
using namespace nav2_behavior_tree::path_check;

Goals goals(std::initializer_list<int> ids)
{
  Goals out;
  for (const int id : ids) {
    auto & p = out.emplace_back();
    p.header.frame_id = "map";
    p.pose.position.z = id;  // Deliberately identical XY and orientation.
  }
  return out;
}

void checkDiff(const Goals & request, const Goals & result, Goals live, const Goals & expected)
{
  Batch removed;
  ASSERT_TRUE(diff(request, result, live, 5.5, removed));
  ASSERT_TRUE(applyRemovals(live, removed));
  EXPECT_EQ(live, expected);
}

TEST(PathCheckUpdate, NoOccupancyPreservesMixedQueue)
{
  const auto request = goals({0, -1, -1, 3});
  checkDiff(request, request, request, request);
}

TEST(PathCheckUpdate, AllOccupiedIncludingGarbage)
{
  const auto request = goals({-1, -1, 2, 3});
  checkDiff(request, {}, request, {});
  checkDiff(request, {}, goals({3}), {});
}

TEST(PathCheckUpdate, OnlySurvivorPassedDuringCheck)
{
  const auto request = goals({0, -1, 2});
  checkDiff(request, goals({0}), goals({-1, 2}), {});
}

TEST(PathCheckUpdate, SingleHead)
{
  const auto request = goals({0, 1, 2, 3});
  checkDiff(request, goals({1, 2, 3}), request, goals({1, 2, 3}));
}

TEST(PathCheckUpdate, SeparatedIncludingTail)
{
  const auto request = goals({0, 1, 2, 3, 4});
  checkDiff(request, goals({0, 2, 3}), request, goals({0, 2, 3}));
}

TEST(PathCheckUpdate, Consecutive)
{
  const auto request = goals({0, 1, 2, 3, 4, 5});
  checkDiff(request, goals({0, 4, 5}), request, goals({0, 4, 5}));
}

TEST(PathCheckUpdate, PassedPrefixAndDelayedResult)
{
  const auto request = goals({0, 1, 2, 3, 4, 5});
  checkDiff(request, goals({1, 2, 4, 5}), goals({2, 3, 4, 5}), goals({2, 4, 5}));
  checkDiff(request, request, goals({4, 5}), goals({4, 5}));
}

TEST(PathCheckUpdate, OnlyOneOfRepeatedGarbagePoses)
{
  const auto request = goals({-1, 0, -1, -1, 1});
  checkDiff(request, goals({-1, 0, -1, 1}), request, goals({-1, 0, -1, 1}));
}

TEST(PathCheckUpdate, RejectChangedQueueOrReorderedResult)
{
  const auto request = goals({0, 1, 2});
  Batch batch;
  EXPECT_FALSE(diff(request, goals({0, 2}), goals({-1, 1, 2}), 5.5, batch));
  EXPECT_FALSE(diff(request, goals({2, 1}), request, 5.5, batch));
}

TEST(PathCheckUpdate, MismatchedDeletionDoesNotPartiallyMutate)
{
  auto live = goals({0, 1, 2});
  const Batch removed{{0, live[0]}, {1, live[2]}};
  EXPECT_FALSE(applyRemovals(live, removed));
  EXPECT_EQ(live, goals({0, 1, 2}));
}

TEST(PathCheckUpdate, FullScanAllowsRemovalBeyondOneKilometer)
{
  auto request = goals({0, 1, 2, 3});
  request[1].pose.position.x = 1100;
  Batch batch;
  const Goals result{request[0], request[1], request[3]};
  ASSERT_TRUE(diff(request, result, request, -1.0, batch));
  ASSERT_EQ(batch.size(), 1u);
  EXPECT_EQ(batch.front().index, 2u);
  EXPECT_FALSE(diff(request, result, request, 1000.0, batch));
  EXPECT_FALSE(diff(request, goals({3, 2}), request, -1.0, batch));
}

TEST(PathCheckUpdate, RejectTruncatedUncheckedSuffix)
{
  auto request = goals({0, 1, 2, 3, 4});
  for (size_t i = 0; i < request.size(); ++i) {
    request[i].pose.position.x = i;
  }
  Batch batch;
  const Goals truncated{request[0], request[2]};
  EXPECT_FALSE(diff(request, truncated, request, 1.5, batch));
  const Goals valid{request[0], request[2], request[3], request[4]};
  ASSERT_TRUE(diff(request, valid, request, 1.5, batch));
  ASSERT_EQ(batch.size(), 1u);
  EXPECT_EQ(batch.front().index, 1u);
}

TEST(PathCheckUpdate, MissionAndStampMustBothMatch)
{
  auto live = goals({0, 1, 2});
  Update update{7, live.back().header.stamp, {}};
  EXPECT_TRUE(update.matches(7, live));
  EXPECT_FALSE(update.matches(8, live));
  live.back().header.stamp.sec++;
  EXPECT_FALSE(update.matches(7, live));
}
}  // namespace
