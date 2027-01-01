#include "changle_fsm_cpp/constants.hpp"

#include <cmath>
#include <iostream>
#include <vector>

#ifdef STANDALONE_TEST
#include <cassert>
#define CHECK_TRUE(cond) assert(cond)
#define CHECK_FALSE(cond) assert(!(cond))
#define CHECK_EQ(a, b) assert((a) == (b))
#define CHECK_NEAR(a, b, tol) assert(std::abs((a) - (b)) <= (tol))
#else
#include <gtest/gtest.h>
#define CHECK_TRUE(cond) EXPECT_TRUE(cond)
#define CHECK_FALSE(cond) EXPECT_FALSE(cond)
#define CHECK_EQ(a, b) EXPECT_EQ((a), (b))
#define CHECK_NEAR(a, b, tol) EXPECT_NEAR((a), (b), (tol))
#endif

using namespace changle_fsm;

static void run_mirroring_and_fence_checks() {
  const auto red = FieldConfig::default_for_team("red");
  const auto blue = FieldConfig::default_for_team("blue");

  for (const auto &kv : red.waypoints) {
    CHECK_TRUE(red.is_pose_within_team_fence(kv.second));
  }
  for (const auto &kv : blue.waypoints) {
    CHECK_TRUE(blue.is_pose_within_team_fence(kv.second));
  }

  for (int vid = 1; vid <= kTotalVinesPerTeam; ++vid) {
    const auto rp = red.get_vine_pose(vid);
    const auto bp = blue.get_vine_pose(vid);
    CHECK_NEAR(rp.x, bp.x, 1e-4);
    CHECK_NEAR(rp.y + bp.y, kFieldWidthM, 1e-4);
    CHECK_NEAR(rp.yaw, kPi / 2.0, 1e-4);
    CHECK_NEAR(bp.yaw, -kPi / 2.0, 1e-4);
  }

  // Electronic fence protection (Rule 2.1.4 / 4.6.1(5))
  CHECK_FALSE(red.is_pose_within_team_fence(FieldPose{3.45, 2.20, 0.0}));
  CHECK_FALSE(blue.is_pose_within_team_fence(FieldPose{3.45, 1.80, 0.0}));
}

static void run_retry_and_score_checks() {
  CHECK_EQ(build_pending_vines({}), (std::vector<int>{1, 2, 3, 4, 5}));
  CHECK_EQ(build_pending_vines({1, 2}), (std::vector<int>{3, 4, 5}));
  CHECK_EQ(build_pending_vines({1, 3, 5}), (std::vector<int>{2, 4}));
  CHECK_EQ(build_pending_vines({1, 2, 3, 4, 5}), (std::vector<int>{}));

  CHECK_EQ(estimate_score_a(true, 5, 5, 5, true), 110);
  CHECK_EQ(estimate_score_a(true, 2, 2, 2, false), 45);
  CHECK_EQ(estimate_score_a(true, 3, 2, 2, false), 50);
}

static void run_strategy_checks() {
  const auto cfg = FieldConfig::default_for_team("red");

  CHECK_EQ(
      decide_post_wind_action({2, 3, 4, 5}, {1}, 1, 240.0, cfg),
      std::string(outcomes::kGoDeposit));
  CHECK_EQ(
      decide_post_wind_action({2, 3, 4, 5}, {1}, 2, 240.0, cfg),
      std::string(outcomes::kContinueHarvest));
  CHECK_EQ(
      decide_post_wind_action({3, 4, 5}, {1, 2}, 2, 200.0, cfg),
      std::string(outcomes::kGoDeposit));
  CHECK_EQ(
      decide_post_wind_action({3, 4, 5}, {1}, 2, 50.0, cfg),
      std::string(outcomes::kGoDeposit));
  CHECK_EQ(
      decide_post_wind_action({3, 4, 5}, {1}, 2, 15.0, cfg),
      std::string(outcomes::kReturnHome));
  CHECK_EQ(
      decide_post_wind_action({}, {}, 1, 120.0, cfg),
      std::string(outcomes::kReturnHome));

  CHECK_EQ(
      decide_post_deposit_action({4, 5}, 150.0, cfg),
      std::string(outcomes::kContinueHarvest));
  CHECK_EQ(
      decide_post_deposit_action({}, 150.0, cfg),
      std::string(outcomes::kReturnHome));
  CHECK_EQ(
      decide_post_deposit_action({5}, 60.0, cfg),
      std::string(outcomes::kReturnHome));
}

#ifdef STANDALONE_TEST
int main() {
  run_mirroring_and_fence_checks();
  run_retry_and_score_checks();
  run_strategy_checks();
  std::cout << "[PASS] All C++17 changle_fsm_cpp domain logic tests succeeded!\n";
  return 0;
}
#else
TEST(ChangleDomainLogic, RedBlueMirroringAndFence) { run_mirroring_and_fence_checks(); }
TEST(ChangleDomainLogic, RetryAndScoreA) { run_retry_and_score_checks(); }
TEST(ChangleDomainLogic, HarvestAndEndgameStrategy) { run_strategy_checks(); }
#endif
