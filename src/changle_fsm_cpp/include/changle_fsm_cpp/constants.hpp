#ifndef CHANGLE_FSM_CPP__CONSTANTS_HPP_
#define CHANGLE_FSM_CPP__CONSTANTS_HPP_

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace changle_fsm {

// =============================================================================
// Competition Physical Constants (ROBOCON 2026 《长乐未秧》 V1.0)
// =============================================================================
constexpr double kFieldLengthM = 7.00;             // 7000mm (Rule 2.1.2)
constexpr double kFieldWidthM = 4.00;              // 4000mm (Rule 2.1.2)
constexpr double kDividerYM = 2.00;                // Red/Blue planting divider centerline
constexpr double kFenceSafetyMarginM = 0.08;       // Margin from 80mm divider fence
constexpr double kStartZoneSizeM = 0.80;           // 800mm x 800mm (Rule 2.2.1)
constexpr double kCrossbarHeightM = 0.80;          // 800mm crossbar (Fig. 4)
constexpr double kDepositPlatformHeightM = 0.30;   // 300mm +/- 10mm (Rule 2.5.1)
constexpr int kTotalVinesPerTeam = 5;              // 5 vines per team (Rule 2.4.1)
constexpr double kVineLengthM = 1.20;              // 1200mm PVC vine (Rule 2.6.1)
constexpr double kMatchDurationSec = 300.0;        // 5 minutes (Rule 4.3.1)
constexpr double kPi = 3.14159265358979323846;

// Table 1 Scoring Constants (Score A max = 110 pts)
constexpr int kScoreLeaveStart = 5;
constexpr int kScoreDetachPerVine = 5;
constexpr int kScoreWindPerVine = 8;
constexpr int kScoreDepositPerVine = 7;
constexpr int kScoreReturnStart = 5;

// =============================================================================
// Unified FSM Outcomes (identical to Python implementation)
// =============================================================================
namespace outcomes {
constexpr const char *kSucceed = "succeed";
constexpr const char *kAbort = "abort";
constexpr const char *kCancel = "cancel";
constexpr const char *kTimeout = "timeout";
constexpr const char *kRetry = "retry";

constexpr const char *kStartSignal = "start_signal";
constexpr const char *kEstop = "estop";
constexpr const char *kMatchTimeup = "match_timeup";

constexpr const char *kVineSelected = "vine_selected";
constexpr const char *kAllVinesDone = "all_vines_done";
constexpr const char *kFound = "found";
constexpr const char *kNotFound = "not_found";
constexpr const char *kDropped = "dropped";
constexpr const char *kGraspMissed = "grasp_missed";
constexpr const char *kOverforce = "overforce";
constexpr const char *kSkipVine = "skip_vine";

constexpr const char *kContinueHarvest = "continue_harvest";
constexpr const char *kGoDeposit = "go_deposit";
constexpr const char *kReturnHome = "return_home";
}  // namespace outcomes

// =============================================================================
// Unified Blackboard Keys (identical to Python implementation)
// =============================================================================
namespace bb_keys {
constexpr const char *kTeamColor = "team_color";
constexpr const char *kFieldConfig = "field_config";
constexpr const char *kRetryMode = "retry_mode";
constexpr const char *kMaxCarryCapacity = "max_carry_capacity";

constexpr const char *kMatchStartTime = "match_start_time";
constexpr const char *kElapsedBeforeRetry = "elapsed_before_retry_sec";
constexpr const char *kMatchDuration = "match_duration_sec";
constexpr const char *kStopReason = "stop_reason";
constexpr const char *kEstopActive = "estop_active";
constexpr const char *kMatchStopRequested = "match_stop_requested";

constexpr const char *kLeftStartZone = "left_start_zone";
constexpr const char *kReturnedStartZone = "returned_start_zone";
constexpr const char *kPendingVines = "pending_vines";
constexpr const char *kCompletedVines = "completed_vines";
constexpr const char *kSkippedVines = "skipped_vines";
constexpr const char *kCarryingVines = "carrying_vines";
constexpr const char *kDetachedCount = "detached_count";
constexpr const char *kWoundCount = "wound_count";
constexpr const char *kDepositedCount = "deposited_count";

constexpr const char *kCurrentVineId = "current_vine_id";
constexpr const char *kTargetZone = "target_zone";
constexpr const char *kTargetPose = "target_pose";
constexpr const char *kMotionProfile = "motion_profile";
constexpr const char *kMaxSpeedMps = "max_speed_mps";
constexpr const char *kDetectMode = "detect_mode";
constexpr const char *kDetectedVinePose = "detected_vine_pose";
constexpr const char *kDetectRetryCount = "detect_retry_count";
constexpr const char *kClampRetryCount = "clamp_retry_count";
constexpr const char *kDropRecoveryCount = "drop_recovery_count";
constexpr const char *kMechanismMode = "mechanism_mode";
constexpr const char *kRobotAtPlantingSide = "robot_at_planting_side";
}  // namespace bb_keys

inline double normalize_angle(double rad) {
  while (rad > kPi) {
    rad -= 2.0 * kPi;
  }
  while (rad <= -kPi) {
    rad += 2.0 * kPi;
  }
  return rad;
}

inline double monotonic_now_sec() {
  using Clock = std::chrono::steady_clock;
  return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}

struct FieldPose {
  double x{0.0};
  double y{0.0};
  double yaw{0.0};

  FieldPose mirrored_for_blue() const {
    return FieldPose{x, kFieldWidthM - y, normalize_angle(-yaw)};
  }
};

struct FieldConfig {
  std::string team_color{"red"};
  int max_carry_capacity{1};
  double match_duration_sec{kMatchDurationSec};
  double endgame_return_reserve_sec{28.0};
  double min_harvest_cycle_sec{35.0};
  double min_deposit_trip_sec{20.0};

  double max_pull_force_n{122.0};
  double min_detach_force_n{65.0};
  double vine_length_m{kVineLengthM};
  double max_winding_torque_nm{6.5};
  int max_detect_retries{3};
  int max_clamp_retries{2};
  int max_ground_recovery_retries{2};

  double normal_speed_mps{1.20};
  double obstacle_speed_mps{0.35};
  double precision_speed_mps{0.25};
  double opponent_yield_distance_m{0.85};

  int action_wait_timeout_sec{10};
  int nav_response_timeout_sec{45};
  int manip_response_timeout_sec{25};
  int service_wait_timeout_sec{5};
  int service_response_timeout_sec{5};
  int start_signal_timeout_sec{-1};

  std::unordered_map<std::string, FieldPose> waypoints;
  std::unordered_map<int, FieldPose> vine_slots;

  static FieldConfig default_for_team(const std::string &color_in) {
    std::string color = color_in;
    std::transform(color.begin(), color.end(), color.begin(), ::tolower);
    if (color != "red" && color != "blue") {
      throw std::invalid_argument("Invalid team_color: " + color_in);
    }

    FieldConfig cfg;
    cfg.team_color = color;

    std::unordered_map<std::string, FieldPose> red_wp{
        {"start_zone_center", {6.60, 0.40, kPi}},
        {"leave_start_exit", {5.95, 0.55, kPi}},
        {"obstacle_entry_from_start", {5.90, 0.55, kPi}},
        {"obstacle_exit_to_plant", {5.15, 0.55, kPi}},
        {"obstacle_entry_from_plant", {5.15, 0.55, 0.0}},
        {"obstacle_exit_to_start", {5.95, 0.55, 0.0}},
        {"deposit_approach", {1.35, 0.55, kPi}},
        {"deposit_box_pose", {1.02, 0.42, kPi}},
        {"return_start_touch", {6.45, 0.45, 0.0}},
    };

    std::unordered_map<int, FieldPose> red_vines{
        {1, {4.85, 0.88, kPi / 2.0}},
        {2, {4.15, 0.88, kPi / 2.0}},
        {3, {3.45, 0.88, kPi / 2.0}},
        {4, {2.75, 0.88, kPi / 2.0}},
        {5, {2.05, 0.88, kPi / 2.0}},
    };

    if (color == "blue") {
      for (const auto &kv : red_wp) {
        cfg.waypoints[kv.first] = kv.second.mirrored_for_blue();
      }
      for (const auto &kv : red_vines) {
        cfg.vine_slots[kv.first] = kv.second.mirrored_for_blue();
      }
    } else {
      cfg.waypoints = std::move(red_wp);
      cfg.vine_slots = std::move(red_vines);
    }

    return cfg;
  }

  FieldPose get_waypoint(const std::string &name) const {
    auto it = waypoints.find(name);
    if (it == waypoints.end()) {
      throw std::out_of_range("Unknown waypoint: " + name);
    }
    return it->second;
  }

  FieldPose get_vine_pose(int vine_id) const {
    auto it = vine_slots.find(vine_id);
    if (it == vine_slots.end()) {
      throw std::out_of_range("Invalid vine_id: " + std::to_string(vine_id));
    }
    return it->second;
  }

  bool is_pose_within_team_fence(const FieldPose &pose) const {
    if (pose.x < 0.0 || pose.x > kFieldLengthM || pose.y < 0.0 || pose.y > kFieldWidthM) {
      return false;
    }
    if (pose.x >= 1.40 && pose.x <= 5.80) {
      if (team_color == "red" && pose.y > (kDividerYM - kFenceSafetyMarginM)) {
        return false;
      }
      if (team_color == "blue" && pose.y < (kDividerYM + kFenceSafetyMarginM)) {
        return false;
      }
    }
    return true;
  }
};

inline std::vector<int> build_pending_vines(const std::vector<int> &completed_vines) {
  std::unordered_set<int> done;
  for (int v : completed_vines) {
    if (v >= 1 && v <= kTotalVinesPerTeam) {
      done.insert(v);
    }
  }
  std::vector<int> pending;
  for (int vid = 1; vid <= kTotalVinesPerTeam; ++vid) {
    if (done.find(vid) == done.end()) {
      pending.push_back(vid);
    }
  }
  return pending;
}

inline int estimate_score_a(
    bool left_start_zone,
    int detached_count,
    int wound_count,
    int deposited_count,
    bool returned_start_zone) {
  int score = 0;
  if (left_start_zone) {
    score += kScoreLeaveStart;
  }
  score += std::min(detached_count, kTotalVinesPerTeam) * kScoreDetachPerVine;
  score += std::min(wound_count, kTotalVinesPerTeam) * kScoreWindPerVine;
  score += std::min(deposited_count, kTotalVinesPerTeam) * kScoreDepositPerVine;
  if (returned_start_zone) {
    score += kScoreReturnStart;
  }
  return score;
}

inline std::string decide_post_wind_action(
    const std::vector<int> &pending_vines,
    const std::vector<int> &carrying_vines,
    int max_carry_capacity,
    double remaining_sec,
    const FieldConfig &cfg) {
  const int carrying = static_cast<int>(carrying_vines.size());
  const bool has_pending = !pending_vines.empty();
  const int capacity = std::clamp(max_carry_capacity, 1, kTotalVinesPerTeam);

  if (carrying >= capacity) {
    return (remaining_sec >= cfg.min_deposit_trip_sec)
               ? outcomes::kGoDeposit
               : outcomes::kReturnHome;
  }

  if (carrying > 0) {
    if (!has_pending) {
      return (remaining_sec >= cfg.min_deposit_trip_sec)
                 ? outcomes::kGoDeposit
                 : outcomes::kReturnHome;
    }
    const double needed =
        cfg.min_harvest_cycle_sec + cfg.min_deposit_trip_sec + cfg.endgame_return_reserve_sec;
    if (remaining_sec < needed) {
      return (remaining_sec >= cfg.min_deposit_trip_sec)
                 ? outcomes::kGoDeposit
                 : outcomes::kReturnHome;
    }
    return outcomes::kContinueHarvest;
  }

  if (!has_pending) {
    return outcomes::kReturnHome;
  }

  const double needed_new = cfg.min_harvest_cycle_sec + cfg.endgame_return_reserve_sec;
  if (remaining_sec < needed_new) {
    return outcomes::kReturnHome;
  }
  return outcomes::kContinueHarvest;
}

inline std::string decide_post_deposit_action(
    const std::vector<int> &pending_vines,
    double remaining_sec,
    const FieldConfig &cfg) {
  if (pending_vines.empty()) {
    return outcomes::kReturnHome;
  }
  const double needed =
      cfg.min_harvest_cycle_sec + cfg.min_deposit_trip_sec + cfg.endgame_return_reserve_sec;
  if (remaining_sec < needed) {
    return outcomes::kReturnHome;
  }
  return outcomes::kContinueHarvest;
}

}  // namespace changle_fsm

#endif  // CHANGLE_FSM_CPP__CONSTANTS_HPP_
