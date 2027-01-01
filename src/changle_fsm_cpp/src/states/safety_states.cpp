#include "changle_fsm_cpp/states/safety_states.hpp"

#include <algorithm>
#include <functional>
#include <vector>

#include "changle_fsm_cpp/constants.hpp"
#include "yasmin/logs.hpp"

namespace changle_fsm {

double compute_remaining_match_sec(const yasmin::Blackboard::SharedPtr &blackboard) {
  const double duration = blackboard->get<double>(bb_keys::kMatchDuration);
  const double elapsed_before = blackboard->get<double>(bb_keys::kElapsedBeforeRetry);
  double live_elapsed = 0.0;
  if (blackboard->contains(bb_keys::kMatchStartTime)) {
    const double start_ts = blackboard->get<double>(bb_keys::kMatchStartTime);
    if (start_ts > 0.0) {
      live_elapsed = monotonic_now_sec() - start_ts;
    }
  }
  return std::max(0.0, duration - (elapsed_before + live_elapsed));
}

// =============================================================================
// PreCheckState
// =============================================================================
PreCheckState::PreCheckState()
    : yasmin::State({outcomes::kSucceed, outcomes::kAbort, outcomes::kEstop}) {
  this->set_description(
      "Pre-match self-check: validate config, team fence mirroring, safety flags, and retry mask.");
  this->add_input_key(bb_keys::kFieldConfig, "Team-mirrored FieldConfig struct");
  this->add_input_key(bb_keys::kCompletedVines, "Vine IDs deposited prior to retry");
  this->add_output_key(bb_keys::kPendingVines, "Ordered remaining vine IDs (1..5)");
  this->add_output_key(bb_keys::kCarryingVines, "Reset carried vines per Rule 4.4.2");
}

std::string PreCheckState::execute(yasmin::Blackboard::SharedPtr blackboard) {
  YASMIN_LOG_INFO("[PRE_CHECK] Running ROBOCON 长乐未秧 C++ pre-match diagnostics...");

  if (this->is_canceled() ||
      (blackboard->contains(bb_keys::kEstopActive) &&
       blackboard->get<bool>(bb_keys::kEstopActive))) {
    YASMIN_LOG_WARN("[PRE_CHECK] E-Stop active during pre-check!");
    blackboard->set<std::string>(bb_keys::kStopReason, "ESTOP");
    return outcomes::kEstop;
  }

  const auto cfg = blackboard->get<FieldConfig>(bb_keys::kFieldConfig);
  if (cfg.team_color != "red" && cfg.team_color != "blue") {
    YASMIN_LOG_ERROR("[PRE_CHECK] Invalid team_color: %s", cfg.team_color.c_str());
    return outcomes::kAbort;
  }

  // Enforce electronic fence on all configured waypoints (Rule 2.1.4 / 4.6.1(5))
  for (const auto &kv : cfg.waypoints) {
    if (!cfg.is_pose_within_team_fence(kv.second)) {
      YASMIN_LOG_ERROR(
          "[PRE_CHECK] Waypoint '%s' (%.2f, %.2f) violates team electronic fence!",
          kv.first.c_str(), kv.second.x, kv.second.y);
      return outcomes::kAbort;
    }
  }

  const auto completed = blackboard->get<std::vector<int>>(bb_keys::kCompletedVines);
  const auto pending = build_pending_vines(completed);

  // Per Rule 4.4.2, un-deposited vines carried during a retry are forfeited
  blackboard->set<std::vector<int>>(bb_keys::kPendingVines, pending);
  blackboard->set<std::vector<int>>(bb_keys::kCarryingVines, {});
  blackboard->set<std::vector<int>>(bb_keys::kSkippedVines, {});
  blackboard->set<int>(bb_keys::kCurrentVineId, 0);
  blackboard->set<int>(bb_keys::kDetectRetryCount, 0);
  blackboard->set<int>(bb_keys::kClampRetryCount, 0);
  blackboard->set<int>(bb_keys::kDropRecoveryCount, 0);
  blackboard->set<bool>(bb_keys::kRobotAtPlantingSide, false);
  blackboard->set<bool>(bb_keys::kReturnedStartZone, false);
  blackboard->set<std::string>(bb_keys::kStopReason, "");

  if (blackboard->get<bool>(bb_keys::kRetryMode)) {
    YASMIN_LOG_INFO(
        "[PRE_CHECK] RETRY MODE active (Rule 4.4) | completed=%zu | pending=%zu | elapsed=%.1fs",
        completed.size(), pending.size(),
        blackboard->get<double>(bb_keys::kElapsedBeforeRetry));
  } else {
    blackboard->set<bool>(bb_keys::kLeftStartZone, false);
    blackboard->set<int>(bb_keys::kDetachedCount, 0);
    blackboard->set<int>(bb_keys::kWoundCount, 0);
    blackboard->set<int>(bb_keys::kDepositedCount, 0);
    YASMIN_LOG_INFO(
        "[PRE_CHECK] NORMAL MODE ready | team=%s | capacity=%d | pending=%zu",
        cfg.team_color.c_str(), cfg.max_carry_capacity, pending.size());
  }

  return outcomes::kSucceed;
}

// =============================================================================
// WaitStartMonitorState
// =============================================================================
WaitStartMonitorState::WaitStartMonitorState(int timeout)
    : yasmin_ros::MonitorState<std_msgs::msg::Bool>(
          "/match/start",
          {outcomes::kStartSignal, outcomes::kRetry},
          std::bind(
              &WaitStartMonitorState::monitor_handler,
              this,
              std::placeholders::_1,
              std::placeholders::_2),
          10,
          10,
          timeout) {
  this->set_description(
      "Await referee start command on /match/start before autonomous launch (Rule 4.2.1).");
  this->add_output_key(bb_keys::kMatchStartTime, "Monotonic start timestamp in seconds");
}

std::string WaitStartMonitorState::monitor_handler(
    yasmin::Blackboard::SharedPtr blackboard,
    std_msgs::msg::Bool::SharedPtr msg) {
  if (msg && msg->data) {
    blackboard->set<double>(bb_keys::kMatchStartTime, monotonic_now_sec());
    YASMIN_LOG_INFO("[WAIT_START] Referee START command received! Launching autonomous match.");
    return outcomes::kStartSignal;
  }
  return outcomes::kRetry;
}

// =============================================================================
// EmergencyStopVelocityState
// =============================================================================
EmergencyStopVelocityState::EmergencyStopVelocityState()
    : yasmin_ros::PublisherState<geometry_msgs::msg::Twist>(
          "/cmd_vel",
          std::bind(
              &EmergencyStopVelocityState::create_zero_twist,
              this,
              std::placeholders::_1),
          10) {
  this->set_description("Publish zero Twist velocity to /cmd_vel for immediate chassis halt.");
}

geometry_msgs::msg::Twist EmergencyStopVelocityState::create_zero_twist(
    yasmin::Blackboard::SharedPtr blackboard) {
  std::string reason = "STOP";
  if (blackboard->contains(bb_keys::kStopReason)) {
    reason = blackboard->get<std::string>(bb_keys::kStopReason);
  }
  YASMIN_LOG_WARN("[STOP_CHASSIS] Publishing zero velocity (reason=%s)", reason.c_str());
  return geometry_msgs::msg::Twist{};
}

// =============================================================================
// MatchSummaryState
// =============================================================================
MatchSummaryState::MatchSummaryState(const std::string &final_outcome)
    : yasmin::State({final_outcome}), final_outcome_(final_outcome) {
  this->set_description("Log final ROBOCON 长乐未秧 match summary and estimated Score A.");
}

std::string MatchSummaryState::execute(yasmin::Blackboard::SharedPtr blackboard) {
  const bool left_start = blackboard->get<bool>(bb_keys::kLeftStartZone);
  const int detached = blackboard->get<int>(bb_keys::kDetachedCount);
  const int wound = blackboard->get<int>(bb_keys::kWoundCount);
  const int deposited = blackboard->get<int>(bb_keys::kDepositedCount);
  const bool returned = blackboard->get<bool>(bb_keys::kReturnedStartZone);
  const double remaining = compute_remaining_match_sec(blackboard);
  const std::string team = blackboard->get<std::string>(bb_keys::kTeamColor);
  const std::string reason = blackboard->contains(bb_keys::kStopReason)
                                 ? blackboard->get<std::string>(bb_keys::kStopReason)
                                 : "COMPLETED";

  const int score_a = estimate_score_a(left_start, detached, wound, deposited, returned);
  YASMIN_LOG_INFO(
      "\n========================================================\n"
      "  ROBOCON 长乐未秧 C++ MATCH SUMMARY (reason=%s)\n"
      "  Team          : %s\n"
      "  Left Start    : %s (+%d)\n"
      "  Detached      : %d/5 (+%d)\n"
      "  Wound         : %d/5 (+%d)\n"
      "  Deposited     : %d/5 (+%d)\n"
      "  Returned Start: %s (+%d)\n"
      "  Remaining Time: %.1fs\n"
      "  Estimated A   : %d / 110 pts\n"
      "========================================================",
      reason.c_str(), team.c_str(),
      left_start ? "YES" : "NO", left_start ? kScoreLeaveStart : 0,
      detached, std::min(detached, kTotalVinesPerTeam) * kScoreDetachPerVine,
      wound, std::min(wound, kTotalVinesPerTeam) * kScoreWindPerVine,
      deposited, std::min(deposited, kTotalVinesPerTeam) * kScoreDepositPerVine,
      returned ? "YES" : "NO", returned ? kScoreReturnStart : 0,
      remaining, score_a);

  return final_outcome_;
}

}  // namespace changle_fsm
