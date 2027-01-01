#include "changle_fsm_cpp/states/perception_states.hpp"

#include <algorithm>
#include <functional>
#include <vector>

#include "changle_fsm_cpp/constants.hpp"
#include "changle_fsm_cpp/states/safety_states.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "yasmin/logs.hpp"
#include "yasmin_ros/basic_outcomes.hpp"

namespace changle_fsm {

// =============================================================================
// SelectNextVineState
// =============================================================================
SelectNextVineState::SelectNextVineState()
    : yasmin::State({outcomes::kVineSelected, outcomes::kGoDeposit, outcomes::kAllVinesDone}) {
  this->set_description(
      "Select next pending vine slot (1..5) and guard against 300s endgame clock.");
  this->add_input_key(bb_keys::kPendingVines, "Remaining unharvested vine IDs");
  this->add_input_key(bb_keys::kCarryingVines, "Currently carried coiled vine IDs");
  this->add_output_key(bb_keys::kCurrentVineId, "Selected vine ID for this cycle");
  this->add_output_key(bb_keys::kDetectMode, "Default hanging-bar vision mode");
}

std::string SelectNextVineState::execute(yasmin::Blackboard::SharedPtr blackboard) {
  const auto cfg = blackboard->get<FieldConfig>(bb_keys::kFieldConfig);
  const auto pending = blackboard->get<std::vector<int>>(bb_keys::kPendingVines);
  const auto carrying = blackboard->get<std::vector<int>>(bb_keys::kCarryingVines);
  const double remaining = compute_remaining_match_sec(blackboard);

  if (pending.empty()) {
    if (!carrying.empty()) {
      YASMIN_LOG_INFO(
          "[SELECT_VINE] No pending vines left; depositing %zu carried vine(s).",
          carrying.size());
      return outcomes::kGoDeposit;
    }
    YASMIN_LOG_INFO("[SELECT_VINE] All 5 team vines processed!");
    return outcomes::kAllVinesDone;
  }

  const double min_needed = cfg.min_harvest_cycle_sec + cfg.endgame_return_reserve_sec;
  if (remaining < min_needed) {
    if (!carrying.empty() && remaining >= cfg.min_deposit_trip_sec) {
      YASMIN_LOG_WARN(
          "[SELECT_VINE] Low time (%.1fs); aborting new harvest to deposit %zu vine(s).",
          remaining, carrying.size());
      return outcomes::kGoDeposit;
    }
    YASMIN_LOG_WARN(
        "[SELECT_VINE] Low time (%.1fs); switching directly to return-to-start.", remaining);
    return outcomes::kAllVinesDone;
  }

  const int next_id = pending.front();
  blackboard->set<int>(bb_keys::kCurrentVineId, next_id);
  blackboard->set<uint8_t>(
      bb_keys::kDetectMode, changle_fsm_interfaces::srv::DetectVine::Request::MODE_HANGING_BAR);
  blackboard->set<int>(bb_keys::kDetectRetryCount, 0);
  blackboard->set<int>(bb_keys::kClampRetryCount, 0);
  blackboard->set<int>(bb_keys::kDropRecoveryCount, 0);

  YASMIN_LOG_INFO(
      "[SELECT_VINE] Selected vine #%d | pending=%zu | carrying=%zu | remaining=%.1fs",
      next_id, pending.size(), carrying.size(), remaining);
  return outcomes::kVineSelected;
}

// =============================================================================
// DetectVineServiceState
// =============================================================================
DetectVineServiceState::DetectVineServiceState(
    const std::string &service_name,
    int wait_timeout,
    int response_timeout)
    : yasmin_ros::ServiceState<DetectVine>(
          service_name,
          std::bind(&DetectVineServiceState::create_request, this, std::placeholders::_1),
          {
              outcomes::kFound,
              outcomes::kNotFound,
              outcomes::kSkipVine,
              yasmin_ros::basic_outcomes::ABORT,
              yasmin_ros::basic_outcomes::TIMEOUT,
          },
          std::bind(
              &DetectVineServiceState::handle_response,
              this,
              std::placeholders::_1,
              std::placeholders::_2),
          nullptr,
          wait_timeout,
          response_timeout) {
  this->set_description(
      "Invoke /detect_vine service to detect hanging or ground-dropped 5mm PVC stem pose.");
  this->add_input_key(bb_keys::kCurrentVineId, "Active vine ID");
  this->add_input_key(bb_keys::kDetectMode, "0=HANGING_BAR, 1=GROUND_DROP");
  this->add_input_key(bb_keys::kTeamColor, "Team color enforcing ROI mask");
  this->add_output_key(bb_keys::kDetectedVinePose, "Detected PoseStamped of stem");
}

DetectVineServiceState::DetectVine::Request::SharedPtr DetectVineServiceState::create_request(
    yasmin::Blackboard::SharedPtr blackboard) {
  auto req = std::make_shared<DetectVine::Request>();
  req->vine_id = static_cast<uint8_t>(blackboard->get<int>(bb_keys::kCurrentVineId));
  req->search_mode = blackboard->get<uint8_t>(bb_keys::kDetectMode);
  req->team_color = blackboard->get<std::string>(bb_keys::kTeamColor);

  YASMIN_LOG_INFO(
      "[DETECT_VINE] Calling vision for vine #%u (mode=%s, team=%s)",
      static_cast<unsigned>(req->vine_id),
      req->search_mode == DetectVine::Request::MODE_GROUND_DROP ? "GROUND_DROP" : "HANGING_BAR",
      req->team_color.c_str());
  return req;
}

std::string DetectVineServiceState::handle_response(
    yasmin::Blackboard::SharedPtr blackboard,
    DetectVine::Response::SharedPtr response) {
  const auto cfg = blackboard->get<FieldConfig>(bb_keys::kFieldConfig);
  const int vine_id = blackboard->get<int>(bb_keys::kCurrentVineId);

  if (response && response->found && response->vine.stem_intact) {
    blackboard->set<geometry_msgs::msg::PoseStamped>(
        bb_keys::kDetectedVinePose, response->vine.stem_pose);
    blackboard->set<int>(bb_keys::kDetectRetryCount, 0);
    YASMIN_LOG_INFO(
        "[DETECT_VINE] Found vine #%d (conf=%.2f)", vine_id, response->vine.confidence);
    return outcomes::kFound;
  }

  const int retries = blackboard->get<int>(bb_keys::kDetectRetryCount) + 1;
  blackboard->set<int>(bb_keys::kDetectRetryCount, retries);
  YASMIN_LOG_WARN(
      "[DETECT_VINE] Vine #%d not found/intact (attempt %d/%d): %s",
      vine_id, retries, cfg.max_detect_retries,
      response ? response->message.c_str() : "null response");

  if (retries >= cfg.max_detect_retries) {
    auto pending = blackboard->get<std::vector<int>>(bb_keys::kPendingVines);
    pending.erase(std::remove(pending.begin(), pending.end(), vine_id), pending.end());
    blackboard->set<std::vector<int>>(bb_keys::kPendingVines, pending);

    auto skipped = blackboard->get<std::vector<int>>(bb_keys::kSkippedVines);
    if (std::find(skipped.begin(), skipped.end(), vine_id) == skipped.end()) {
      skipped.push_back(vine_id);
      blackboard->set<std::vector<int>>(bb_keys::kSkippedVines, skipped);
    }
    YASMIN_LOG_WARN("[DETECT_VINE] Skipping vine #%d to protect match throughput.", vine_id);
    return outcomes::kSkipVine;
  }

  return outcomes::kNotFound;
}

// =============================================================================
// EvaluatePostWindState
// =============================================================================
EvaluatePostWindState::EvaluatePostWindState()
    : yasmin::State({outcomes::kContinueHarvest, outcomes::kGoDeposit, outcomes::kReturnHome}) {
  this->set_description(
      "Evaluate carry capacity, remaining vines, and 300s clock after winding/skipping.");
  this->add_input_key(bb_keys::kPendingVines, "Remaining unharvested vines");
  this->add_input_key(bb_keys::kCarryingVines, "Currently coiled vines onboard");
}

std::string EvaluatePostWindState::execute(yasmin::Blackboard::SharedPtr blackboard) {
  const auto cfg = blackboard->get<FieldConfig>(bb_keys::kFieldConfig);
  const auto pending = blackboard->get<std::vector<int>>(bb_keys::kPendingVines);
  const auto carrying = blackboard->get<std::vector<int>>(bb_keys::kCarryingVines);
  const double remaining = compute_remaining_match_sec(blackboard);

  const std::string decision = decide_post_wind_action(
      pending, carrying, cfg.max_carry_capacity, remaining, cfg);
  YASMIN_LOG_INFO(
      "[EVAL_POST_WIND] Decision=%s | pending=%zu | carrying=%zu/%d | remaining=%.1fs",
      decision.c_str(), pending.size(), carrying.size(), cfg.max_carry_capacity, remaining);
  return decision;
}

// =============================================================================
// EvaluatePostDepositState
// =============================================================================
EvaluatePostDepositState::EvaluatePostDepositState()
    : yasmin::State({outcomes::kContinueHarvest, outcomes::kReturnHome}) {
  this->set_description(
      "Decide after deposit whether to return to planting zone or return home.");
  this->add_input_key(bb_keys::kPendingVines, "Remaining unharvested vines");
}

std::string EvaluatePostDepositState::execute(yasmin::Blackboard::SharedPtr blackboard) {
  const auto cfg = blackboard->get<FieldConfig>(bb_keys::kFieldConfig);
  const auto pending = blackboard->get<std::vector<int>>(bb_keys::kPendingVines);
  const double remaining = compute_remaining_match_sec(blackboard);

  const std::string decision = decide_post_deposit_action(pending, remaining, cfg);
  YASMIN_LOG_INFO(
      "[EVAL_POST_DEPOSIT] Decision=%s | pending=%zu | remaining=%.1fs",
      decision.c_str(), pending.size(), remaining);
  return decision;
}

}  // namespace changle_fsm
