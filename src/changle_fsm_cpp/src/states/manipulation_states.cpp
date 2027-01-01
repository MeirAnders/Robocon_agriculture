#include "changle_fsm_cpp/states/manipulation_states.hpp"

#include <algorithm>
#include <functional>
#include <vector>

#include "changle_fsm_cpp/constants.hpp"
#include "changle_fsm_cpp/states/navigation_states.hpp"
#include "changle_fsm_interfaces/srv/detect_vine.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "yasmin/logs.hpp"
#include "yasmin_ros/basic_outcomes.hpp"

namespace changle_fsm {

// =============================================================================
// SetMechanismModeServiceState
// =============================================================================
SetMechanismModeServiceState::SetMechanismModeServiceState(
    uint8_t target_mode,
    float target_height_m,
    const std::string &service_name,
    int wait_timeout,
    int response_timeout)
    : yasmin_ros::ServiceState<SetMechanismMode>(
          service_name,
          std::bind(&SetMechanismModeServiceState::create_request, this, std::placeholders::_1),
          {
              yasmin_ros::basic_outcomes::SUCCEED,
              yasmin_ros::basic_outcomes::ABORT,
              yasmin_ros::basic_outcomes::TIMEOUT,
          },
          std::bind(
              &SetMechanismModeServiceState::handle_response,
              this,
              std::placeholders::_1,
              std::placeholders::_2),
          nullptr,
          wait_timeout,
          response_timeout),
      target_mode_(target_mode),
      target_height_m_(target_height_m) {
  this->set_description(
      "Switch mechanism envelope mode (STOWED<=800mm, DEPLOYED<=1200mm, PREALIGN, DEPOSIT, SAFE_STOP).");
  this->add_output_key(bb_keys::kMechanismMode, "Confirmed active mechanism mode");
}

SetMechanismModeServiceState::SetMechanismMode::Request::SharedPtr
SetMechanismModeServiceState::create_request(yasmin::Blackboard::SharedPtr /*blackboard*/) {
  auto req = std::make_shared<SetMechanismMode::Request>();
  req->target_mode = target_mode_;
  req->target_height_m = target_height_m_;
  YASMIN_LOG_INFO(
      "[MECHANISM] Requesting mode=%u, height=%.2fm",
      static_cast<unsigned>(req->target_mode), req->target_height_m);
  return req;
}

std::string SetMechanismModeServiceState::handle_response(
    yasmin::Blackboard::SharedPtr blackboard,
    SetMechanismMode::Response::SharedPtr response) {
  if (response && response->success && response->within_size_limit) {
    blackboard->set<uint8_t>(bb_keys::kMechanismMode, response->current_mode);
    YASMIN_LOG_INFO(
        "[MECHANISM] Mode %u confirmed within size limit.",
        static_cast<unsigned>(response->current_mode));
    return yasmin_ros::basic_outcomes::SUCCEED;
  }
  YASMIN_LOG_ERROR(
      "[MECHANISM] Mode switch failed: %s",
      response ? response->message.c_str() : "null response");
  return yasmin_ros::basic_outcomes::ABORT;
}

// =============================================================================
// ClampAndDetachActionState
// =============================================================================
ClampAndDetachActionState::ClampAndDetachActionState(
    bool is_ground_recovery,
    const std::string &action_name,
    int wait_timeout,
    int response_timeout)
    : yasmin_ros::ActionState<ClampAndDetachVine>(
          action_name,
          std::bind(&ClampAndDetachActionState::create_goal, this, std::placeholders::_1),
          {
              yasmin_ros::basic_outcomes::SUCCEED,
              outcomes::kDropped,
              outcomes::kGraspMissed,
              outcomes::kOverforce,
              outcomes::kSkipVine,
              yasmin_ros::basic_outcomes::ABORT,
              yasmin_ros::basic_outcomes::CANCEL,
              yasmin_ros::basic_outcomes::TIMEOUT,
          },
          std::bind(
              &ClampAndDetachActionState::handle_result,
              this,
              std::placeholders::_1,
              std::placeholders::_2),
          std::bind(
              &ClampAndDetachActionState::handle_feedback,
              this,
              std::placeholders::_1,
              std::placeholders::_2),
          nullptr,
          wait_timeout,
          response_timeout),
      is_ground_recovery_(is_ground_recovery) {
  this->set_description(
      "Force-controlled clamp & Velcro detachment (70-110N peel, anti-tear protection).");
  this->add_input_key(bb_keys::kCurrentVineId, "Active vine ID (1..5)");
  this->add_input_key(bb_keys::kDetectedVinePose, "Vision PoseStamped of target stem");
  this->add_output_key(bb_keys::kDetachedCount, "Incremented upon clean detachment");
}

ClampAndDetachActionState::ClampAndDetachVine::Goal ClampAndDetachActionState::create_goal(
    yasmin::Blackboard::SharedPtr blackboard) {
  const auto cfg = blackboard->get<FieldConfig>(bb_keys::kFieldConfig);
  ClampAndDetachVine::Goal goal;
  goal.vine_id = static_cast<uint8_t>(blackboard->get<int>(bb_keys::kCurrentVineId));
  goal.is_ground_recovery = is_ground_recovery_;
  goal.grasp_pose = blackboard->get<geometry_msgs::msg::PoseStamped>(bb_keys::kDetectedVinePose);
  goal.max_pull_force_n = static_cast<float>(cfg.max_pull_force_n);
  goal.min_detach_force_n = static_cast<float>(cfg.min_detach_force_n);

  YASMIN_LOG_INFO(
      "[CLAMP_DETACH] Starting clamp for vine #%u (ground_recovery=%s, F_max=%.1fN)",
      static_cast<unsigned>(goal.vine_id),
      goal.is_ground_recovery ? "true" : "false",
      goal.max_pull_force_n);
  return goal;
}

void ClampAndDetachActionState::handle_feedback(
    yasmin::Blackboard::SharedPtr /*blackboard*/,
    std::shared_ptr<const ClampAndDetachVine::Feedback> feedback) {
  if (!feedback) {
    return;
  }
  YASMIN_LOG_DEBUG(
      "[CLAMP_DETACH] stage=%s, force=%.1fN, closed=%s",
      feedback->stage.c_str(),
      feedback->current_force_n,
      feedback->gripper_closed ? "true" : "false");
}

void ClampAndDetachActionState::skip_current_vine(
    yasmin::Blackboard::SharedPtr blackboard, int vine_id) {
  auto pending = blackboard->get<std::vector<int>>(bb_keys::kPendingVines);
  pending.erase(std::remove(pending.begin(), pending.end(), vine_id), pending.end());
  blackboard->set<std::vector<int>>(bb_keys::kPendingVines, pending);

  auto skipped = blackboard->get<std::vector<int>>(bb_keys::kSkippedVines);
  if (std::find(skipped.begin(), skipped.end(), vine_id) == skipped.end()) {
    skipped.push_back(vine_id);
    blackboard->set<std::vector<int>>(bb_keys::kSkippedVines, skipped);
  }
}

std::string ClampAndDetachActionState::handle_result(
    yasmin::Blackboard::SharedPtr blackboard,
    ClampAndDetachVine::Result::SharedPtr result) {
  const auto cfg = blackboard->get<FieldConfig>(bb_keys::kFieldConfig);
  const int vine_id = blackboard->get<int>(bb_keys::kCurrentVineId);

  if (!result) {
    return yasmin_ros::basic_outcomes::ABORT;
  }

  if (result->result_code == ClampAndDetachVine::Result::RESULT_DETACHED && result->holding_vine) {
    const int count = blackboard->get<int>(bb_keys::kDetachedCount) + 1;
    blackboard->set<int>(bb_keys::kDetachedCount, count);
    YASMIN_LOG_INFO(
        "[CLAMP_DETACH] Vine #%d cleanly detached (F_peak=%.1fN, +5 pts)!",
        vine_id, result->peak_pull_force_n);
    return yasmin_ros::basic_outcomes::SUCCEED;
  }

  if (result->result_code == ClampAndDetachVine::Result::RESULT_DROPPED) {
    YASMIN_LOG_WARN(
        "[CLAMP_DETACH] Vine #%d dropped on floor -> entering Rule 4.3.3 ground recovery.",
        vine_id);
    return outcomes::kDropped;
  }

  if (result->result_code == ClampAndDetachVine::Result::RESULT_OVERFORCE_ABORT) {
    YASMIN_LOG_ERROR(
        "[CLAMP_DETACH] Over-force (%.1fN) aborted to prevent tearing vine #%d!",
        result->peak_pull_force_n, vine_id);
    skip_current_vine(blackboard, vine_id);
    return outcomes::kOverforce;
  }

  if (result->result_code == ClampAndDetachVine::Result::RESULT_GRASP_MISSED) {
    const int retries = blackboard->get<int>(bb_keys::kClampRetryCount) + 1;
    blackboard->set<int>(bb_keys::kClampRetryCount, retries);
    YASMIN_LOG_WARN(
        "[CLAMP_DETACH] Grasp missed vine #%d (retry %d/%d)",
        vine_id, retries, cfg.max_clamp_retries);
    if (retries >= cfg.max_clamp_retries) {
      skip_current_vine(blackboard, vine_id);
      return outcomes::kSkipVine;
    }
    return outcomes::kGraspMissed;
  }

  YASMIN_LOG_ERROR(
      "[CLAMP_DETACH] Hardware fault on vine #%d: %s", vine_id, result->message.c_str());
  return yasmin_ros::basic_outcomes::ABORT;
}

// =============================================================================
// PrepareGroundRecoveryState
// =============================================================================
PrepareGroundRecoveryState::PrepareGroundRecoveryState()
    : yasmin::State({outcomes::kRetry, outcomes::kSkipVine}) {
  this->set_description(
      "Prepare ground pickup recovery when a vine drops during detachment or winding (Rule 4.3.3).");
}

std::string PrepareGroundRecoveryState::execute(yasmin::Blackboard::SharedPtr blackboard) {
  const auto cfg = blackboard->get<FieldConfig>(bb_keys::kFieldConfig);
  const int vine_id = blackboard->get<int>(bb_keys::kCurrentVineId);
  const int attempts = blackboard->get<int>(bb_keys::kDropRecoveryCount) + 1;
  blackboard->set<int>(bb_keys::kDropRecoveryCount, attempts);

  if (attempts > cfg.max_ground_recovery_retries) {
    YASMIN_LOG_WARN(
        "[GROUND_RECOVER] Max recovery attempts exceeded for vine #%d; skipping.", vine_id);
    auto pending = blackboard->get<std::vector<int>>(bb_keys::kPendingVines);
    pending.erase(std::remove(pending.begin(), pending.end(), vine_id), pending.end());
    blackboard->set<std::vector<int>>(bb_keys::kPendingVines, pending);

    auto skipped = blackboard->get<std::vector<int>>(bb_keys::kSkippedVines);
    if (std::find(skipped.begin(), skipped.end(), vine_id) == skipped.end()) {
      skipped.push_back(vine_id);
      blackboard->set<std::vector<int>>(bb_keys::kSkippedVines, skipped);
    }
    return outcomes::kSkipVine;
  }

  blackboard->set<uint8_t>(
      bb_keys::kDetectMode, changle_fsm_interfaces::srv::DetectVine::Request::MODE_GROUND_DROP);
  blackboard->set<int>(bb_keys::kDetectRetryCount, 0);
  YASMIN_LOG_INFO(
      "[GROUND_RECOVER] Switching to ground vision for vine #%d (attempt %d/%d)",
      vine_id, attempts, cfg.max_ground_recovery_retries);
  return outcomes::kRetry;
}

// =============================================================================
// WindVineActionState
// =============================================================================
WindVineActionState::WindVineActionState(
    const std::string &action_name,
    int wait_timeout,
    int response_timeout)
    : yasmin_ros::ActionState<WindVine>(
          action_name,
          std::bind(&WindVineActionState::create_goal, this, std::placeholders::_1),
          {
              yasmin_ros::basic_outcomes::SUCCEED,
              outcomes::kDropped,
              yasmin_ros::basic_outcomes::ABORT,
              yasmin_ros::basic_outcomes::CANCEL,
              yasmin_ros::basic_outcomes::TIMEOUT,
          },
          std::bind(
              &WindVineActionState::handle_result,
              this,
              std::placeholders::_1,
              std::placeholders::_2),
          std::bind(
              &WindVineActionState::handle_feedback,
              this,
              std::placeholders::_1,
              std::placeholders::_2),
          nullptr,
          wait_timeout,
          response_timeout) {
  this->set_description(
      "Wind detached 1200mm vine into clear coiled state with zero floor/bar contact (+8 pts).");
  this->add_input_key(bb_keys::kCurrentVineId, "Active detached vine ID");
  this->add_output_key(bb_keys::kCarryingVines, "Updated onboard coiled vine IDs");
  this->add_output_key(bb_keys::kWoundCount, "Incremented upon verified coiling");
}

WindVineActionState::WindVine::Goal WindVineActionState::create_goal(
    yasmin::Blackboard::SharedPtr blackboard) {
  const auto cfg = blackboard->get<FieldConfig>(bb_keys::kFieldConfig);
  const auto carrying = blackboard->get<std::vector<int>>(bb_keys::kCarryingVines);
  WindVine::Goal goal;
  goal.vine_id = static_cast<uint8_t>(blackboard->get<int>(bb_keys::kCurrentVineId));
  goal.target_storage_slot = static_cast<uint8_t>(carrying.size() + 1);
  goal.target_wind_length_m = static_cast<float>(cfg.vine_length_m);
  goal.max_winding_torque_nm = static_cast<float>(cfg.max_winding_torque_nm);
  YASMIN_LOG_INFO(
      "[WIND_VINE] Winding vine #%u into storage slot #%u",
      static_cast<unsigned>(goal.vine_id), static_cast<unsigned>(goal.target_storage_slot));
  return goal;
}

void WindVineActionState::handle_feedback(
    yasmin::Blackboard::SharedPtr /*blackboard*/,
    std::shared_ptr<const WindVine::Feedback> feedback) {
  if (!feedback) {
    return;
  }
  YASMIN_LOG_DEBUG(
      "[WIND_VINE] wound=%.2fm, torque=%.2fNm",
      feedback->wound_length_m, feedback->current_torque_nm);
}

std::string WindVineActionState::handle_result(
    yasmin::Blackboard::SharedPtr blackboard,
    WindVine::Result::SharedPtr result) {
  const int vine_id = blackboard->get<int>(bb_keys::kCurrentVineId);
  if (!result) {
    return yasmin_ros::basic_outcomes::ABORT;
  }

  if (result->success && result->fully_coiled && result->no_ground_or_bar_contact) {
    auto pending = blackboard->get<std::vector<int>>(bb_keys::kPendingVines);
    pending.erase(std::remove(pending.begin(), pending.end(), vine_id), pending.end());
    blackboard->set<std::vector<int>>(bb_keys::kPendingVines, pending);

    auto carrying = blackboard->get<std::vector<int>>(bb_keys::kCarryingVines);
    carrying.push_back(vine_id);
    blackboard->set<std::vector<int>>(bb_keys::kCarryingVines, carrying);

    const int wound = blackboard->get<int>(bb_keys::kWoundCount) + 1;
    blackboard->set<int>(bb_keys::kWoundCount, wound);
    YASMIN_LOG_INFO(
        "[WIND_VINE] Vine #%d fully coiled (+8 pts)! Carrying=%zu", vine_id, carrying.size());
    return yasmin_ros::basic_outcomes::SUCCEED;
  }

  if (result->error_code == 2) {  // DROPPED_DURING_WIND
    YASMIN_LOG_WARN(
        "[WIND_VINE] Vine #%d slipped during winding -> triggering ground recovery.", vine_id);
    return outcomes::kDropped;
  }

  YASMIN_LOG_ERROR(
      "[WIND_VINE] Winding failed (err=%u): %s",
      static_cast<unsigned>(result->error_code), result->message.c_str());
  return yasmin_ros::basic_outcomes::ABORT;
}

// =============================================================================
// PlaceVineActionState
// =============================================================================
PlaceVineActionState::PlaceVineActionState(
    const std::string &action_name,
    int wait_timeout,
    int response_timeout)
    : yasmin_ros::ActionState<PlaceVine>(
          action_name,
          std::bind(&PlaceVineActionState::create_goal, this, std::placeholders::_1),
          {
              yasmin_ros::basic_outcomes::SUCCEED,
              yasmin_ros::basic_outcomes::ABORT,
              yasmin_ros::basic_outcomes::CANCEL,
              yasmin_ros::basic_outcomes::TIMEOUT,
          },
          std::bind(
              &PlaceVineActionState::handle_result,
              this,
              std::placeholders::_1,
              std::placeholders::_2),
          std::bind(
              &PlaceVineActionState::handle_feedback,
              this,
              std::placeholders::_1,
              std::placeholders::_2),
          nullptr,
          wait_timeout,
          response_timeout) {
  this->set_description(
      "Gently place coiled vine(s) into 300mm platform deposit box without throwing (+7 pts/vine).");
  this->add_input_key(bb_keys::kCarryingVines, "Coiled vine IDs onboard");
  this->add_output_key(bb_keys::kCompletedVines, "Updated deposited vine IDs");
  this->add_output_key(bb_keys::kDepositedCount, "Incremented deposited counter");
}

PlaceVineActionState::PlaceVine::Goal PlaceVineActionState::create_goal(
    yasmin::Blackboard::SharedPtr blackboard) {
  const auto cfg = blackboard->get<FieldConfig>(bb_keys::kFieldConfig);
  const auto carrying = blackboard->get<std::vector<int>>(bb_keys::kCarryingVines);
  PlaceVine::Goal goal;
  goal.vine_ids.reserve(carrying.size());
  for (int vid : carrying) {
    goal.vine_ids.push_back(static_cast<uint8_t>(vid));
  }
  goal.box_center_pose = field_pose_to_pose_stamped(cfg.get_waypoint("deposit_box_pose"));
  goal.platform_height_m = static_cast<float>(kDepositPlatformHeightM);
  goal.gentle_release_only = true;
  YASMIN_LOG_INFO(
      "[PLACE_VINE] Gently depositing %zu vine(s) onto 300mm box (no throwing).",
      carrying.size());
  return goal;
}

void PlaceVineActionState::handle_feedback(
    yasmin::Blackboard::SharedPtr /*blackboard*/,
    std::shared_ptr<const PlaceVine::Feedback> feedback) {
  if (!feedback) {
    return;
  }
  YASMIN_LOG_DEBUG(
      "[PLACE_VINE] stage=%s, progress=%.0f%%",
      feedback->stage.c_str(), feedback->progress_ratio * 100.0f);
}

std::string PlaceVineActionState::handle_result(
    yasmin::Blackboard::SharedPtr blackboard,
    PlaceVine::Result::SharedPtr result) {
  if (result && result->success && result->fully_detached_from_robot) {
    const auto carrying = blackboard->get<std::vector<int>>(bb_keys::kCarryingVines);
    auto completed = blackboard->get<std::vector<int>>(bb_keys::kCompletedVines);
    for (int vid : carrying) {
      if (std::find(completed.begin(), completed.end(), vid) == completed.end()) {
        completed.push_back(vid);
      }
    }
    blackboard->set<std::vector<int>>(bb_keys::kCompletedVines, completed);
    blackboard->set<std::vector<int>>(bb_keys::kCarryingVines, {});

    const int deposited =
        blackboard->get<int>(bb_keys::kDepositedCount) + static_cast<int>(result->deposited_count);
    blackboard->set<int>(bb_keys::kDepositedCount, deposited);
    YASMIN_LOG_INFO(
        "[PLACE_VINE] Deposited %u vine(s) cleanly (+%u pts)! Total completed=%zu",
        static_cast<unsigned>(result->deposited_count),
        static_cast<unsigned>(result->deposited_count) * 7U,
        completed.size());
    return yasmin_ros::basic_outcomes::SUCCEED;
  }

  YASMIN_LOG_ERROR(
      "[PLACE_VINE] Deposit failed: %s",
      result ? result->message.c_str() : "null result");
  return yasmin_ros::basic_outcomes::ABORT;
}

}  // namespace changle_fsm
