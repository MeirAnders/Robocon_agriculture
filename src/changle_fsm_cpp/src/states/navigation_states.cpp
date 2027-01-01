#include "changle_fsm_cpp/states/navigation_states.hpp"

#include <cmath>
#include <functional>
#include <utility>

#include "yasmin/logs.hpp"
#include "yasmin_ros/basic_outcomes.hpp"

namespace changle_fsm {

geometry_msgs::msg::PoseStamped field_pose_to_pose_stamped(
    const FieldPose &pose, const std::string &frame_id) {
  geometry_msgs::msg::PoseStamped msg;
  msg.header.frame_id = frame_id;
  msg.pose.position.x = pose.x;
  msg.pose.position.y = pose.y;
  msg.pose.position.z = 0.0;
  const double half_yaw = 0.5 * pose.yaw;
  msg.pose.orientation.z = std::sin(half_yaw);
  msg.pose.orientation.w = std::cos(half_yaw);
  return msg;
}

// =============================================================================
// PrepareWaypointState
// =============================================================================
PrepareWaypointState::PrepareWaypointState(
    std::string waypoint_name,
    std::string zone_name,
    uint8_t motion_profile,
    std::string speed_mode)
    : yasmin::State({outcomes::kSucceed, outcomes::kAbort}),
      waypoint_name_(std::move(waypoint_name)),
      zone_name_(std::move(zone_name)),
      motion_profile_(motion_profile),
      speed_mode_(std::move(speed_mode)) {
  this->set_description(
      "Prepare validated navigation target '" + waypoint_name_ + "' for zone '" + zone_name_ + "'.");
  this->add_input_key(bb_keys::kFieldConfig, "Team-mirrored FieldConfig");
  this->add_output_key(bb_keys::kTargetZone, "Functional zone identifier");
  this->add_output_key(bb_keys::kTargetPose, "Validated FieldPose target");
  this->add_output_key(bb_keys::kMotionProfile, "NavigateZone motion profile enum");
  this->add_output_key(bb_keys::kMaxSpeedMps, "Max speed cap in m/s");
}

std::string PrepareWaypointState::execute(yasmin::Blackboard::SharedPtr blackboard) {
  const auto cfg = blackboard->get<FieldConfig>(bb_keys::kFieldConfig);
  FieldPose pose;

  try {
    if (waypoint_name_ == "CURRENT_VINE") {
      const int vine_id = blackboard->get<int>(bb_keys::kCurrentVineId);
      pose = cfg.get_vine_pose(vine_id);
    } else {
      pose = cfg.get_waypoint(waypoint_name_);
    }
  } catch (const std::exception &e) {
    YASMIN_LOG_ERROR("[PREP_NAV] Waypoint lookup error: %s", e.what());
    return outcomes::kAbort;
  }

  if (!cfg.is_pose_within_team_fence(pose)) {
    YASMIN_LOG_ERROR(
        "[PREP_NAV] Target pose (%.2f, %.2f) for '%s' breaches team fence!",
        pose.x, pose.y, waypoint_name_.c_str());
    return outcomes::kAbort;
  }

  double max_speed = cfg.normal_speed_mps;
  if (speed_mode_ == "obstacle") {
    max_speed = cfg.obstacle_speed_mps;
  } else if (speed_mode_ == "precision") {
    max_speed = cfg.precision_speed_mps;
  }

  blackboard->set<std::string>(bb_keys::kTargetZone, zone_name_);
  blackboard->set<FieldPose>(bb_keys::kTargetPose, pose);
  blackboard->set<uint8_t>(bb_keys::kMotionProfile, motion_profile_);
  blackboard->set<double>(bb_keys::kMaxSpeedMps, max_speed);

  YASMIN_LOG_INFO(
      "[PREP_NAV] Waypoint='%s' -> (%.2f, %.2f, %.2frad), zone=%s, v_max=%.2fm/s",
      waypoint_name_.c_str(), pose.x, pose.y, pose.yaw, zone_name_.c_str(), max_speed);
  return outcomes::kSucceed;
}

// =============================================================================
// NavigateZoneActionState
// =============================================================================
NavigateZoneActionState::NavigateZoneActionState(
    const std::string &action_name,
    bool mark_left_start,
    std::optional<bool> mark_at_planting,
    bool mark_returned_start,
    int wait_timeout,
    int response_timeout)
    : yasmin_ros::ActionState<NavigateZone>(
          action_name,
          std::bind(&NavigateZoneActionState::create_goal, this, std::placeholders::_1),
          {
              yasmin_ros::basic_outcomes::SUCCEED,
              yasmin_ros::basic_outcomes::ABORT,
              yasmin_ros::basic_outcomes::CANCEL,
              yasmin_ros::basic_outcomes::TIMEOUT,
          },
          std::bind(
              &NavigateZoneActionState::handle_result,
              this,
              std::placeholders::_1,
              std::placeholders::_2),
          std::bind(
              &NavigateZoneActionState::handle_feedback,
              this,
              std::placeholders::_1,
              std::placeholders::_2),
          nullptr,
          wait_timeout,
          response_timeout),
      mark_left_start_(mark_left_start),
      mark_at_planting_(mark_at_planting),
      mark_returned_start_(mark_returned_start) {
  this->set_description(
      "ROS 2 NavigateZone ActionState with obstacle-crossing and anti-collision feedback.");
  this->add_input_key(bb_keys::kTargetZone, "Functional zone identifier");
  this->add_input_key(bb_keys::kTargetPose, "Validated FieldPose target");
  this->add_input_key(bb_keys::kMotionProfile, "Motion profile enum");
  this->add_input_key(bb_keys::kMaxSpeedMps, "Velocity cap (m/s)");
}

NavigateZoneActionState::NavigateZone::Goal NavigateZoneActionState::create_goal(
    yasmin::Blackboard::SharedPtr blackboard) {
  NavigateZone::Goal goal;
  goal.zone_name = blackboard->get<std::string>(bb_keys::kTargetZone);
  goal.motion_profile = blackboard->get<uint8_t>(bb_keys::kMotionProfile);
  goal.target_pose = field_pose_to_pose_stamped(blackboard->get<FieldPose>(bb_keys::kTargetPose));
  goal.enforce_team_fence = true;
  goal.max_speed_mps = static_cast<float>(blackboard->get<double>(bb_keys::kMaxSpeedMps));

  YASMIN_LOG_INFO(
      "[NAV_ZONE] Dispatching goal -> zone=%s, profile=%u, v_max=%.2fm/s",
      goal.zone_name.c_str(), static_cast<unsigned>(goal.motion_profile), goal.max_speed_mps);
  return goal;
}

void NavigateZoneActionState::handle_feedback(
    yasmin::Blackboard::SharedPtr /*blackboard*/,
    std::shared_ptr<const NavigateZone::Feedback> feedback) {
  if (!feedback) {
    return;
  }
  if (feedback->yielding_to_opponent) {
    YASMIN_LOG_WARN(
        "[NAV_ZONE] Yielding to opponent in public zone (Rule 4.3.9)! dist_rem=%.2fm",
        feedback->distance_remaining_m);
  } else {
    YASMIN_LOG_DEBUG(
        "[NAV_ZONE] dist_rem=%.2fm, speed=%.2fm/s",
        feedback->distance_remaining_m, feedback->current_speed_mps);
  }
}

std::string NavigateZoneActionState::handle_result(
    yasmin::Blackboard::SharedPtr blackboard,
    NavigateZone::Result::SharedPtr result) {
  if (result && result->success && result->zone_confirmed) {
    if (mark_left_start_) {
      blackboard->set<bool>(bb_keys::kLeftStartZone, true);
      YASMIN_LOG_INFO("[NAV_ZONE] Confirmed fully exited start zone (+5 pts)!");
    }
    if (mark_at_planting_.has_value()) {
      blackboard->set<bool>(bb_keys::kRobotAtPlantingSide, mark_at_planting_.value());
    }
    if (mark_returned_start_) {
      blackboard->set<bool>(bb_keys::kReturnedStartZone, true);
      YASMIN_LOG_INFO("[NAV_ZONE] Confirmed contact with team start zone (+5 pts)!");
    }
    return yasmin_ros::basic_outcomes::SUCCEED;
  }

  YASMIN_LOG_WARN(
      "[NAV_ZONE] Navigation failed: error_code=%u, msg='%s'",
      result ? static_cast<unsigned>(result->error_code) : 255U,
      result ? result->message.c_str() : "null result");
  return yasmin_ros::basic_outcomes::ABORT;
}

}  // namespace changle_fsm
