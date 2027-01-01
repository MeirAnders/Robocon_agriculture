#ifndef CHANGLE_FSM_CPP__STATES__NAVIGATION_STATES_HPP_
#define CHANGLE_FSM_CPP__STATES__NAVIGATION_STATES_HPP_

#include <cstdint>
#include <optional>
#include <string>

#include "changle_fsm_cpp/constants.hpp"
#include "changle_fsm_interfaces/action/navigate_zone.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "yasmin/blackboard.hpp"
#include "yasmin/state.hpp"
#include "yasmin_ros/action_state.hpp"

namespace changle_fsm {

geometry_msgs::msg::PoseStamped field_pose_to_pose_stamped(
    const FieldPose &pose, const std::string &frame_id = "map");

class PrepareWaypointState : public yasmin::State {
public:
  PrepareWaypointState(
      std::string waypoint_name,
      std::string zone_name,
      uint8_t motion_profile,
      std::string speed_mode = "normal");

  std::string execute(yasmin::Blackboard::SharedPtr blackboard) override;

private:
  std::string waypoint_name_;
  std::string zone_name_;
  uint8_t motion_profile_;
  std::string speed_mode_;
};

class NavigateZoneActionState
    : public yasmin_ros::ActionState<changle_fsm_interfaces::action::NavigateZone> {
public:
  using NavigateZone = changle_fsm_interfaces::action::NavigateZone;

  explicit NavigateZoneActionState(
      const std::string &action_name = "/navigate_zone",
      bool mark_left_start = false,
      std::optional<bool> mark_at_planting = std::nullopt,
      bool mark_returned_start = false,
      int wait_timeout = 10,
      int response_timeout = 45);

private:
  NavigateZone::Goal create_goal(yasmin::Blackboard::SharedPtr blackboard);
  void handle_feedback(
      yasmin::Blackboard::SharedPtr blackboard,
      std::shared_ptr<const NavigateZone::Feedback> feedback);
  std::string handle_result(
      yasmin::Blackboard::SharedPtr blackboard,
      NavigateZone::Result::SharedPtr result);

  bool mark_left_start_;
  std::optional<bool> mark_at_planting_;
  bool mark_returned_start_;
};

}  // namespace changle_fsm

#endif  // CHANGLE_FSM_CPP__STATES__NAVIGATION_STATES_HPP_
