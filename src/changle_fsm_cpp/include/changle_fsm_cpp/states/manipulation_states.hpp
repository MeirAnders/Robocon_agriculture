#ifndef CHANGLE_FSM_CPP__STATES__MANIPULATION_STATES_HPP_
#define CHANGLE_FSM_CPP__STATES__MANIPULATION_STATES_HPP_

#include <cstdint>
#include <string>

#include "changle_fsm_interfaces/action/clamp_and_detach_vine.hpp"
#include "changle_fsm_interfaces/action/place_vine.hpp"
#include "changle_fsm_interfaces/action/wind_vine.hpp"
#include "changle_fsm_interfaces/srv/set_mechanism_mode.hpp"
#include "yasmin/blackboard.hpp"
#include "yasmin/state.hpp"
#include "yasmin_ros/action_state.hpp"
#include "yasmin_ros/service_state.hpp"

namespace changle_fsm {

class SetMechanismModeServiceState
    : public yasmin_ros::ServiceState<changle_fsm_interfaces::srv::SetMechanismMode> {
public:
  using SetMechanismMode = changle_fsm_interfaces::srv::SetMechanismMode;

  SetMechanismModeServiceState(
      uint8_t target_mode,
      float target_height_m = 0.0f,
      const std::string &service_name = "/set_mechanism_mode",
      int wait_timeout = 5,
      int response_timeout = 10);

private:
  SetMechanismMode::Request::SharedPtr create_request(yasmin::Blackboard::SharedPtr blackboard);
  std::string handle_response(
      yasmin::Blackboard::SharedPtr blackboard,
      SetMechanismMode::Response::SharedPtr response);

  uint8_t target_mode_;
  float target_height_m_;
};

class ClampAndDetachActionState
    : public yasmin_ros::ActionState<changle_fsm_interfaces::action::ClampAndDetachVine> {
public:
  using ClampAndDetachVine = changle_fsm_interfaces::action::ClampAndDetachVine;

  explicit ClampAndDetachActionState(
      bool is_ground_recovery = false,
      const std::string &action_name = "/clamp_and_detach_vine",
      int wait_timeout = 10,
      int response_timeout = 25);

private:
  ClampAndDetachVine::Goal create_goal(yasmin::Blackboard::SharedPtr blackboard);
  void handle_feedback(
      yasmin::Blackboard::SharedPtr blackboard,
      std::shared_ptr<const ClampAndDetachVine::Feedback> feedback);
  std::string handle_result(
      yasmin::Blackboard::SharedPtr blackboard,
      ClampAndDetachVine::Result::SharedPtr result);
  static void skip_current_vine(yasmin::Blackboard::SharedPtr blackboard, int vine_id);

  bool is_ground_recovery_;
};

class PrepareGroundRecoveryState : public yasmin::State {
public:
  PrepareGroundRecoveryState();
  std::string execute(yasmin::Blackboard::SharedPtr blackboard) override;
};

class WindVineActionState
    : public yasmin_ros::ActionState<changle_fsm_interfaces::action::WindVine> {
public:
  using WindVine = changle_fsm_interfaces::action::WindVine;

  explicit WindVineActionState(
      const std::string &action_name = "/wind_vine",
      int wait_timeout = 10,
      int response_timeout = 25);

private:
  WindVine::Goal create_goal(yasmin::Blackboard::SharedPtr blackboard);
  void handle_feedback(
      yasmin::Blackboard::SharedPtr blackboard,
      std::shared_ptr<const WindVine::Feedback> feedback);
  std::string handle_result(
      yasmin::Blackboard::SharedPtr blackboard,
      WindVine::Result::SharedPtr result);
};

class PlaceVineActionState
    : public yasmin_ros::ActionState<changle_fsm_interfaces::action::PlaceVine> {
public:
  using PlaceVine = changle_fsm_interfaces::action::PlaceVine;

  explicit PlaceVineActionState(
      const std::string &action_name = "/place_vine",
      int wait_timeout = 10,
      int response_timeout = 25);

private:
  PlaceVine::Goal create_goal(yasmin::Blackboard::SharedPtr blackboard);
  void handle_feedback(
      yasmin::Blackboard::SharedPtr blackboard,
      std::shared_ptr<const PlaceVine::Feedback> feedback);
  std::string handle_result(
      yasmin::Blackboard::SharedPtr blackboard,
      PlaceVine::Result::SharedPtr result);
};

}  // namespace changle_fsm

#endif  // CHANGLE_FSM_CPP__STATES__MANIPULATION_STATES_HPP_
