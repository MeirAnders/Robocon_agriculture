#ifndef CHANGLE_FSM_CPP__STATES__PERCEPTION_STATES_HPP_
#define CHANGLE_FSM_CPP__STATES__PERCEPTION_STATES_HPP_

#include <string>

#include "changle_fsm_interfaces/srv/detect_vine.hpp"
#include "yasmin/blackboard.hpp"
#include "yasmin/state.hpp"
#include "yasmin_ros/service_state.hpp"

namespace changle_fsm {

class SelectNextVineState : public yasmin::State {
public:
  SelectNextVineState();
  std::string execute(yasmin::Blackboard::SharedPtr blackboard) override;
};

class DetectVineServiceState
    : public yasmin_ros::ServiceState<changle_fsm_interfaces::srv::DetectVine> {
public:
  using DetectVine = changle_fsm_interfaces::srv::DetectVine;

  explicit DetectVineServiceState(
      const std::string &service_name = "/detect_vine",
      int wait_timeout = 5,
      int response_timeout = 5);

private:
  DetectVine::Request::SharedPtr create_request(yasmin::Blackboard::SharedPtr blackboard);
  std::string handle_response(
      yasmin::Blackboard::SharedPtr blackboard,
      DetectVine::Response::SharedPtr response);
};

class EvaluatePostWindState : public yasmin::State {
public:
  EvaluatePostWindState();
  std::string execute(yasmin::Blackboard::SharedPtr blackboard) override;
};

class EvaluatePostDepositState : public yasmin::State {
public:
  EvaluatePostDepositState();
  std::string execute(yasmin::Blackboard::SharedPtr blackboard) override;
};

}  // namespace changle_fsm

#endif  // CHANGLE_FSM_CPP__STATES__PERCEPTION_STATES_HPP_
