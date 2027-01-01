#ifndef CHANGLE_FSM_CPP__STATES__SAFETY_STATES_HPP_
#define CHANGLE_FSM_CPP__STATES__SAFETY_STATES_HPP_

#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/bool.hpp"
#include "yasmin/blackboard.hpp"
#include "yasmin/state.hpp"
#include "yasmin_ros/basic_outcomes.hpp"
#include "yasmin_ros/monitor_state.hpp"
#include "yasmin_ros/publisher_state.hpp"

namespace changle_fsm {

double compute_remaining_match_sec(const yasmin::Blackboard::SharedPtr &blackboard);

class PreCheckState : public yasmin::State {
public:
  PreCheckState();
  std::string execute(yasmin::Blackboard::SharedPtr blackboard) override;
};

class WaitStartMonitorState : public yasmin_ros::MonitorState<std_msgs::msg::Bool> {
public:
  explicit WaitStartMonitorState(int timeout = -1);

private:
  std::string monitor_handler(
      yasmin::Blackboard::SharedPtr blackboard,
      std_msgs::msg::Bool::SharedPtr msg);
};

class EmergencyStopVelocityState : public yasmin_ros::PublisherState<geometry_msgs::msg::Twist> {
public:
  EmergencyStopVelocityState();

private:
  geometry_msgs::msg::Twist create_zero_twist(yasmin::Blackboard::SharedPtr blackboard);
};

class MatchSummaryState : public yasmin::State {
public:
  explicit MatchSummaryState(const std::string &final_outcome = yasmin_ros::basic_outcomes::SUCCEED);
  std::string execute(yasmin::Blackboard::SharedPtr blackboard) override;

private:
  std::string final_outcome_;
};

}  // namespace changle_fsm

#endif  // CHANGLE_FSM_CPP__STATES__SAFETY_STATES_HPP_
