#ifndef CHANGLE_FSM_CPP__FSM_BUILDER_HPP_
#define CHANGLE_FSM_CPP__FSM_BUILDER_HPP_

#include <functional>
#include <string>

#include "changle_fsm_cpp/constants.hpp"
#include "yasmin/blackboard.hpp"
#include "yasmin/state_machine.hpp"

namespace changle_fsm {

using TransitionTelemetryCallback = std::function<void(
    yasmin::Blackboard::SharedPtr,
    const std::string &,
    const std::string &,
    const std::string &)>;

yasmin::StateMachine::SharedPtr build_boot_and_launch_sm(const FieldConfig &cfg);
yasmin::StateMachine::SharedPtr build_harvest_cycle_sm(const FieldConfig &cfg);
yasmin::StateMachine::SharedPtr build_deposit_sm(const FieldConfig &cfg);
yasmin::StateMachine::SharedPtr build_return_home_sm(const FieldConfig &cfg);

yasmin::StateMachine::SharedPtr build_changle_root_fsm(
    const FieldConfig &cfg,
    TransitionTelemetryCallback telemetry_cb = nullptr,
    bool handle_sigint = true);

}  // namespace changle_fsm

#endif  // CHANGLE_FSM_CPP__FSM_BUILDER_HPP_
