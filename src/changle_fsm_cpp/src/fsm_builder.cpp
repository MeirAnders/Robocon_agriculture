#include "changle_fsm_cpp/fsm_builder.hpp"

#include <algorithm>
#include <memory>
#include <string>

#include "changle_fsm_cpp/states/manipulation_states.hpp"
#include "changle_fsm_cpp/states/navigation_states.hpp"
#include "changle_fsm_cpp/states/perception_states.hpp"
#include "changle_fsm_cpp/states/safety_states.hpp"
#include "changle_fsm_interfaces/action/navigate_zone.hpp"
#include "changle_fsm_interfaces/srv/set_mechanism_mode.hpp"
#include "yasmin/cb_state.hpp"
#include "yasmin/concurrence.hpp"
#include "yasmin/logs.hpp"
#include "yasmin_ros/basic_outcomes.hpp"

namespace changle_fsm {

namespace {

using NavigateZone = changle_fsm_interfaces::action::NavigateZone;
using SetMechanismMode = changle_fsm_interfaces::srv::SetMechanismMode;
using namespace yasmin_ros::basic_outcomes;

yasmin::StateMachine::SharedPtr build_ground_recovery_sm(const FieldConfig &cfg) {
  auto rec_sm = std::make_shared<yasmin::StateMachine>(
      yasmin::Outcomes{SUCCEED, outcomes::kSkipVine, ABORT, CANCEL});
  rec_sm->set_description(
      "Rule 4.3.3 Ground Drop Recovery Sub-FSM: locate fallen vine on floor and re-clamp.");

  rec_sm->add_state(
      "PREP_GROUND_RECOVERY",
      std::make_shared<PrepareGroundRecoveryState>(),
      {
          {outcomes::kRetry, "DETECT_DROPPED_VINE"},
          {outcomes::kSkipVine, outcomes::kSkipVine},
      });

  rec_sm->add_state(
      "DETECT_DROPPED_VINE",
      std::make_shared<DetectVineServiceState>(
          "/detect_vine", cfg.service_wait_timeout_sec, cfg.service_response_timeout_sec),
      {
          {outcomes::kFound, "PICKUP_DROPPED_VINE"},
          {outcomes::kNotFound, "DETECT_DROPPED_VINE"},
          {outcomes::kSkipVine, outcomes::kSkipVine},
          {SUCCEED, "PICKUP_DROPPED_VINE"},
          {ABORT, outcomes::kSkipVine},
          {TIMEOUT, outcomes::kSkipVine},
      });

  rec_sm->add_state(
      "PICKUP_DROPPED_VINE",
      std::make_shared<ClampAndDetachActionState>(
          true, "/clamp_and_detach_vine", cfg.action_wait_timeout_sec, cfg.manip_response_timeout_sec),
      {
          {SUCCEED, SUCCEED},
          {outcomes::kDropped, "PREP_GROUND_RECOVERY"},
          {outcomes::kGraspMissed, "DETECT_DROPPED_VINE"},
          {outcomes::kOverforce, outcomes::kSkipVine},
          {outcomes::kSkipVine, outcomes::kSkipVine},
          {ABORT, ABORT},
          {CANCEL, CANCEL},
          {TIMEOUT, outcomes::kSkipVine},
      });

  return rec_sm;
}

yasmin::StateMachine::SharedPtr build_safe_shutdown_sm(
    const FieldConfig &cfg, const std::string &final_outcome) {
  auto sm = std::make_shared<yasmin::StateMachine>(yasmin::Outcomes{final_outcome});
  sm->set_description(
      "Immediate safe stop sequence: zero /cmd_vel -> lock actuators -> print Score A summary.");

  sm->add_state(
      "ZERO_CHASSIS_VELOCITY",
      std::make_shared<EmergencyStopVelocityState>(),
      {{SUCCEED, "LOCK_MECHANISM_SAFE_STOP"}});

  sm->add_state(
      "LOCK_MECHANISM_SAFE_STOP",
      std::make_shared<SetMechanismModeServiceState>(
          SetMechanismMode::Request::MODE_SAFE_STOP,
          0.0f,
          "/set_mechanism_mode",
          std::min(2, cfg.service_wait_timeout_sec),
          std::min(2, cfg.service_response_timeout_sec)),
      {
          {SUCCEED, "LOG_MATCH_SUMMARY"},
          {ABORT, "LOG_MATCH_SUMMARY"},
          {TIMEOUT, "LOG_MATCH_SUMMARY"},
      });

  sm->add_state(
      "LOG_MATCH_SUMMARY",
      std::make_shared<MatchSummaryState>(final_outcome),
      {{final_outcome, final_outcome}});

  return sm;
}

std::string classify_cancel_cb(yasmin::Blackboard::SharedPtr blackboard) {
  const std::string reason = blackboard->contains(bb_keys::kStopReason)
                                 ? blackboard->get<std::string>(bb_keys::kStopReason)
                                 : "";
  if (reason == "ESTOP" ||
      (blackboard->contains(bb_keys::kEstopActive) &&
       blackboard->get<bool>(bb_keys::kEstopActive))) {
    blackboard->set<std::string>(bb_keys::kStopReason, "ESTOP");
    YASMIN_LOG_ERROR("[CLASSIFY_CANCEL] Triggered by E-Stop (Rule 3.6 / 5.1)!");
    return outcomes::kEstop;
  }
  if (reason == "MATCH_TIMEOUT" ||
      (blackboard->contains(bb_keys::kMatchStopRequested) &&
       blackboard->get<bool>(bb_keys::kMatchStopRequested))) {
    blackboard->set<std::string>(bb_keys::kStopReason, "MATCH_TIMEOUT");
    YASMIN_LOG_WARN("[CLASSIFY_CANCEL] Triggered by 300s Match End (Rule 4.3.10)!");
    return outcomes::kMatchTimeup;
  }
  blackboard->set<std::string>(bb_keys::kStopReason, reason.empty() ? "CANCELED" : reason);
  return CANCEL;
}

}  // namespace

// =============================================================================
// Phase 1: Boot, Pre-Check, Start Wait, Exit Start Zone, Parallel Deploy & Cross
// =============================================================================
yasmin::StateMachine::SharedPtr build_boot_and_launch_sm(const FieldConfig &cfg) {
  auto sm = std::make_shared<yasmin::StateMachine>(
      yasmin::Outcomes{SUCCEED, ABORT, CANCEL, outcomes::kEstop});
  sm->set_description(
      "Phase 1: Pre-match self-check, await start command, exit 800mm start zone (+5 pts), "
      "and concurrently deploy mechanism (<=1200mm) while crossing team obstacle zone.");

  sm->add_state(
      "PRE_CHECK",
      std::make_shared<PreCheckState>(),
      {
          {outcomes::kSucceed, "ENSURE_STOWED_800MM"},
          {outcomes::kAbort, ABORT},
          {outcomes::kEstop, outcomes::kEstop},
      });

  sm->add_state(
      "ENSURE_STOWED_800MM",
      std::make_shared<SetMechanismModeServiceState>(
          SetMechanismMode::Request::MODE_STOWED,
          0.0f,
          "/set_mechanism_mode",
          cfg.service_wait_timeout_sec,
          cfg.service_response_timeout_sec),
      {
          {SUCCEED, "WAIT_REFEREE_START"},
          {ABORT, ABORT},
          {TIMEOUT, ABORT},
      });

  yasmin::Transitions wait_transitions{
      {outcomes::kStartSignal, "PREP_LEAVE_START"},
      {outcomes::kRetry, "WAIT_REFEREE_START"},
      {CANCEL, CANCEL},
  };
  if (cfg.start_signal_timeout_sec > 0) {
    wait_transitions[TIMEOUT] = ABORT;
  }
  sm->add_state(
      "WAIT_REFEREE_START",
      std::make_shared<WaitStartMonitorState>(cfg.start_signal_timeout_sec),
      wait_transitions);

  sm->add_state(
      "PREP_LEAVE_START",
      std::make_shared<PrepareWaypointState>(
          "leave_start_exit", "START_EXIT", NavigateZone::Goal::PROFILE_LEAVE_START, "normal"),
      {
          {outcomes::kSucceed, "LEAVE_START_ZONE"},
          {outcomes::kAbort, ABORT},
      });

  sm->add_state(
      "LEAVE_START_ZONE",
      std::make_shared<NavigateZoneActionState>(
          "/navigate_zone", true, std::nullopt, false,
          cfg.action_wait_timeout_sec, cfg.nav_response_timeout_sec),
      {
          {SUCCEED, "PREP_CROSS_OBSTACLE"},
          {ABORT, ABORT},
          {CANCEL, CANCEL},
          {TIMEOUT, ABORT},
      });

  sm->add_state(
      "PREP_CROSS_OBSTACLE",
      std::make_shared<PrepareWaypointState>(
          "obstacle_exit_to_plant", "OBSTACLE", NavigateZone::Goal::PROFILE_CROSS_OBSTACLE, "obstacle"),
      {
          {outcomes::kSucceed, "DEPLOY_AND_CROSS_CONCURRENCE"},
          {outcomes::kAbort, ABORT},
      });

  auto deploy_and_cross = std::make_shared<yasmin::Concurrence>(
      yasmin::StateMap{
          {
              "CROSS_OBSTACLE_TO_PLANT",
              std::make_shared<NavigateZoneActionState>(
                  "/navigate_zone", false, true, false,
                  cfg.action_wait_timeout_sec, cfg.nav_response_timeout_sec),
          },
          {
              "DEPLOY_MECHANISM_1200MM",
              std::make_shared<SetMechanismModeServiceState>(
                  SetMechanismMode::Request::MODE_DEPLOYED,
                  static_cast<float>(kCrossbarHeightM),
                  "/set_mechanism_mode",
                  cfg.service_wait_timeout_sec,
                  cfg.service_response_timeout_sec),
          },
      },
      ABORT,
      yasmin::OutcomeMap{
          {
              SUCCEED,
              {
                  {"CROSS_OBSTACLE_TO_PLANT", SUCCEED},
                  {"DEPLOY_MECHANISM_1200MM", SUCCEED},
              },
          },
          {
              CANCEL,
              {
                  {"CROSS_OBSTACLE_TO_PLANT", CANCEL},
              },
          },
      });

  sm->add_state(
      "DEPLOY_AND_CROSS_CONCURRENCE",
      deploy_and_cross,
      {
          {SUCCEED, SUCCEED},
          {CANCEL, CANCEL},
          {ABORT, ABORT},
      });

  return sm;
}

// =============================================================================
// Phase 2: Harvest Cycle (Select -> Parallel Approach -> Detect -> Clamp/Recover -> Wind -> Eval)
// =============================================================================
yasmin::StateMachine::SharedPtr build_harvest_cycle_sm(const FieldConfig &cfg) {
  auto sm = std::make_shared<yasmin::StateMachine>(
      yasmin::Outcomes{outcomes::kGoDeposit, outcomes::kReturnHome, ABORT, CANCEL});
  sm->set_description(
      "Phase 2: Autonomous planting-zone vine harvesting loop with ground drop recovery & batching.");

  sm->add_state(
      "SELECT_NEXT_VINE",
      std::make_shared<SelectNextVineState>(),
      {
          {outcomes::kVineSelected, "PREP_VINE_SLOT_NAV"},
          {outcomes::kGoDeposit, outcomes::kGoDeposit},
          {outcomes::kAllVinesDone, outcomes::kReturnHome},
      });

  sm->add_state(
      "PREP_VINE_SLOT_NAV",
      std::make_shared<PrepareWaypointState>(
          "CURRENT_VINE", "PLANTING", NavigateZone::Goal::PROFILE_PRECISION, "precision"),
      {
          {outcomes::kSucceed, "APPROACH_AND_PREALIGN_CONCURRENCE"},
          {outcomes::kAbort, ABORT},
      });

  auto approach_and_align = std::make_shared<yasmin::Concurrence>(
      yasmin::StateMap{
          {
              "NAV_TO_VINE_SLOT",
              std::make_shared<NavigateZoneActionState>(
                  "/navigate_zone", false, std::nullopt, false,
                  cfg.action_wait_timeout_sec, cfg.nav_response_timeout_sec),
          },
          {
              "PREALIGN_GRIPPER_800MM",
              std::make_shared<SetMechanismModeServiceState>(
                  SetMechanismMode::Request::MODE_PREALIGN,
                  static_cast<float>(kCrossbarHeightM),
                  "/set_mechanism_mode",
                  cfg.service_wait_timeout_sec,
                  cfg.service_response_timeout_sec),
          },
      },
      ABORT,
      yasmin::OutcomeMap{
          {
              SUCCEED,
              {
                  {"NAV_TO_VINE_SLOT", SUCCEED},
                  {"PREALIGN_GRIPPER_800MM", SUCCEED},
              },
          },
          {
              CANCEL,
              {
                  {"NAV_TO_VINE_SLOT", CANCEL},
              },
          },
      });

  sm->add_state(
      "APPROACH_AND_PREALIGN_CONCURRENCE",
      approach_and_align,
      {
          {SUCCEED, "DETECT_HANGING_VINE"},
          {CANCEL, CANCEL},
          {ABORT, ABORT},
      });

  sm->add_state(
      "DETECT_HANGING_VINE",
      std::make_shared<DetectVineServiceState>(
          "/detect_vine", cfg.service_wait_timeout_sec, cfg.service_response_timeout_sec),
      {
          {outcomes::kFound, "CLAMP_AND_DETACH_VINE"},
          {outcomes::kNotFound, "DETECT_HANGING_VINE"},
          {outcomes::kSkipVine, "EVALUATE_POST_WIND"},
          {SUCCEED, "CLAMP_AND_DETACH_VINE"},
          {ABORT, "EVALUATE_POST_WIND"},
          {TIMEOUT, "EVALUATE_POST_WIND"},
      });

  sm->add_state(
      "CLAMP_AND_DETACH_VINE",
      std::make_shared<ClampAndDetachActionState>(
          false, "/clamp_and_detach_vine", cfg.action_wait_timeout_sec, cfg.manip_response_timeout_sec),
      {
          {SUCCEED, "WIND_VINE"},
          {outcomes::kDropped, "GROUND_DROP_RECOVERY_SM"},
          {outcomes::kGraspMissed, "DETECT_HANGING_VINE"},
          {outcomes::kOverforce, "EVALUATE_POST_WIND"},
          {outcomes::kSkipVine, "EVALUATE_POST_WIND"},
          {ABORT, ABORT},
          {CANCEL, CANCEL},
          {TIMEOUT, "EVALUATE_POST_WIND"},
      });

  sm->add_state(
      "GROUND_DROP_RECOVERY_SM",
      build_ground_recovery_sm(cfg),
      {
          {SUCCEED, "WIND_VINE"},
          {outcomes::kSkipVine, "EVALUATE_POST_WIND"},
          {ABORT, ABORT},
          {CANCEL, CANCEL},
      });

  sm->add_state(
      "WIND_VINE",
      std::make_shared<WindVineActionState>(
          "/wind_vine", cfg.action_wait_timeout_sec, cfg.manip_response_timeout_sec),
      {
          {SUCCEED, "EVALUATE_POST_WIND"},
          {outcomes::kDropped, "GROUND_DROP_RECOVERY_SM"},
          {ABORT, ABORT},
          {CANCEL, CANCEL},
          {TIMEOUT, ABORT},
      });

  sm->add_state(
      "EVALUATE_POST_WIND",
      std::make_shared<EvaluatePostWindState>(),
      {
          {outcomes::kContinueHarvest, "SELECT_NEXT_VINE"},
          {outcomes::kGoDeposit, outcomes::kGoDeposit},
          {outcomes::kReturnHome, outcomes::kReturnHome},
      });

  return sm;
}

// =============================================================================
// Phase 3A: Deposit Coiled Vines into 300mm Platform Box (+7 pts/vine)
// =============================================================================
yasmin::StateMachine::SharedPtr build_deposit_sm(const FieldConfig &cfg) {
  auto sm = std::make_shared<yasmin::StateMachine>(
      yasmin::Outcomes{outcomes::kContinueHarvest, outcomes::kReturnHome, ABORT, CANCEL});
  sm->set_description(
      "Phase 3A: Navigate to team deposit box (300mm platform), gently release vines, and evaluate next trip.");

  sm->add_state(
      "PREP_DEPOSIT_APPROACH",
      std::make_shared<PrepareWaypointState>(
          "deposit_approach", "DEPOSIT_APPROACH", NavigateZone::Goal::PROFILE_NORMAL, "normal"),
      {
          {outcomes::kSucceed, "APPROACH_AND_PREP_DEPOSIT_CONCURRENCE"},
          {outcomes::kAbort, ABORT},
      });

  auto approach_deposit = std::make_shared<yasmin::Concurrence>(
      yasmin::StateMap{
          {
              "NAV_TO_DEPOSIT_APPROACH",
              std::make_shared<NavigateZoneActionState>(
                  "/navigate_zone", false, std::nullopt, false,
                  cfg.action_wait_timeout_sec, cfg.nav_response_timeout_sec),
          },
          {
              "ALIGN_DEPOSIT_300MM",
              std::make_shared<SetMechanismModeServiceState>(
                  SetMechanismMode::Request::MODE_DEPOSIT_READY,
                  static_cast<float>(kDepositPlatformHeightM),
                  "/set_mechanism_mode",
                  cfg.service_wait_timeout_sec,
                  cfg.service_response_timeout_sec),
          },
      },
      ABORT,
      yasmin::OutcomeMap{
          {
              SUCCEED,
              {
                  {"NAV_TO_DEPOSIT_APPROACH", SUCCEED},
                  {"ALIGN_DEPOSIT_300MM", SUCCEED},
              },
          },
          {
              CANCEL,
              {
                  {"NAV_TO_DEPOSIT_APPROACH", CANCEL},
              },
          },
      });

  sm->add_state(
      "APPROACH_AND_PREP_DEPOSIT_CONCURRENCE",
      approach_deposit,
      {
          {SUCCEED, "PREP_DEPOSIT_PRECISION"},
          {CANCEL, CANCEL},
          {ABORT, ABORT},
      });

  sm->add_state(
      "PREP_DEPOSIT_PRECISION",
      std::make_shared<PrepareWaypointState>(
          "deposit_box_pose", "DEPOSIT_BOX", NavigateZone::Goal::PROFILE_PRECISION, "precision"),
      {
          {outcomes::kSucceed, "NAV_TO_DEPOSIT_BOX"},
          {outcomes::kAbort, ABORT},
      });

  sm->add_state(
      "NAV_TO_DEPOSIT_BOX",
      std::make_shared<NavigateZoneActionState>(
          "/navigate_zone", false, std::nullopt, false,
          cfg.action_wait_timeout_sec, cfg.nav_response_timeout_sec),
      {
          {SUCCEED, "PLACE_VINE_IN_BOX"},
          {ABORT, ABORT},
          {CANCEL, CANCEL},
          {TIMEOUT, ABORT},
      });

  sm->add_state(
      "PLACE_VINE_IN_BOX",
      std::make_shared<PlaceVineActionState>(
          "/place_vine", cfg.action_wait_timeout_sec, cfg.manip_response_timeout_sec),
      {
          {SUCCEED, "EVALUATE_POST_DEPOSIT"},
          {ABORT, ABORT},
          {CANCEL, CANCEL},
          {TIMEOUT, ABORT},
      });

  sm->add_state(
      "EVALUATE_POST_DEPOSIT",
      std::make_shared<EvaluatePostDepositState>(),
      {
          {outcomes::kContinueHarvest, outcomes::kContinueHarvest},
          {outcomes::kReturnHome, outcomes::kReturnHome},
      });

  return sm;
}

// =============================================================================
// Phase 3B: Stow, Cross Team Obstacle Zone Back, Touch Start Zone (+5 pts)
// =============================================================================
yasmin::StateMachine::SharedPtr build_return_home_sm(const FieldConfig &cfg) {
  auto sm = std::make_shared<yasmin::StateMachine>(yasmin::Outcomes{SUCCEED, ABORT, CANCEL});
  sm->set_description(
      "Phase 3B: Stow mechanism, cross team obstacle zone back, touch start zone (+5 pts), and stop.");

  sm->add_state(
      "PREP_OBSTACLE_ENTRY_HOME",
      std::make_shared<PrepareWaypointState>(
          "obstacle_entry_from_plant", "OBSTACLE_ENTRY", NavigateZone::Goal::PROFILE_NORMAL, "normal"),
      {
          {outcomes::kSucceed, "STOW_AND_APPROACH_OBSTACLE_CONCURRENCE"},
          {outcomes::kAbort, ABORT},
      });

  auto stow_and_approach = std::make_shared<yasmin::Concurrence>(
      yasmin::StateMap{
          {
              "NAV_TO_OBSTACLE_HOME",
              std::make_shared<NavigateZoneActionState>(
                  "/navigate_zone", false, std::nullopt, false,
                  cfg.action_wait_timeout_sec, cfg.nav_response_timeout_sec),
          },
          {
              "STOW_MECHANISM_HOME",
              std::make_shared<SetMechanismModeServiceState>(
                  SetMechanismMode::Request::MODE_STOWED,
                  0.0f,
                  "/set_mechanism_mode",
                  cfg.service_wait_timeout_sec,
                  cfg.service_response_timeout_sec),
          },
      },
      ABORT,
      yasmin::OutcomeMap{
          {
              SUCCEED,
              {
                  {"NAV_TO_OBSTACLE_HOME", SUCCEED},
                  {"STOW_MECHANISM_HOME", SUCCEED},
              },
          },
          {
              CANCEL,
              {
                  {"NAV_TO_OBSTACLE_HOME", CANCEL},
              },
          },
      });

  sm->add_state(
      "STOW_AND_APPROACH_OBSTACLE_CONCURRENCE",
      stow_and_approach,
      {
          {SUCCEED, "PREP_CROSS_OBSTACLE_HOME"},
          {CANCEL, CANCEL},
          {ABORT, ABORT},
      });

  sm->add_state(
      "PREP_CROSS_OBSTACLE_HOME",
      std::make_shared<PrepareWaypointState>(
          "obstacle_exit_to_start", "OBSTACLE", NavigateZone::Goal::PROFILE_CROSS_OBSTACLE, "obstacle"),
      {
          {outcomes::kSucceed, "CROSS_OBSTACLE_HOME"},
          {outcomes::kAbort, ABORT},
      });

  sm->add_state(
      "CROSS_OBSTACLE_HOME",
      std::make_shared<NavigateZoneActionState>(
          "/navigate_zone", false, false, false,
          cfg.action_wait_timeout_sec, cfg.nav_response_timeout_sec),
      {
          {SUCCEED, "PREP_TOUCH_START_ZONE"},
          {ABORT, ABORT},
          {CANCEL, CANCEL},
          {TIMEOUT, ABORT},
      });

  sm->add_state(
      "PREP_TOUCH_START_ZONE",
      std::make_shared<PrepareWaypointState>(
          "return_start_touch", "START_ZONE", NavigateZone::Goal::PROFILE_RETURN_START, "precision"),
      {
          {outcomes::kSucceed, "TOUCH_START_ZONE"},
          {outcomes::kAbort, ABORT},
      });

  sm->add_state(
      "TOUCH_START_ZONE",
      std::make_shared<NavigateZoneActionState>(
          "/navigate_zone", false, std::nullopt, true,
          cfg.action_wait_timeout_sec, cfg.nav_response_timeout_sec),
      {
          {SUCCEED, SUCCEED},
          {ABORT, ABORT},
          {CANCEL, CANCEL},
          {TIMEOUT, ABORT},
      });

  return sm;
}

// =============================================================================
// Root Hierarchical StateMachine Builder + Strict Validation
// =============================================================================
yasmin::StateMachine::SharedPtr build_changle_root_fsm(
    const FieldConfig &cfg,
    TransitionTelemetryCallback telemetry_cb,
    bool handle_sigint) {
  auto root = std::make_shared<yasmin::StateMachine>(
      yasmin::Outcomes{SUCCEED, outcomes::kEstop, outcomes::kMatchTimeup, ABORT},
      handle_sigint);
  root->set_description(
      "ROBOCON 2026 Changle Weiyang (长乐未秧) Root Hierarchical C++17 YASMIN 6.1.4 FSM");

  root->add_state(
      "BOOT_AND_LAUNCH_SM",
      build_boot_and_launch_sm(cfg),
      {
          {SUCCEED, "HARVEST_CYCLE_SM"},
          {outcomes::kEstop, "EMERGENCY_HALT_SM"},
          {CANCEL, "CLASSIFY_INTERRUPT"},
          {ABORT, "FAULT_HALT_SM"},
      });

  root->add_state(
      "HARVEST_CYCLE_SM",
      build_harvest_cycle_sm(cfg),
      {
          {outcomes::kGoDeposit, "DEPOSIT_SM"},
          {outcomes::kReturnHome, "RETURN_HOME_SM"},
          {CANCEL, "CLASSIFY_INTERRUPT"},
          {ABORT, "FAULT_HALT_SM"},
      });

  root->add_state(
      "DEPOSIT_SM",
      build_deposit_sm(cfg),
      {
          {outcomes::kContinueHarvest, "HARVEST_CYCLE_SM"},
          {outcomes::kReturnHome, "RETURN_HOME_SM"},
          {CANCEL, "CLASSIFY_INTERRUPT"},
          {ABORT, "FAULT_HALT_SM"},
      });

  root->add_state(
      "RETURN_HOME_SM",
      build_return_home_sm(cfg),
      {
          {SUCCEED, "NORMAL_FINISH_SM"},
          {CANCEL, "CLASSIFY_INTERRUPT"},
          {ABORT, "FAULT_HALT_SM"},
      });

  root->add_state(
      "CLASSIFY_INTERRUPT",
      std::make_shared<yasmin::CbState>(
          yasmin::Outcomes{outcomes::kEstop, outcomes::kMatchTimeup, CANCEL},
          classify_cancel_cb),
      {
          {outcomes::kEstop, "EMERGENCY_HALT_SM"},
          {outcomes::kMatchTimeup, "MATCH_TIMEUP_HALT_SM"},
          {CANCEL, "FAULT_HALT_SM"},
      });

  root->add_state(
      "NORMAL_FINISH_SM",
      build_safe_shutdown_sm(cfg, SUCCEED),
      {{SUCCEED, SUCCEED}});

  root->add_state(
      "MATCH_TIMEUP_HALT_SM",
      build_safe_shutdown_sm(cfg, outcomes::kMatchTimeup),
      {{outcomes::kMatchTimeup, outcomes::kMatchTimeup}});

  root->add_state(
      "EMERGENCY_HALT_SM",
      build_safe_shutdown_sm(cfg, outcomes::kEstop),
      {{outcomes::kEstop, outcomes::kEstop}});

  root->add_state(
      "FAULT_HALT_SM",
      build_safe_shutdown_sm(cfg, ABORT),
      {{ABORT, ABORT}});

  // Register YASMIN 6.1.4 lifecycle callbacks
  root->add_start_cb(
      [telemetry_cb](yasmin::Blackboard::SharedPtr bb, const std::string &start_state) {
        YASMIN_LOG_INFO("[FSM_LIFECYCLE] Root FSM started at state '%s'", start_state.c_str());
        if (telemetry_cb) {
          telemetry_cb(bb, "START", start_state, "init");
        }
      });

  root->add_transition_cb(
      [telemetry_cb](
          yasmin::Blackboard::SharedPtr bb,
          const std::string &from_state,
          const std::string &to_state,
          const std::string &outcome) {
        YASMIN_LOG_INFO(
            "[FSM_TRANSITION] %s --(%s)--> %s",
            from_state.c_str(), outcome.c_str(), to_state.c_str());
        if (telemetry_cb) {
          telemetry_cb(bb, from_state, to_state, outcome);
        }
      });

  root->add_end_cb(
      [telemetry_cb](yasmin::Blackboard::SharedPtr bb, const std::string &outcome) {
        YASMIN_LOG_INFO("[FSM_LIFECYCLE] Root FSM terminated with outcome '%s'", outcome.c_str());
        if (telemetry_cb) {
          telemetry_cb(bb, "ROOT", "END", outcome);
        }
      });

  // Strict validation guarantees all states/outcomes are wired cleanly before launch
  root->validate(true);
  return root;
}

}  // namespace changle_fsm
