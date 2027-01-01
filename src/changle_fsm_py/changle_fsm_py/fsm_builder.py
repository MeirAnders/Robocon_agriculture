"""Root YASMIN 6.1.4 Hierarchical StateMachine builder with telemetry hooks & strict validation."""

from __future__ import annotations

from typing import Callable, Optional

import yasmin
from yasmin import Blackboard, CbState, StateMachine
from yasmin_ros.basic_outcomes import ABORT, CANCEL, SUCCEED, TIMEOUT

from changle_fsm_interfaces.srv import SetMechanismMode
from changle_fsm_py.constants import BBKeys, FieldConfig, Outcomes
from changle_fsm_py.states import (
    EmergencyStopVelocityState,
    MatchSummaryState,
    SetMechanismModeServiceState,
)
from changle_fsm_py.submachines import (
    build_boot_and_launch_sm,
    build_deposit_and_return_sm,
    build_harvest_cycle_sm,
    build_return_home_sm,
)

TransitionTelemetryCallback = Callable[[Blackboard, str, str, str], None]


def _build_safe_shutdown_sm(cfg: FieldConfig, final_outcome: str) -> StateMachine:
    """Nested terminal shutdown sequence: zero /cmd_vel -> lock actuators -> print match report."""
    sm = StateMachine(outcomes={final_outcome})
    sm.set_description(
        "Immediate safe stop sequence: halt chassis velocity, engage actuator safe-stop, and log Score A."
    )

    sm.add_state(
        "ZERO_CHASSIS_VELOCITY",
        EmergencyStopVelocityState(),
        transitions={SUCCEED: "LOCK_MECHANISM_SAFE_STOP"},
    )

    sm.add_state(
        "LOCK_MECHANISM_SAFE_STOP",
        SetMechanismModeServiceState(
            target_mode=SetMechanismMode.Request.MODE_SAFE_STOP,
            target_height_m=0.0,
            wait_timeout=min(2, cfg.service_wait_timeout_sec),
            response_timeout=min(2, cfg.service_response_timeout_sec),
        ),
        transitions={
            SUCCEED: "LOG_MATCH_SUMMARY",
            ABORT: "LOG_MATCH_SUMMARY",
            TIMEOUT: "LOG_MATCH_SUMMARY",
        },
    )

    sm.add_state(
        "LOG_MATCH_SUMMARY",
        MatchSummaryState(final_outcome=final_outcome),
        transitions={final_outcome: final_outcome},
    )

    return sm


def _classify_cancel_cb(blackboard: Blackboard) -> str:
    """Classify why the active mission sub-FSM was canceled (E-Stop vs Match Timeup vs External)."""
    reason = blackboard[BBKeys.STOP_REASON] if BBKeys.STOP_REASON in blackboard else ""
    if reason == "ESTOP" or (BBKeys.ESTOP_ACTIVE in blackboard and blackboard[BBKeys.ESTOP_ACTIVE]):
        blackboard[BBKeys.STOP_REASON] = "ESTOP"
        yasmin.YASMIN_LOG_ERROR("[CLASSIFY_CANCEL] Triggered by E-Stop (Rule 3.6 / 5.1)!")
        return Outcomes.ESTOP
    if reason == "MATCH_TIMEOUT" or (
        BBKeys.MATCH_STOP_REQUESTED in blackboard and blackboard[BBKeys.MATCH_STOP_REQUESTED]
    ):
        blackboard[BBKeys.STOP_REASON] = "MATCH_TIMEOUT"
        yasmin.YASMIN_LOG_WARN("[CLASSIFY_CANCEL] Triggered by 300s Match End (Rule 4.3.10)!")
        return Outcomes.MATCH_TIMEUP
    blackboard[BBKeys.STOP_REASON] = reason or "CANCELED"
    return CANCEL


def build_changle_root_fsm(
    cfg: FieldConfig,
    telemetry_cb: Optional[TransitionTelemetryCallback] = None,
    handle_sigint: bool = True,
) -> StateMachine:
    """Assemble and strictly validate the complete ROBOCON 2026 《长乐未秧》 Root FSM.

    Hierarchy:
      ROOT_SM
      ├── BOOT_AND_LAUNCH_SM
      │   └── DEPLOY_AND_CROSS_CONCURRENCE (Concurrence)
      ├── HARVEST_CYCLE_SM
      │   ├── APPROACH_AND_PREALIGN_CONCURRENCE (Concurrence)
      │   └── GROUND_DROP_RECOVERY_SM (Nested Sub-FSM)
      ├── DEPOSIT_SM
      │   └── APPROACH_AND_PREP_DEPOSIT_CONCURRENCE (Concurrence)
      ├── RETURN_HOME_SM
      │   └── STOW_AND_APPROACH_OBSTACLE_CONCURRENCE (Concurrence)
      ├── CLASSIFY_INTERRUPT (CbState)
      ├── NORMAL_FINISH_SM (Safe halt + Score A summary)
      └── EMERGENCY_HALT_SM (Immediate zero-vel + safe-stop + Score A summary)
    """
    root = StateMachine(
        outcomes={SUCCEED, Outcomes.ESTOP, Outcomes.MATCH_TIMEUP, ABORT},
        handle_sigint=handle_sigint,
    )
    root.set_description(
        "ROBOCON 2026 Changle Weiyang (长乐未秧) Root Hierarchical YASMIN 6.1.4 State Machine"
    )

    # Phase 1: Boot, pre-check, referee start, exit start zone (+5), deploy & cross obstacle
    root.add_state(
        "BOOT_AND_LAUNCH_SM",
        build_boot_and_launch_sm(cfg),
        transitions={
            SUCCEED: "HARVEST_CYCLE_SM",
            Outcomes.ESTOP: "EMERGENCY_HALT_SM",
            CANCEL: "CLASSIFY_INTERRUPT",
            ABORT: "FAULT_HALT_SM",
        },
    )

    # Phase 2: Autonomous harvesting cycle (supports 1..5 batching & ground drop recovery)
    root.add_state(
        "HARVEST_CYCLE_SM",
        build_harvest_cycle_sm(cfg),
        transitions={
            Outcomes.GO_DEPOSIT: "DEPOSIT_SM",
            Outcomes.RETURN_HOME: "RETURN_HOME_SM",
            CANCEL: "CLASSIFY_INTERRUPT",
            ABORT: "FAULT_HALT_SM",
        },
    )

    # Phase 3A: Deposit coiled vines into 300mm box (+7 pts/vine) and decide next cycle
    root.add_state(
        "DEPOSIT_SM",
        build_deposit_and_return_sm(cfg),
        transitions={
            Outcomes.CONTINUE_HARVEST: "HARVEST_CYCLE_SM",
            Outcomes.RETURN_HOME: "RETURN_HOME_SM",
            CANCEL: "CLASSIFY_INTERRUPT",
            ABORT: "FAULT_HALT_SM",
        },
    )

    # Phase 3B: Stow, cross team obstacle back, touch start zone (+5 pts)
    root.add_state(
        "RETURN_HOME_SM",
        build_return_home_sm(cfg),
        transitions={
            SUCCEED: "NORMAL_FINISH_SM",
            CANCEL: "CLASSIFY_INTERRUPT",
            ABORT: "FAULT_HALT_SM",
        },
    )

    # Interrupt classifier using YASMIN CbState
    root.add_state(
        "CLASSIFY_INTERRUPT",
        CbState(
            {Outcomes.ESTOP, Outcomes.MATCH_TIMEUP, CANCEL},
            _classify_cancel_cb,
        ),
        transitions={
            Outcomes.ESTOP: "EMERGENCY_HALT_SM",
            Outcomes.MATCH_TIMEUP: "MATCH_TIMEUP_HALT_SM",
            CANCEL: "FAULT_HALT_SM",
        },
    )

    # Clean terminal states guaranteeing immediate actuator & chassis stop
    root.add_state(
        "NORMAL_FINISH_SM",
        _build_safe_shutdown_sm(cfg, final_outcome=SUCCEED),
        transitions={SUCCEED: SUCCEED},
    )
    root.add_state(
        "MATCH_TIMEUP_HALT_SM",
        _build_safe_shutdown_sm(cfg, final_outcome=Outcomes.MATCH_TIMEUP),
        transitions={Outcomes.MATCH_TIMEUP: Outcomes.MATCH_TIMEUP},
    )
    root.add_state(
        "EMERGENCY_HALT_SM",
        _build_safe_shutdown_sm(cfg, final_outcome=Outcomes.ESTOP),
        transitions={Outcomes.ESTOP: Outcomes.ESTOP},
    )
    root.add_state(
        "FAULT_HALT_SM",
        _build_safe_shutdown_sm(cfg, final_outcome=ABORT),
        transitions={ABORT: ABORT},
    )

    # Register YASMIN 6.1.4 lifecycle callbacks for observability and telemetry
    def _on_start(bb: Blackboard, start_state: str) -> None:
        yasmin.YASMIN_LOG_INFO(f"[FSM_LIFECYCLE] Root FSM started at state '{start_state}'")
        if telemetry_cb is not None:
            telemetry_cb(bb, "START", start_state, "init")

    def _on_transition(
        bb: Blackboard, from_state: str, to_state: str, outcome: str
    ) -> None:
        yasmin.YASMIN_LOG_INFO(
            f"[FSM_TRANSITION] {from_state} --({outcome})--> {to_state}"
        )
        if telemetry_cb is not None:
            telemetry_cb(bb, from_state, to_state, outcome)

    def _on_end(bb: Blackboard, outcome: str) -> None:
        yasmin.YASMIN_LOG_INFO(f"[FSM_LIFECYCLE] Root FSM terminated with outcome '{outcome}'")
        if telemetry_cb is not None:
            telemetry_cb(bb, "ROOT", "END", outcome)

    root.add_start_cb(_on_start)
    root.add_transition_cb(_on_transition)
    root.add_end_cb(_on_end)

    # Strict validation ensures no dangling states or unhandled outcomes at startup
    root.validate(strict_mode=True)
    return root
