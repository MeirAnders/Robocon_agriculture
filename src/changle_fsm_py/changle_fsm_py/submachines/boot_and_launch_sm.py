"""Phase 1 Sub-FSM: Pre-check -> Wait Referee Start -> Leave Start Zone -> Parallel Deploy & Obstacle Cross."""

from __future__ import annotations

from yasmin import Concurrence, StateMachine
from yasmin_ros.basic_outcomes import ABORT, CANCEL, SUCCEED, TIMEOUT

from changle_fsm_interfaces.action import NavigateZone
from changle_fsm_interfaces.srv import SetMechanismMode
from changle_fsm_py.constants import CROSSBAR_HEIGHT_M, FieldConfig, Outcomes
from changle_fsm_py.states import (
    NavigateZoneActionState,
    PreCheckState,
    PrepareWaypointState,
    SetMechanismModeServiceState,
    WaitStartMonitorState,
)


def build_boot_and_launch_sm(cfg: FieldConfig) -> StateMachine:
    """Build Phase 1 hierarchical StateMachine (`BOOT_AND_LAUNCH_SM`).

    Flow:
      PRE_CHECK -> ENSURE_STOWED_800MM -> WAIT_REFEREE_START
      -> PREP_LEAVE_START -> LEAVE_START_ZONE (+5 pts)
      -> PREP_CROSS_OBSTACLE -> DEPLOY_AND_CROSS_CONCURRENCE (Concurrence:
           CROSS_OBSTACLE_TO_PLANT || DEPLOY_MECHANISM_1200MM)
    """
    sm = StateMachine(outcomes={SUCCEED, ABORT, CANCEL, Outcomes.ESTOP})
    sm.set_description(
        "Phase 1: Pre-match self-check, await start command, exit 800mm start zone (+5 pts), "
        "and concurrently deploy mechanism (<=1200mm) while crossing team obstacle zone."
    )

    # 1. Pre-match diagnostics & retry initialization
    sm.add_state(
        "PRE_CHECK",
        PreCheckState(),
        transitions={
            Outcomes.SUCCEED: "ENSURE_STOWED_800MM",
            Outcomes.ABORT: ABORT,
            Outcomes.ESTOP: Outcomes.ESTOP,
        },
    )

    # 2. Confirm mechanism is folded within 800x800x800mm prior to referee start (Rule 3.2)
    sm.add_state(
        "ENSURE_STOWED_800MM",
        SetMechanismModeServiceState(
            target_mode=SetMechanismMode.Request.MODE_STOWED,
            target_height_m=0.0,
            wait_timeout=cfg.service_wait_timeout_sec,
            response_timeout=cfg.service_response_timeout_sec,
        ),
        transitions={
            SUCCEED: "WAIT_REFEREE_START",
            ABORT: ABORT,
            TIMEOUT: ABORT,
        },
    )

    # 3. Wait for referee 'Match Start' command (Rule 4.2.1)
    wait_transitions = {
        Outcomes.START_SIGNAL: "PREP_LEAVE_START",
        Outcomes.RETRY: "WAIT_REFEREE_START",
        CANCEL: CANCEL,
    }
    if cfg.start_signal_timeout_sec > 0:
        wait_transitions[TIMEOUT] = ABORT

    sm.add_state(
        "WAIT_REFEREE_START",
        WaitStartMonitorState(timeout=cfg.start_signal_timeout_sec),
        transitions=wait_transitions,
    )

    # 4. Completely exit team 800x800mm start zone (+5 pts, Rule 4.5.1)
    sm.add_state(
        "PREP_LEAVE_START",
        PrepareWaypointState(
            waypoint_name="leave_start_exit",
            zone_name="START_EXIT",
            motion_profile=NavigateZone.Goal.PROFILE_LEAVE_START,
            speed_mode="normal",
        ),
        transitions={
            Outcomes.SUCCEED: "LEAVE_START_ZONE",
            Outcomes.ABORT: ABORT,
        },
    )

    sm.add_state(
        "LEAVE_START_ZONE",
        NavigateZoneActionState(
            mark_left_start=True,
            wait_timeout=cfg.action_wait_timeout_sec,
            response_timeout=cfg.nav_response_timeout_sec,
        ),
        transitions={
            SUCCEED: "PREP_CROSS_OBSTACLE",
            ABORT: ABORT,
            CANCEL: CANCEL,
            TIMEOUT: ABORT,
        },
    )

    # 5. Prepare obstacle crossing target (3x12mm bumps, Rule 2.3)
    sm.add_state(
        "PREP_CROSS_OBSTACLE",
        PrepareWaypointState(
            waypoint_name="obstacle_exit_to_plant",
            zone_name="OBSTACLE",
            motion_profile=NavigateZone.Goal.PROFILE_CROSS_OBSTACLE,
            speed_mode="obstacle",
        ),
        transitions={
            Outcomes.SUCCEED: "DEPLOY_AND_CROSS_CONCURRENCE",
            Outcomes.ABORT: ABORT,
        },
    )

    # 6. Parallel execution via YASMIN Concurrence:
    #    Slowly cross obstacle strips while deploying harvesting mechanism (<=1200mm, Rule 3.3)
    deploy_and_cross = Concurrence(
        states={
            "CROSS_OBSTACLE_TO_PLANT": NavigateZoneActionState(
                mark_at_planting=True,
                wait_timeout=cfg.action_wait_timeout_sec,
                response_timeout=cfg.nav_response_timeout_sec,
            ),
            "DEPLOY_MECHANISM_1200MM": SetMechanismModeServiceState(
                target_mode=SetMechanismMode.Request.MODE_DEPLOYED,
                target_height_m=CROSSBAR_HEIGHT_M,
                wait_timeout=cfg.service_wait_timeout_sec,
                response_timeout=cfg.service_response_timeout_sec,
            ),
        },
        default_outcome=ABORT,
        outcome_map={
            SUCCEED: {
                "CROSS_OBSTACLE_TO_PLANT": SUCCEED,
                "DEPLOY_MECHANISM_1200MM": SUCCEED,
            },
            CANCEL: {
                "CROSS_OBSTACLE_TO_PLANT": CANCEL,
            },
        },
    )

    sm.add_state(
        "DEPLOY_AND_CROSS_CONCURRENCE",
        deploy_and_cross,
        transitions={
            SUCCEED: SUCCEED,
            CANCEL: CANCEL,
            ABORT: ABORT,
        },
    )

    return sm
