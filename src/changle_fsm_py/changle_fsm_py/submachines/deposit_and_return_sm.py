"""Phase 3 Sub-FSM: Deposit coiled vine(s) into 300mm platform box & Autonomous Return to Start Zone."""

from __future__ import annotations

from yasmin import Concurrence, StateMachine
from yasmin_ros.basic_outcomes import ABORT, CANCEL, SUCCEED, TIMEOUT

from changle_fsm_interfaces.action import NavigateZone
from changle_fsm_interfaces.srv import SetMechanismMode
from changle_fsm_py.constants import DEPOSIT_PLATFORM_HEIGHT_M, FieldConfig, Outcomes
from changle_fsm_py.states import (
    EvaluatePostDepositState,
    NavigateZoneActionState,
    PlaceVineActionState,
    PrepareWaypointState,
    SetMechanismModeServiceState,
)


def build_deposit_and_return_sm(cfg: FieldConfig) -> StateMachine:
    """Build Phase 3 hierarchical StateMachine (`DEPOSIT_AND_RETURN_SM`).

    Exposes two entry modes via separate builders or outcomes:
    - Full deposit trip (`DEPOSIT_SM`): approach deposit box + align 300mm height ->
      gentle non-throwing release (+7 pts/vine) -> decide CONTINUE_HARVEST vs RETURN_HOME.
    """
    sm = StateMachine(
        outcomes={Outcomes.CONTINUE_HARVEST, Outcomes.RETURN_HOME, ABORT, CANCEL}
    )
    sm.set_description(
        "Phase 3A: Navigate to team deposit box (300mm platform), gently release coiled vines (+7 pts/vine), "
        "and decide whether to harvest another cycle or return home."
    )

    sm.add_state(
        "PREP_DEPOSIT_APPROACH",
        PrepareWaypointState(
            waypoint_name="deposit_approach",
            zone_name="DEPOSIT_APPROACH",
            motion_profile=NavigateZone.Goal.PROFILE_NORMAL,
            speed_mode="normal",
        ),
        transitions={
            Outcomes.SUCCEED: "APPROACH_AND_PREP_DEPOSIT_CONCURRENCE",
            Outcomes.ABORT: ABORT,
        },
    )

    # Parallel Concurrence: drive to deposit approach || elevate mechanism to 300mm box height
    approach_deposit = Concurrence(
        states={
            "NAV_TO_DEPOSIT_APPROACH": NavigateZoneActionState(
                wait_timeout=cfg.action_wait_timeout_sec,
                response_timeout=cfg.nav_response_timeout_sec,
            ),
            "ALIGN_DEPOSIT_300MM": SetMechanismModeServiceState(
                target_mode=SetMechanismMode.Request.MODE_DEPOSIT_READY,
                target_height_m=DEPOSIT_PLATFORM_HEIGHT_M,
                wait_timeout=cfg.service_wait_timeout_sec,
                response_timeout=cfg.service_response_timeout_sec,
            ),
        },
        default_outcome=ABORT,
        outcome_map={
            SUCCEED: {
                "NAV_TO_DEPOSIT_APPROACH": SUCCEED,
                "ALIGN_DEPOSIT_300MM": SUCCEED,
            },
            CANCEL: {
                "NAV_TO_DEPOSIT_APPROACH": CANCEL,
            },
        },
    )

    sm.add_state(
        "APPROACH_AND_PREP_DEPOSIT_CONCURRENCE",
        approach_deposit,
        transitions={
            SUCCEED: "PREP_DEPOSIT_PRECISION",
            CANCEL: CANCEL,
            ABORT: ABORT,
        },
    )

    sm.add_state(
        "PREP_DEPOSIT_PRECISION",
        PrepareWaypointState(
            waypoint_name="deposit_box_pose",
            zone_name="DEPOSIT_BOX",
            motion_profile=NavigateZone.Goal.PROFILE_PRECISION,
            speed_mode="precision",
        ),
        transitions={
            Outcomes.SUCCEED: "NAV_TO_DEPOSIT_BOX",
            Outcomes.ABORT: ABORT,
        },
    )

    sm.add_state(
        "NAV_TO_DEPOSIT_BOX",
        NavigateZoneActionState(
            wait_timeout=cfg.action_wait_timeout_sec,
            response_timeout=cfg.nav_response_timeout_sec,
        ),
        transitions={
            SUCCEED: "PLACE_VINE_IN_BOX",
            ABORT: ABORT,
            CANCEL: CANCEL,
            TIMEOUT: ABORT,
        },
    )

    sm.add_state(
        "PLACE_VINE_IN_BOX",
        PlaceVineActionState(
            wait_timeout=cfg.action_wait_timeout_sec,
            response_timeout=cfg.manip_response_timeout_sec,
        ),
        transitions={
            SUCCEED: "EVALUATE_POST_DEPOSIT",
            ABORT: ABORT,
            CANCEL: CANCEL,
            TIMEOUT: ABORT,
        },
    )

    sm.add_state(
        "EVALUATE_POST_DEPOSIT",
        EvaluatePostDepositState(),
        transitions={
            Outcomes.CONTINUE_HARVEST: Outcomes.CONTINUE_HARVEST,
            Outcomes.RETURN_HOME: Outcomes.RETURN_HOME,
        },
    )

    return sm


def build_return_home_sm(cfg: FieldConfig) -> StateMachine:
    """Build Phase 3B Sub-FSM (`RETURN_HOME_SM`): Cross team obstacle zone -> Touch Start Zone (+5 pts) -> Stop.

    Rules covered:
    - Rule 2.3.3: Must return via team's own obstacle zone (never cross divider fence).
    - Rule 4.3.7: Upon completing all vines (or endgame), autonomously return to touch start zone & stop.
    """
    sm = StateMachine(outcomes={SUCCEED, ABORT, CANCEL})
    sm.set_description(
        "Phase 3B: Stow mechanism, cross team obstacle zone back toward start, touch start zone (+5 pts), and stop."
    )

    sm.add_state(
        "PREP_OBSTACLE_ENTRY_HOME",
        PrepareWaypointState(
            waypoint_name="obstacle_entry_from_plant",
            zone_name="OBSTACLE_ENTRY",
            motion_profile=NavigateZone.Goal.PROFILE_NORMAL,
            speed_mode="normal",
        ),
        transitions={
            Outcomes.SUCCEED: "STOW_AND_APPROACH_OBSTACLE_CONCURRENCE",
            Outcomes.ABORT: ABORT,
        },
    )

    # Parallel Concurrence: drive to obstacle entry || stow mechanism safely
    stow_and_approach = Concurrence(
        states={
            "NAV_TO_OBSTACLE_HOME": NavigateZoneActionState(
                wait_timeout=cfg.action_wait_timeout_sec,
                response_timeout=cfg.nav_response_timeout_sec,
            ),
            "STOW_MECHANISM_HOME": SetMechanismModeServiceState(
                target_mode=SetMechanismMode.Request.MODE_STOWED,
                target_height_m=0.0,
                wait_timeout=cfg.service_wait_timeout_sec,
                response_timeout=cfg.service_response_timeout_sec,
            ),
        },
        default_outcome=ABORT,
        outcome_map={
            SUCCEED: {
                "NAV_TO_OBSTACLE_HOME": SUCCEED,
                "STOW_MECHANISM_HOME": SUCCEED,
            },
            CANCEL: {
                "NAV_TO_OBSTACLE_HOME": CANCEL,
            },
        },
    )

    sm.add_state(
        "STOW_AND_APPROACH_OBSTACLE_CONCURRENCE",
        stow_and_approach,
        transitions={
            SUCCEED: "PREP_CROSS_OBSTACLE_HOME",
            CANCEL: CANCEL,
            ABORT: ABORT,
        },
    )

    sm.add_state(
        "PREP_CROSS_OBSTACLE_HOME",
        PrepareWaypointState(
            waypoint_name="obstacle_exit_to_start",
            zone_name="OBSTACLE",
            motion_profile=NavigateZone.Goal.PROFILE_CROSS_OBSTACLE,
            speed_mode="obstacle",
        ),
        transitions={
            Outcomes.SUCCEED: "CROSS_OBSTACLE_HOME",
            Outcomes.ABORT: ABORT,
        },
    )

    sm.add_state(
        "CROSS_OBSTACLE_HOME",
        NavigateZoneActionState(
            mark_at_planting=False,
            wait_timeout=cfg.action_wait_timeout_sec,
            response_timeout=cfg.nav_response_timeout_sec,
        ),
        transitions={
            SUCCEED: "PREP_TOUCH_START_ZONE",
            ABORT: ABORT,
            CANCEL: CANCEL,
            TIMEOUT: ABORT,
        },
    )

    sm.add_state(
        "PREP_TOUCH_START_ZONE",
        PrepareWaypointState(
            waypoint_name="return_start_touch",
            zone_name="START_ZONE",
            motion_profile=NavigateZone.Goal.PROFILE_RETURN_START,
            speed_mode="precision",
        ),
        transitions={
            Outcomes.SUCCEED: "TOUCH_START_ZONE",
            Outcomes.ABORT: ABORT,
        },
    )

    sm.add_state(
        "TOUCH_START_ZONE",
        NavigateZoneActionState(
            mark_returned_start=True,
            wait_timeout=cfg.action_wait_timeout_sec,
            response_timeout=cfg.nav_response_timeout_sec,
        ),
        transitions={
            SUCCEED: SUCCEED,
            ABORT: ABORT,
            CANCEL: CANCEL,
            TIMEOUT: ABORT,
        },
    )

    return sm
