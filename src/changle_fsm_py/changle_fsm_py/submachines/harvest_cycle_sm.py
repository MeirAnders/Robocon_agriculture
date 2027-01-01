"""Phase 2 Sub-FSM: Vine selection, parallel approach/pre-align, vision, force-safe detach, drop recovery, winding."""

from __future__ import annotations

from yasmin import Concurrence, StateMachine
from yasmin_ros.basic_outcomes import ABORT, CANCEL, SUCCEED, TIMEOUT

from changle_fsm_interfaces.action import NavigateZone
from changle_fsm_interfaces.srv import SetMechanismMode
from changle_fsm_py.constants import CROSSBAR_HEIGHT_M, FieldConfig, Outcomes
from changle_fsm_py.states import (
    ClampAndDetachActionState,
    DetectVineServiceState,
    EvaluatePostWindState,
    NavigateZoneActionState,
    PrepareGroundRecoveryState,
    PrepareWaypointState,
    SelectNextVineState,
    SetMechanismModeServiceState,
    WindVineActionState,
)


def _build_ground_recovery_sm(cfg: FieldConfig) -> StateMachine:
    """Nested sub-FSM handling Rule 4.3.3 dropped-vine ground pickup recovery."""
    rec_sm = StateMachine(outcomes={SUCCEED, Outcomes.SKIP_VINE, ABORT, CANCEL})
    rec_sm.set_description(
        "Rule 4.3.3 Ground Drop Recovery Sub-FSM: locate fallen vine on floor and re-clamp."
    )

    rec_sm.add_state(
        "PREP_GROUND_RECOVERY",
        PrepareGroundRecoveryState(),
        transitions={
            Outcomes.RETRY: "DETECT_DROPPED_VINE",
            Outcomes.SKIP_VINE: Outcomes.SKIP_VINE,
        },
    )

    rec_sm.add_state(
        "DETECT_DROPPED_VINE",
        DetectVineServiceState(
            wait_timeout=cfg.service_wait_timeout_sec,
            response_timeout=cfg.service_response_timeout_sec,
        ),
        transitions={
            Outcomes.FOUND: "PICKUP_DROPPED_VINE",
            Outcomes.NOT_FOUND: "DETECT_DROPPED_VINE",
            Outcomes.SKIP_VINE: Outcomes.SKIP_VINE,
            SUCCEED: "PICKUP_DROPPED_VINE",
            ABORT: Outcomes.SKIP_VINE,
            TIMEOUT: Outcomes.SKIP_VINE,
        },
    )

    rec_sm.add_state(
        "PICKUP_DROPPED_VINE",
        ClampAndDetachActionState(
            is_ground_recovery=True,
            wait_timeout=cfg.action_wait_timeout_sec,
            response_timeout=cfg.manip_response_timeout_sec,
        ),
        transitions={
            SUCCEED: SUCCEED,
            Outcomes.DROPPED: "PREP_GROUND_RECOVERY",
            Outcomes.GRASP_MISSED: "DETECT_DROPPED_VINE",
            Outcomes.OVERFORCE: Outcomes.SKIP_VINE,
            Outcomes.SKIP_VINE: Outcomes.SKIP_VINE,
            ABORT: ABORT,
            CANCEL: CANCEL,
            TIMEOUT: Outcomes.SKIP_VINE,
        },
    )

    return rec_sm


def build_harvest_cycle_sm(cfg: FieldConfig) -> StateMachine:
    """Build Phase 2 hierarchical StateMachine (`HARVEST_CYCLE_SM`).

    Supports single-vine or multi-vine batch harvesting (Rule 4.3.6), vision retries,
    anti-tear over-force protection (Rule 4.6.1(4)), dropped-vine floor recovery (Rule 4.3.3),
    and verified onboard coiling (+8 pts, Rule 4.3.4).
    """
    sm = StateMachine(
        outcomes={Outcomes.GO_DEPOSIT, Outcomes.RETURN_HOME, ABORT, CANCEL}
    )
    sm.set_description(
        "Phase 2: Autonomous planting-zone vine harvesting loop (Select -> Parallel Approach -> "
        "Detect -> Clamp/Detach [+Ground Recovery] -> Wind -> Strategy Evaluate)."
    )

    # 1. Select next unharvested vine slot (1..5) with endgame time guard
    sm.add_state(
        "SELECT_NEXT_VINE",
        SelectNextVineState(),
        transitions={
            Outcomes.VINE_SELECTED: "PREP_VINE_SLOT_NAV",
            Outcomes.GO_DEPOSIT: Outcomes.GO_DEPOSIT,
            Outcomes.ALL_VINES_DONE: Outcomes.RETURN_HOME,
        },
    )

    # 2. Compute precision target pose for current vine slot
    sm.add_state(
        "PREP_VINE_SLOT_NAV",
        PrepareWaypointState(
            waypoint_name="CURRENT_VINE",
            zone_name="PLANTING",
            motion_profile=NavigateZone.Goal.PROFILE_PRECISION,
            speed_mode="precision",
        ),
        transitions={
            Outcomes.SUCCEED: "APPROACH_AND_PREALIGN_CONCURRENCE",
            Outcomes.ABORT: ABORT,
        },
    )

    # 3. Parallel Concurrence: drive to vine slot || pre-align gripper to 800mm bar height
    approach_and_align = Concurrence(
        states={
            "NAV_TO_VINE_SLOT": NavigateZoneActionState(
                wait_timeout=cfg.action_wait_timeout_sec,
                response_timeout=cfg.nav_response_timeout_sec,
            ),
            "PREALIGN_GRIPPER_800MM": SetMechanismModeServiceState(
                target_mode=SetMechanismMode.Request.MODE_PREALIGN,
                target_height_m=CROSSBAR_HEIGHT_M,
                wait_timeout=cfg.service_wait_timeout_sec,
                response_timeout=cfg.service_response_timeout_sec,
            ),
        },
        default_outcome=ABORT,
        outcome_map={
            SUCCEED: {
                "NAV_TO_VINE_SLOT": SUCCEED,
                "PREALIGN_GRIPPER_800MM": SUCCEED,
            },
            CANCEL: {
                "NAV_TO_VINE_SLOT": CANCEL,
            },
        },
    )

    sm.add_state(
        "APPROACH_AND_PREALIGN_CONCURRENCE",
        approach_and_align,
        transitions={
            SUCCEED: "DETECT_HANGING_VINE",
            CANCEL: CANCEL,
            ABORT: ABORT,
        },
    )

    # 4. Vision localization of the 5mm PVC main stem on team crossbar
    sm.add_state(
        "DETECT_HANGING_VINE",
        DetectVineServiceState(
            wait_timeout=cfg.service_wait_timeout_sec,
            response_timeout=cfg.service_response_timeout_sec,
        ),
        transitions={
            Outcomes.FOUND: "CLAMP_AND_DETACH_VINE",
            Outcomes.NOT_FOUND: "DETECT_HANGING_VINE",
            Outcomes.SKIP_VINE: "EVALUATE_POST_WIND",
            SUCCEED: "CLAMP_AND_DETACH_VINE",
            ABORT: "EVALUATE_POST_WIND",
            TIMEOUT: "EVALUATE_POST_WIND",
        },
    )

    # 5. Force-safe clamping and 70-110N Velcro peeling (+5 pts)
    sm.add_state(
        "CLAMP_AND_DETACH_VINE",
        ClampAndDetachActionState(
            is_ground_recovery=False,
            wait_timeout=cfg.action_wait_timeout_sec,
            response_timeout=cfg.manip_response_timeout_sec,
        ),
        transitions={
            SUCCEED: "WIND_VINE",
            Outcomes.DROPPED: "GROUND_DROP_RECOVERY_SM",
            Outcomes.GRASP_MISSED: "DETECT_HANGING_VINE",
            Outcomes.OVERFORCE: "EVALUATE_POST_WIND",
            Outcomes.SKIP_VINE: "EVALUATE_POST_WIND",
            ABORT: ABORT,
            CANCEL: CANCEL,
            TIMEOUT: "EVALUATE_POST_WIND",
        },
    )

    # 6. Nested Sub-FSM for Rule 4.3.3 dropped vine ground pickup
    sm.add_state(
        "GROUND_DROP_RECOVERY_SM",
        _build_ground_recovery_sm(cfg),
        transitions={
            SUCCEED: "WIND_VINE",
            Outcomes.SKIP_VINE: "EVALUATE_POST_WIND",
            ABORT: ABORT,
            CANCEL: CANCEL,
        },
    )

    # 7. Onboard coiling & ground/bar clearance verification (+8 pts)
    sm.add_state(
        "WIND_VINE",
        WindVineActionState(
            wait_timeout=cfg.action_wait_timeout_sec,
            response_timeout=cfg.manip_response_timeout_sec,
        ),
        transitions={
            SUCCEED: "EVALUATE_POST_WIND",
            Outcomes.DROPPED: "GROUND_DROP_RECOVERY_SM",
            ABORT: ABORT,
            CANCEL: CANCEL,
            TIMEOUT: ABORT,
        },
    )

    # 8. Decide next step: continue batch harvest, go deposit, or return home
    sm.add_state(
        "EVALUATE_POST_WIND",
        EvaluatePostWindState(),
        transitions={
            Outcomes.CONTINUE_HARVEST: "SELECT_NEXT_VINE",
            Outcomes.GO_DEPOSIT: Outcomes.GO_DEPOSIT,
            Outcomes.RETURN_HOME: Outcomes.RETURN_HOME,
        },
    )

    return sm
