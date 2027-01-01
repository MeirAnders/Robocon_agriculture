"""Perception and match-strategy decision states."""

from __future__ import annotations

import time

import yasmin
from yasmin import Blackboard, State
from yasmin_ros import ServiceState
from yasmin_ros.basic_outcomes import ABORT, TIMEOUT

from changle_fsm_interfaces.srv import DetectVine
from changle_fsm_py.constants import (
    BBKeys,
    FieldConfig,
    Outcomes,
    decide_post_deposit_action,
    decide_post_wind_action,
)


def _remaining_match_time(blackboard: Blackboard) -> float:
    duration = float(blackboard[BBKeys.MATCH_DURATION])
    elapsed_before = float(blackboard[BBKeys.ELAPSED_BEFORE_RETRY])
    start_ts = float(blackboard[BBKeys.MATCH_START_TIME]) if BBKeys.MATCH_START_TIME in blackboard else 0.0
    live = (time.monotonic() - start_ts) if start_ts > 0.0 else 0.0
    return max(0.0, duration - (elapsed_before + live))


class SelectNextVineState(State):
    """Pick the next pending vine (1..5), resetting per-vine retry counters.

    Checks remaining match time so we never begin an unfinishable harvest cycle
    at the expense of returning to the start zone or depositing already-wound vines.
    """

    def __init__(self) -> None:
        super().__init__(
            {Outcomes.VINE_SELECTED, Outcomes.GO_DEPOSIT, Outcomes.ALL_VINES_DONE}
        )
        self.set_description(
            "Select next pending vine slot (1..5) and guard against endgame timeout."
        )
        self.add_input_key(BBKeys.PENDING_VINES, "Remaining unharvested vine IDs")
        self.add_input_key(BBKeys.CARRYING_VINES, "Currently carried coiled vine IDs")
        self.add_output_key(BBKeys.CURRENT_VINE_ID, "Selected vine ID for this cycle")
        self.add_output_key(BBKeys.DETECT_MODE, "Default hanging-bar vision mode")

    def execute(self, blackboard: Blackboard) -> str:
        cfg: FieldConfig = blackboard[BBKeys.FIELD_CONFIG]
        pending = list(blackboard[BBKeys.PENDING_VINES])
        carrying = list(blackboard[BBKeys.CARRYING_VINES])
        remaining = _remaining_match_time(blackboard)

        if not pending:
            if carrying:
                yasmin.YASMIN_LOG_INFO(
                    f"[SELECT_VINE] No pending vines left; depositing carried={carrying}."
                )
                return Outcomes.GO_DEPOSIT
            yasmin.YASMIN_LOG_INFO("[SELECT_VINE] All 5 team vines processed!")
            return Outcomes.ALL_VINES_DONE

        # Endgame guard: avoid starting a fresh vine if time is nearly exhausted
        min_needed = cfg.min_harvest_cycle_sec + cfg.endgame_return_reserve_sec
        if remaining < min_needed:
            if carrying and remaining >= cfg.min_deposit_trip_sec:
                yasmin.YASMIN_LOG_WARN(
                    f"[SELECT_VINE] Low time ({remaining:.1f}s); aborting new harvest to deposit {carrying}."
                )
                return Outcomes.GO_DEPOSIT
            yasmin.YASMIN_LOG_WARN(
                f"[SELECT_VINE] Low time ({remaining:.1f}s); transitioning to return-to-start."
            )
            return Outcomes.ALL_VINES_DONE

        next_id = pending[0]
        blackboard[BBKeys.CURRENT_VINE_ID] = next_id
        blackboard[BBKeys.DETECT_MODE] = DetectVine.Request.MODE_HANGING_BAR
        blackboard[BBKeys.DETECT_RETRY_COUNT] = 0
        blackboard[BBKeys.CLAMP_RETRY_COUNT] = 0
        blackboard[BBKeys.DROP_RECOVERY_COUNT] = 0

        yasmin.YASMIN_LOG_INFO(
            f"[SELECT_VINE] Selected vine #{next_id} | pending={pending} | "
            f"carrying={carrying} | remaining={remaining:.1f}s"
        )
        return Outcomes.VINE_SELECTED


class DetectVineServiceState(ServiceState):
    """Call vision service `/detect_vine` to localize main 5mm PVC stem.

    Supports both:
    - `MODE_HANGING_BAR`: normal vine hanging on the 800mm crossbar
    - `MODE_GROUND_DROP`: fallback search on floor after accidental drop (Rule 4.3.3)
    """

    def __init__(
        self,
        service_name: str = "/detect_vine",
        wait_timeout: int = 5,
        response_timeout: int = 5,
    ) -> None:
        super().__init__(
            DetectVine,
            service_name,
            self._create_request,
            {Outcomes.FOUND, Outcomes.NOT_FOUND, Outcomes.SKIP_VINE, ABORT, TIMEOUT},
            self._handle_response,
            None,
            wait_timeout,
            response_timeout,
        )
        self.set_description(
            "Invoke /detect_vine service to detect hanging or ground-dropped vine stem pose."
        )
        self.add_input_key(BBKeys.CURRENT_VINE_ID, "Target vine ID")
        self.add_input_key(BBKeys.DETECT_MODE, "0=HANGING_BAR, 1=GROUND_DROP")
        self.add_input_key(BBKeys.TEAM_COLOR, "Team color enforcing ROI mask")
        self.add_output_key(BBKeys.DETECTED_VINE_POSE, "Detected PoseStamped of 5mm PVC stem")

    def _create_request(self, blackboard: Blackboard) -> DetectVine.Request:
        req = DetectVine.Request()
        req.vine_id = int(blackboard[BBKeys.CURRENT_VINE_ID])
        req.search_mode = int(blackboard[BBKeys.DETECT_MODE])
        req.team_color = str(blackboard[BBKeys.TEAM_COLOR])
        mode_str = "GROUND_DROP" if req.search_mode == DetectVine.Request.MODE_GROUND_DROP else "HANGING_BAR"
        yasmin.YASMIN_LOG_INFO(
            f"[DETECT_VINE] Calling vision for vine #{req.vine_id} (mode={mode_str}, team={req.team_color})"
        )
        return req

    def _handle_response(
        self, blackboard: Blackboard, response: DetectVine.Response
    ) -> str:
        cfg: FieldConfig = blackboard[BBKeys.FIELD_CONFIG]
        vine_id = int(blackboard[BBKeys.CURRENT_VINE_ID])

        if response.found and response.vine.stem_intact:
            blackboard[BBKeys.DETECTED_VINE_POSE] = response.vine.stem_pose
            blackboard[BBKeys.DETECT_RETRY_COUNT] = 0
            yasmin.YASMIN_LOG_INFO(
                f"[DETECT_VINE] Found vine #{vine_id} (conf={response.vine.confidence:.2f})"
            )
            return Outcomes.FOUND

        retries = int(blackboard[BBKeys.DETECT_RETRY_COUNT]) + 1
        blackboard[BBKeys.DETECT_RETRY_COUNT] = retries
        yasmin.YASMIN_LOG_WARN(
            f"[DETECT_VINE] Vine #{vine_id} not found/intact (attempt {retries}/{cfg.max_detect_retries}): "
            f"{response.message}"
        )

        if retries >= cfg.max_detect_retries:
            # Remove unrecoverable vine from pending so robot doesn't stall the match
            pending = list(blackboard[BBKeys.PENDING_VINES])
            if vine_id in pending:
                pending.remove(vine_id)
                blackboard[BBKeys.PENDING_VINES] = pending
            skipped = list(blackboard[BBKeys.SKIPPED_VINES])
            if vine_id not in skipped:
                skipped.append(vine_id)
                blackboard[BBKeys.SKIPPED_VINES] = skipped
            yasmin.YASMIN_LOG_WARN(f"[DETECT_VINE] Skipping vine #{vine_id} to protect match throughput.")
            return Outcomes.SKIP_VINE

        return Outcomes.NOT_FOUND


class EvaluatePostWindState(State):
    """Decide next strategic action after winding (or skipping) a vine."""

    def __init__(self) -> None:
        super().__init__(
            {Outcomes.CONTINUE_HARVEST, Outcomes.GO_DEPOSIT, Outcomes.RETURN_HOME}
        )
        self.set_description(
            "Evaluate carry capacity, remaining vines, and 300s clock after harvest cycle."
        )
        self.add_input_key(BBKeys.PENDING_VINES, "Remaining unharvested vines")
        self.add_input_key(BBKeys.CARRYING_VINES, "Currently coiled vines onboard")

    def execute(self, blackboard: Blackboard) -> str:
        cfg: FieldConfig = blackboard[BBKeys.FIELD_CONFIG]
        pending = list(blackboard[BBKeys.PENDING_VINES])
        carrying = list(blackboard[BBKeys.CARRYING_VINES])
        remaining = _remaining_match_time(blackboard)

        decision = decide_post_wind_action(
            pending_vines=pending,
            carrying_vines=carrying,
            max_carry_capacity=cfg.max_carry_capacity,
            remaining_sec=remaining,
            cfg=cfg,
        )
        yasmin.YASMIN_LOG_INFO(
            f"[EVAL_POST_WIND] Decision={decision} | pending={pending} | "
            f"carrying={carrying}/{cfg.max_carry_capacity} | remaining={remaining:.1f}s"
        )
        return decision


class EvaluatePostDepositState(State):
    """Decide after placing vines in the deposit box: harvest again or return to start."""

    def __init__(self) -> None:
        super().__init__({Outcomes.CONTINUE_HARVEST, Outcomes.RETURN_HOME})
        self.set_description(
            "Decide after deposit whether to return to planting zone or return home."
        )
        self.add_input_key(BBKeys.PENDING_VINES, "Remaining unharvested vines")

    def execute(self, blackboard: Blackboard) -> str:
        cfg: FieldConfig = blackboard[BBKeys.FIELD_CONFIG]
        pending = list(blackboard[BBKeys.PENDING_VINES])
        remaining = _remaining_match_time(blackboard)

        decision = decide_post_deposit_action(
            pending_vines=pending,
            remaining_sec=remaining,
            cfg=cfg,
        )
        yasmin.YASMIN_LOG_INFO(
            f"[EVAL_POST_DEPOSIT] Decision={decision} | pending={pending} | remaining={remaining:.1f}s"
        )
        return decision
