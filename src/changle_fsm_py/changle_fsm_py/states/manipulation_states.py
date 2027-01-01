"""Manipulation states: mechanism envelope control, force-safe clamp/detach, winding, deposit."""

from __future__ import annotations

import yasmin
from yasmin import Blackboard, State
from yasmin_ros import ActionState, ServiceState
from yasmin_ros.basic_outcomes import ABORT, CANCEL, SUCCEED, TIMEOUT

from changle_fsm_interfaces.action import ClampAndDetachVine, PlaceVine, WindVine
from changle_fsm_interfaces.srv import DetectVine, SetMechanismMode
from changle_fsm_py.constants import (
    BBKeys,
    DEPOSIT_PLATFORM_HEIGHT_M,
    FieldConfig,
    Outcomes,
)
from changle_fsm_py.states.navigation_states import field_pose_to_pose_stamped


class SetMechanismModeServiceState(ServiceState):
    """Switch mechanism mode (STOWED<=800mm / DEPLOYED<=1200mm / PREALIGN / DEPOSIT_READY / SAFE_STOP)."""

    def __init__(
        self,
        target_mode: int,
        target_height_m: float = 0.0,
        service_name: str = "/set_mechanism_mode",
        wait_timeout: int = 5,
        response_timeout: int = 10,
    ) -> None:
        super().__init__(
            SetMechanismMode,
            service_name,
            self._create_request,
            {SUCCEED, ABORT, TIMEOUT},
            self._handle_response,
            None,
            wait_timeout,
            response_timeout,
        )
        self._target_mode = target_mode
        self._target_height_m = target_height_m
        self.set_description(
            f"Switch mechanism mode to {target_mode} (Rule 3.2/3.3 size envelope compliance)."
        )
        self.add_output_key(BBKeys.MECHANISM_MODE, "Confirmed active mechanism mode")

    def _create_request(self, blackboard: Blackboard) -> SetMechanismMode.Request:
        req = SetMechanismMode.Request()
        req.target_mode = int(self._target_mode)
        req.target_height_m = float(self._target_height_m)
        yasmin.YASMIN_LOG_INFO(
            f"[MECHANISM] Requesting mode={req.target_mode}, height={req.target_height_m:.2f}m"
        )
        return req

    def _handle_response(
        self, blackboard: Blackboard, response: SetMechanismMode.Response
    ) -> str:
        if response.success and response.within_size_limit:
            blackboard[BBKeys.MECHANISM_MODE] = int(response.current_mode)
            yasmin.YASMIN_LOG_INFO(
                f"[MECHANISM] Mode {response.current_mode} confirmed within size limit."
            )
            return SUCCEED
        yasmin.YASMIN_LOG_ERROR(
            f"[MECHANISM] Mode switch failed (within_limit={response.within_size_limit}): {response.message}"
        )
        return ABORT


class ClampAndDetachActionState(ActionState):
    """Clamp 5mm PVC main stem and peel bottom Velcro (70-110N) safely without tearing.

    Rules covered:
    - Rule 2.6.2: Ground Velcro separation force 70N~110N.
    - Rule 4.3.3: Clamping ONLY (no hooking, cutting, suction); ground pickup allowed if dropped.
    - Rule 4.6.1(4): Tearing vine incurs -10 pts penalty -> abort on over-force.
    - Rule 4.5.1: Clean detachment grants +5 pts per vine.
    """

    def __init__(
        self,
        is_ground_recovery: bool = False,
        action_name: str = "/clamp_and_detach_vine",
        wait_timeout: int = 10,
        response_timeout: int = 25,
    ) -> None:
        super().__init__(
            ClampAndDetachVine,
            action_name,
            self._create_goal,
            {
                SUCCEED,
                Outcomes.DROPPED,
                Outcomes.GRASP_MISSED,
                Outcomes.OVERFORCE,
                Outcomes.SKIP_VINE,
                ABORT,
                CANCEL,
                TIMEOUT,
            },
            self._handle_result,
            self._handle_feedback,
            None,
            wait_timeout,
            response_timeout,
        )
        self._is_ground_recovery = is_ground_recovery
        self.set_description(
            "Force-controlled clamp & Velcro detachment (70-110N peel, anti-tear protection)."
        )
        self.add_input_key(BBKeys.CURRENT_VINE_ID, "Active vine ID (1..5)")
        self.add_input_key(BBKeys.DETECTED_VINE_POSE, "Vision PoseStamped of target stem")
        self.add_output_key(BBKeys.DETACHED_COUNT, "Incremented upon successful detachment")

    def _create_goal(self, blackboard: Blackboard) -> ClampAndDetachVine.Goal:
        cfg: FieldConfig = blackboard[BBKeys.FIELD_CONFIG]
        goal = ClampAndDetachVine.Goal()
        goal.vine_id = int(blackboard[BBKeys.CURRENT_VINE_ID])
        goal.is_ground_recovery = self._is_ground_recovery
        goal.grasp_pose = blackboard[BBKeys.DETECTED_VINE_POSE]
        goal.max_pull_force_n = float(cfg.max_pull_force_n)
        goal.min_detach_force_n = float(cfg.min_detach_force_n)
        yasmin.YASMIN_LOG_INFO(
            f"[CLAMP_DETACH] Starting clamp for vine #{goal.vine_id} "
            f"(ground_recovery={goal.is_ground_recovery}, F_max={goal.max_pull_force_n:.1f}N)"
        )
        return goal

    def _handle_feedback(
        self, blackboard: Blackboard, feedback: ClampAndDetachVine.Feedback
    ) -> None:
        yasmin.YASMIN_LOG_DEBUG(
            f"[CLAMP_DETACH] stage={feedback.stage}, force={feedback.current_force_n:.1f}N, "
            f"closed={feedback.gripper_closed}"
        )

    def _handle_result(
        self, blackboard: Blackboard, result: ClampAndDetachVine.Result
    ) -> str:
        cfg: FieldConfig = blackboard[BBKeys.FIELD_CONFIG]
        vine_id = int(blackboard[BBKeys.CURRENT_VINE_ID])

        if result.result_code == ClampAndDetachVine.Result.RESULT_DETACHED and result.holding_vine:
            blackboard[BBKeys.DETACHED_COUNT] = int(blackboard[BBKeys.DETACHED_COUNT]) + 1
            yasmin.YASMIN_LOG_INFO(
                f"[CLAMP_DETACH] Vine #{vine_id} cleanly detached (F_peak={result.peak_pull_force_n:.1f}N, +5 pts)!"
            )
            return SUCCEED

        if result.result_code == ClampAndDetachVine.Result.RESULT_DROPPED:
            yasmin.YASMIN_LOG_WARN(
                f"[CLAMP_DETACH] Vine #{vine_id} dropped on floor -> entering Rule 4.3.3 ground recovery."
            )
            return Outcomes.DROPPED

        if result.result_code == ClampAndDetachVine.Result.RESULT_OVERFORCE_ABORT:
            yasmin.YASMIN_LOG_ERROR(
                f"[CLAMP_DETACH] Over-force ({result.peak_pull_force_n:.1f}N) aborted to prevent tearing vine #{vine_id}!"
            )
            self._skip_current_vine(blackboard, vine_id)
            return Outcomes.OVERFORCE

        if result.result_code == ClampAndDetachVine.Result.RESULT_GRASP_MISSED:
            retries = int(blackboard[BBKeys.CLAMP_RETRY_COUNT]) + 1
            blackboard[BBKeys.CLAMP_RETRY_COUNT] = retries
            yasmin.YASMIN_LOG_WARN(
                f"[CLAMP_DETACH] Grasp missed vine #{vine_id} (retry {retries}/{cfg.max_clamp_retries})"
            )
            if retries >= cfg.max_clamp_retries:
                self._skip_current_vine(blackboard, vine_id)
                return Outcomes.SKIP_VINE
            return Outcomes.GRASP_MISSED

        yasmin.YASMIN_LOG_ERROR(
            f"[CLAMP_DETACH] Hardware fault on vine #{vine_id}: {result.message}"
        )
        return ABORT

    @staticmethod
    def _skip_current_vine(blackboard: Blackboard, vine_id: int) -> None:
        pending = list(blackboard[BBKeys.PENDING_VINES])
        if vine_id in pending:
            pending.remove(vine_id)
            blackboard[BBKeys.PENDING_VINES] = pending
        skipped = list(blackboard[BBKeys.SKIPPED_VINES])
        if vine_id not in skipped:
            skipped.append(vine_id)
            blackboard[BBKeys.SKIPPED_VINES] = skipped


class PrepareGroundRecoveryState(State):
    """Switch vision mode to `MODE_GROUND_DROP` and bound ground pickup attempts (Rule 4.3.3)."""

    def __init__(self) -> None:
        super().__init__({Outcomes.RETRY, Outcomes.SKIP_VINE})
        self.set_description(
            "Prepare ground pickup recovery when a vine drops during detachment or winding."
        )

    def execute(self, blackboard: Blackboard) -> str:
        cfg: FieldConfig = blackboard[BBKeys.FIELD_CONFIG]
        vine_id = int(blackboard[BBKeys.CURRENT_VINE_ID])
        attempts = int(blackboard[BBKeys.DROP_RECOVERY_COUNT]) + 1
        blackboard[BBKeys.DROP_RECOVERY_COUNT] = attempts

        if attempts > cfg.max_ground_recovery_retries:
            yasmin.YASMIN_LOG_WARN(
                f"[GROUND_RECOVER] Max ground recovery attempts exceeded for vine #{vine_id}; skipping."
            )
            pending = list(blackboard[BBKeys.PENDING_VINES])
            if vine_id in pending:
                pending.remove(vine_id)
                blackboard[BBKeys.PENDING_VINES] = pending
            skipped = list(blackboard[BBKeys.SKIPPED_VINES])
            if vine_id not in skipped:
                skipped.append(vine_id)
                blackboard[BBKeys.SKIPPED_VINES] = skipped
            return Outcomes.SKIP_VINE

        blackboard[BBKeys.DETECT_MODE] = DetectVine.Request.MODE_GROUND_DROP
        blackboard[BBKeys.DETECT_RETRY_COUNT] = 0
        yasmin.YASMIN_LOG_INFO(
            f"[GROUND_RECOVER] Switching to ground detection for vine #{vine_id} "
            f"(attempt {attempts}/{cfg.max_ground_recovery_retries})"
        )
        return Outcomes.RETRY


class WindVineActionState(ActionState):
    """Coil detached 1200mm vine securely on onboard winding mechanism (+8 pts, Rule 4.3.4)."""

    def __init__(
        self,
        action_name: str = "/wind_vine",
        wait_timeout: int = 10,
        response_timeout: int = 25,
    ) -> None:
        super().__init__(
            WindVine,
            action_name,
            self._create_goal,
            {SUCCEED, Outcomes.DROPPED, ABORT, CANCEL, TIMEOUT},
            self._handle_result,
            self._handle_feedback,
            None,
            wait_timeout,
            response_timeout,
        )
        self.set_description(
            "Wind detached 1200mm vine into clear coiled state with zero floor/bar contact (+8 pts)."
        )
        self.add_input_key(BBKeys.CURRENT_VINE_ID, "Active detached vine ID")
        self.add_output_key(BBKeys.CARRYING_VINES, "Updated onboard coiled vines list")
        self.add_output_key(BBKeys.WOUND_COUNT, "Incremented on verified complete coiling")

    def _create_goal(self, blackboard: Blackboard) -> WindVine.Goal:
        cfg: FieldConfig = blackboard[BBKeys.FIELD_CONFIG]
        carrying = list(blackboard[BBKeys.CARRYING_VINES])
        goal = WindVine.Goal()
        goal.vine_id = int(blackboard[BBKeys.CURRENT_VINE_ID])
        goal.target_storage_slot = len(carrying) + 1
        goal.target_wind_length_m = float(cfg.vine_length_m)
        goal.max_winding_torque_nm = float(cfg.max_winding_torque_nm)
        yasmin.YASMIN_LOG_INFO(
            f"[WIND_VINE] Winding vine #{goal.vine_id} into storage slot #{goal.target_storage_slot}"
        )
        return goal

    def _handle_feedback(self, blackboard: Blackboard, feedback: WindVine.Feedback) -> None:
        yasmin.YASMIN_LOG_DEBUG(
            f"[WIND_VINE] wound={feedback.wound_length_m:.2f}m, torque={feedback.current_torque_nm:.2f}Nm"
        )

    def _handle_result(self, blackboard: Blackboard, result: WindVine.Result) -> str:
        vine_id = int(blackboard[BBKeys.CURRENT_VINE_ID])

        if result.success and result.fully_coiled and result.no_ground_or_bar_contact:
            pending = list(blackboard[BBKeys.PENDING_VINES])
            if vine_id in pending:
                pending.remove(vine_id)
                blackboard[BBKeys.PENDING_VINES] = pending

            carrying = list(blackboard[BBKeys.CARRYING_VINES])
            carrying.append(vine_id)
            blackboard[BBKeys.CARRYING_VINES] = carrying
            blackboard[BBKeys.WOUND_COUNT] = int(blackboard[BBKeys.WOUND_COUNT]) + 1
            yasmin.YASMIN_LOG_INFO(
                f"[WIND_VINE] Vine #{vine_id} fully coiled (+8 pts)! Carrying={carrying}"
            )
            return SUCCEED

        if result.error_code == 2:  # DROPPED_DURING_WIND
            yasmin.YASMIN_LOG_WARN(
                f"[WIND_VINE] Vine #{vine_id} slipped during winding -> triggering ground recovery."
            )
            return Outcomes.DROPPED

        yasmin.YASMIN_LOG_ERROR(
            f"[WIND_VINE] Winding failed (err={result.error_code}): {result.message}"
        )
        return ABORT


class PlaceVineActionState(ActionState):
    """Gently place all carried vines into team deposit box on 300mm platform (+7 pts/vine).

    Rules covered:
    - Rule 2.5.1: 500x385x300mm deposit box mounted on 300mm (+/-10mm) platform.
    - Rule 4.3.5 / 4.5.1: Whole vine inside boundary, completely detached from robot.
    - Rule 4.6.1(2): Strictly NO throwing/tossing (-10 pts penalty).
    """

    def __init__(
        self,
        action_name: str = "/place_vine",
        wait_timeout: int = 10,
        response_timeout: int = 25,
    ) -> None:
        super().__init__(
            PlaceVine,
            action_name,
            self._create_goal,
            {SUCCEED, ABORT, CANCEL, TIMEOUT},
            self._handle_result,
            self._handle_feedback,
            None,
            wait_timeout,
            response_timeout,
        )
        self.set_description(
            "Gently place coiled vine(s) into 300mm platform deposit box with full detachment check."
        )
        self.add_input_key(BBKeys.CARRYING_VINES, "List of coiled vine IDs to deposit")
        self.add_output_key(BBKeys.COMPLETED_VINES, "Updated deposited vine IDs")
        self.add_output_key(BBKeys.DEPOSITED_COUNT, "Incremented deposited score counter")

    def _create_goal(self, blackboard: Blackboard) -> PlaceVine.Goal:
        cfg: FieldConfig = blackboard[BBKeys.FIELD_CONFIG]
        carrying = [int(v) for v in blackboard[BBKeys.CARRYING_VINES]]
        goal = PlaceVine.Goal()
        goal.vine_ids = carrying
        goal.box_center_pose = field_pose_to_pose_stamped(cfg.get_waypoint("deposit_box_pose"))
        goal.platform_height_m = DEPOSIT_PLATFORM_HEIGHT_M
        goal.gentle_release_only = True
        yasmin.YASMIN_LOG_INFO(
            f"[PLACE_VINE] Gently depositing vines {carrying} onto 300mm box (no throwing)."
        )
        return goal

    def _handle_feedback(self, blackboard: Blackboard, feedback: PlaceVine.Feedback) -> None:
        yasmin.YASMIN_LOG_DEBUG(
            f"[PLACE_VINE] stage={feedback.stage}, progress={feedback.progress_ratio * 100:.0f}%"
        )

    def _handle_result(self, blackboard: Blackboard, result: PlaceVine.Result) -> str:
        if result.success and result.fully_detached_from_robot:
            carrying = list(blackboard[BBKeys.CARRYING_VINES])
            completed = list(blackboard[BBKeys.COMPLETED_VINES])
            for vid in carrying:
                if vid not in completed:
                    completed.append(vid)
            blackboard[BBKeys.COMPLETED_VINES] = completed
            blackboard[BBKeys.CARRYING_VINES] = []
            blackboard[BBKeys.DEPOSITED_COUNT] = int(blackboard[BBKeys.DEPOSITED_COUNT]) + int(
                result.deposited_count
            )
            yasmin.YASMIN_LOG_INFO(
                f"[PLACE_VINE] Deposited {result.deposited_count} vine(s) cleanly (+{result.deposited_count * 7} pts)! "
                f"Total completed={completed}"
            )
            return SUCCEED

        yasmin.YASMIN_LOG_ERROR(
            f"[PLACE_VINE] Deposit failed (detached={result.fully_detached_from_robot}): {result.message}"
        )
        return ABORT
