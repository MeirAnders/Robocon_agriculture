"""Domain constants, Outcomes, Blackboard keys, Red/Blue mirroring, and scoring logic.

This module intentionally has zero ROS 2 runtime imports so all geometry,
rule-compliance calculations, and decision strategies can be unit-tested offline.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Dict, Iterable, List, Sequence, Tuple


# =============================================================================
# Field Physical Constants (ROBOCON 2026 《长乐未秧》 V1.0)
# =============================================================================
FIELD_LENGTH_M: float = 7.00        # 7000mm (Rule 2.1.2)
FIELD_WIDTH_M: float = 4.00         # 4000mm (Rule 2.1.2)
DIVIDER_Y_M: float = 2.00           # Red/Blue planting divider centerline
FENCE_SAFETY_MARGIN_M: float = 0.08 # Margin from 80mm divider fence
START_ZONE_SIZE_M: float = 0.80     # 800mm x 800mm (Rule 2.2.1)
MAX_PRE_START_HEIGHT_M: float = 0.80
MAX_ACTIVE_ENVELOPE_M: float = 1.20 # 1200x1200x1200mm (Rule 3.3)
CROSSBAR_HEIGHT_M: float = 0.80     # 800mm crossbar (Fig 4)
DEPOSIT_PLATFORM_HEIGHT_M: float = 0.30  # 300mm +/- 10mm (Rule 2.5.1)
TOTAL_VINES_PER_TEAM: int = 5       # 5 vines per team (Rule 2.4.1)
VINE_LENGTH_M: float = 1.20         # 1200mm PVC vine (Rule 2.6.1)
MATCH_DURATION_SEC: float = 300.0   # 5 minutes (Rule 4.3.1)

# Scoring table (Table 1 - Score A max = 110 pts)
SCORE_LEAVE_START: int = 5
SCORE_DETACH_PER_VINE: int = 5
SCORE_WIND_PER_VINE: int = 8
SCORE_DEPOSIT_PER_VINE: int = 7
SCORE_RETURN_START: int = 5


# =============================================================================
# Unified FSM Outcomes (shared with C++ implementation)
# =============================================================================
class Outcomes:
    SUCCEED = "succeed"
    ABORT = "abort"
    CANCEL = "cancel"
    TIMEOUT = "timeout"
    RETRY = "retry"

    # Match / Lifecycle outcomes
    START_SIGNAL = "start_signal"
    ESTOP = "estop"
    MATCH_TIMEUP = "match_timeup"

    # Perception & Manipulation outcomes
    VINE_SELECTED = "vine_selected"
    ALL_VINES_DONE = "all_vines_done"
    FOUND = "found"
    NOT_FOUND = "not_found"
    DROPPED = "dropped"
    GRASP_MISSED = "grasp_missed"
    OVERFORCE = "overforce"
    SKIP_VINE = "skip_vine"

    # Strategic decision outcomes
    CONTINUE_HARVEST = "continue_harvest"
    GO_DEPOSIT = "go_deposit"
    RETURN_HOME = "return_home"


# =============================================================================
# Unified Blackboard Keys (shared with C++ implementation)
# =============================================================================
class BBKeys:
    # Configuration & context
    TEAM_COLOR = "team_color"
    FIELD_CONFIG = "field_config"
    RETRY_MODE = "retry_mode"
    MAX_CARRY_CAPACITY = "max_carry_capacity"

    # Match timing & stop status
    MATCH_START_TIME = "match_start_time"
    ELAPSED_BEFORE_RETRY = "elapsed_before_retry_sec"
    MATCH_DURATION = "match_duration_sec"
    STOP_REASON = "stop_reason"  # "", "ESTOP", "MATCH_TIMEOUT", "FAULT", "COMPLETED"
    ESTOP_ACTIVE = "estop_active"
    MATCH_STOP_REQUESTED = "match_stop_requested"

    # Progress & scoring counters
    LEFT_START_ZONE = "left_start_zone"
    RETURNED_START_ZONE = "returned_start_zone"
    PENDING_VINES = "pending_vines"          # List[int] e.g. [1, 2, 3, 4, 5]
    COMPLETED_VINES = "completed_vines"      # List[int] deposited vines
    SKIPPED_VINES = "skipped_vines"          # List[int] unrecoverable vines
    CARRYING_VINES = "carrying_vines"        # List[int] wound & currently onboard
    DETACHED_COUNT = "detached_count"
    WOUND_COUNT = "wound_count"
    DEPOSITED_COUNT = "deposited_count"

    # Current cycle working slots
    CURRENT_VINE_ID = "current_vine_id"
    TARGET_ZONE = "target_zone"
    TARGET_POSE = "target_pose"              # FieldPose
    MOTION_PROFILE = "motion_profile"
    MAX_SPEED_MPS = "max_speed_mps"
    DETECT_MODE = "detect_mode"              # 0=HANGING, 1=GROUND
    DETECTED_VINE_POSE = "detected_vine_pose"
    DETECT_RETRY_COUNT = "detect_retry_count"
    CLAMP_RETRY_COUNT = "clamp_retry_count"
    DROP_RECOVERY_COUNT = "drop_recovery_count"
    MECHANISM_MODE = "mechanism_mode"
    ROBOT_AT_PLANTING_SIDE = "robot_at_planting_side"  # True if already past obstacle


@dataclass(frozen=True)
class FieldPose:
    """2D planar pose in the `map` frame (meters, radians)."""

    x: float
    y: float
    yaw: float

    def mirrored_for_blue(self) -> "FieldPose":
        """Mirror a Red-side pose across Y = 2.00m onto the Blue side."""
        mirrored_y = round(FIELD_WIDTH_M - self.y, 4)
        mirrored_yaw = normalize_angle(-self.yaw)
        return FieldPose(x=self.x, y=mirrored_y, yaw=mirrored_yaw)

    def as_tuple(self) -> Tuple[float, float, float]:
        return (self.x, self.y, self.yaw)


@dataclass
class FieldConfig:
    """Structured competition configuration for both Red and Blue teams."""

    team_color: str = "red"
    max_carry_capacity: int = 1
    match_duration_sec: float = MATCH_DURATION_SEC
    endgame_return_reserve_sec: float = 28.0
    min_harvest_cycle_sec: float = 35.0
    min_deposit_trip_sec: float = 20.0

    max_pull_force_n: float = 122.0
    min_detach_force_n: float = 65.0
    vine_length_m: float = VINE_LENGTH_M
    max_winding_torque_nm: float = 6.5
    max_detect_retries: int = 3
    max_clamp_retries: int = 2
    max_ground_recovery_retries: int = 2

    normal_speed_mps: float = 1.20
    obstacle_speed_mps: float = 0.35
    precision_speed_mps: float = 0.25
    opponent_yield_distance_m: float = 0.85

    action_wait_timeout_sec: int = 10
    nav_response_timeout_sec: int = 45
    manip_response_timeout_sec: int = 25
    service_wait_timeout_sec: int = 5
    service_response_timeout_sec: int = 5
    start_signal_timeout_sec: int = -1

    waypoints: Dict[str, FieldPose] = field(default_factory=dict)
    vine_slots: Dict[int, FieldPose] = field(default_factory=dict)

    @classmethod
    def default_for_team(cls, team_color: str = "red") -> "FieldConfig":
        """Build default field config from official V1.0 dimensions (Fig. 2)."""
        color = team_color.strip().lower()
        if color not in ("red", "blue"):
            raise ValueError(f"Invalid team_color '{team_color}'; expected 'red' or 'blue'")

        red_waypoints = {
            "start_zone_center": FieldPose(6.60, 0.40, math.pi),
            "leave_start_exit": FieldPose(5.95, 0.55, math.pi),
            "obstacle_entry_from_start": FieldPose(5.90, 0.55, math.pi),
            "obstacle_exit_to_plant": FieldPose(5.15, 0.55, math.pi),
            "obstacle_entry_from_plant": FieldPose(5.15, 0.55, 0.0),
            "obstacle_exit_to_start": FieldPose(5.95, 0.55, 0.0),
            "deposit_approach": FieldPose(1.35, 0.55, math.pi),
            "deposit_box_pose": FieldPose(1.02, 0.42, math.pi),
            "return_start_touch": FieldPose(6.45, 0.45, 0.0),
        }
        red_vines = {
            1: FieldPose(4.85, 0.88, math.pi / 2.0),
            2: FieldPose(4.15, 0.88, math.pi / 2.0),
            3: FieldPose(3.45, 0.88, math.pi / 2.0),
            4: FieldPose(2.75, 0.88, math.pi / 2.0),
            5: FieldPose(2.05, 0.88, math.pi / 2.0),
        }

        if color == "blue":
            waypoints = {k: v.mirrored_for_blue() for k, v in red_waypoints.items()}
            vines = {k: v.mirrored_for_blue() for k, v in red_vines.items()}
        else:
            waypoints = red_waypoints
            vines = red_vines

        return cls(team_color=color, waypoints=waypoints, vine_slots=vines)

    def get_waypoint(self, name: str) -> FieldPose:
        if name not in self.waypoints:
            raise KeyError(f"Unknown waypoint '{name}'")
        return self.waypoints[name]

    def get_vine_pose(self, vine_id: int) -> FieldPose:
        if vine_id not in self.vine_slots:
            raise KeyError(f"Invalid vine_id {vine_id}; expected 1..{TOTAL_VINES_PER_TEAM}")
        return self.vine_slots[vine_id]

    def is_pose_within_team_fence(self, pose: FieldPose) -> bool:
        """Check Rule 2.1.4 / 4.6.1(5): robot must stay within field and not cross planting divider."""
        if not (0.0 <= pose.x <= FIELD_LENGTH_M and 0.0 <= pose.y <= FIELD_WIDTH_M):
            return False
        # Along planting corridor x in [1.40, 5.80], enforce strict side of divider fence
        if 1.40 <= pose.x <= 5.80:
            if self.team_color == "red" and pose.y > (DIVIDER_Y_M - FENCE_SAFETY_MARGIN_M):
                return False
            if self.team_color == "blue" and pose.y < (DIVIDER_Y_M + FENCE_SAFETY_MARGIN_M):
                return False
        return True


def normalize_angle(rad: float) -> float:
    """Wrap angle to (-pi, pi]."""
    while rad > math.pi:
        rad -= 2.0 * math.pi
    while rad <= -math.pi:
        rad += 2.0 * math.pi
    return round(rad, 5)


def build_pending_vines(completed_vines: Iterable[int]) -> List[int]:
    """Compute remaining vine slots (1..5) preserving order for normal or retry mode (Rule 4.4.2)."""
    done = {int(v) for v in completed_vines if 1 <= int(v) <= TOTAL_VINES_PER_TEAM}
    return [vid for vid in range(1, TOTAL_VINES_PER_TEAM + 1) if vid not in done]


def estimate_score_a(
    left_start_zone: bool,
    detached_count: int,
    wound_count: int,
    deposited_count: int,
    returned_start_zone: bool,
) -> int:
    """Compute estimated on-field Score A (Table 1, max 110 points)."""
    score = 0
    if left_start_zone:
        score += SCORE_LEAVE_START
    score += min(detached_count, TOTAL_VINES_PER_TEAM) * SCORE_DETACH_PER_VINE
    score += min(wound_count, TOTAL_VINES_PER_TEAM) * SCORE_WIND_PER_VINE
    score += min(deposited_count, TOTAL_VINES_PER_TEAM) * SCORE_DEPOSIT_PER_VINE
    if returned_start_zone:
        score += SCORE_RETURN_START
    return score


def decide_post_wind_action(
    pending_vines: Sequence[int],
    carrying_vines: Sequence[int],
    max_carry_capacity: int,
    remaining_sec: float,
    cfg: FieldConfig,
) -> str:
    """Core match-strategy evaluator executed after winding a vine (or skipping one).

    Priority rules aligned with Table 1 & Section 4.3 / 4.5.3:
    1. Carrying capacity reached -> GO_DEPOSIT immediately (+7 pts/vine).
    2. Carrying >= 1 vine AND (no pending vines OR insufficient time for another harvest) ->
       GO_DEPOSIT if enough time to deposit, else RETURN_HOME if time only permits return (+5 pts).
    3. Carrying == 0 AND (no pending vines OR insufficient time for harvest + return) ->
       RETURN_HOME (+5 pts and tie-breaker advantage per Rule 4.5.3).
    4. Otherwise -> CONTINUE_HARVEST next pending vine.
    """
    carrying = len(carrying_vines)
    has_pending = len(pending_vines) > 0
    capacity = max(1, min(max_carry_capacity, TOTAL_VINES_PER_TEAM))

    if carrying >= capacity:
        if remaining_sec >= cfg.min_deposit_trip_sec:
            return Outcomes.GO_DEPOSIT
        return Outcomes.RETURN_HOME

    if carrying > 0:
        if not has_pending:
            return (
                Outcomes.GO_DEPOSIT
                if remaining_sec >= cfg.min_deposit_trip_sec
                else Outcomes.RETURN_HOME
            )
        # Can we harvest one more vine AND still deposit AND return?
        needed_for_extra_vine = (
            cfg.min_harvest_cycle_sec
            + cfg.min_deposit_trip_sec
            + cfg.endgame_return_reserve_sec
        )
        if remaining_sec < needed_for_extra_vine:
            return (
                Outcomes.GO_DEPOSIT
                if remaining_sec >= cfg.min_deposit_trip_sec
                else Outcomes.RETURN_HOME
            )
        return Outcomes.CONTINUE_HARVEST

    # carrying == 0
    if not has_pending:
        return Outcomes.RETURN_HOME

    needed_for_new_trip = cfg.min_harvest_cycle_sec + cfg.endgame_return_reserve_sec
    if remaining_sec < needed_for_new_trip:
        return Outcomes.RETURN_HOME

    return Outcomes.CONTINUE_HARVEST


def decide_post_deposit_action(
    pending_vines: Sequence[int],
    remaining_sec: float,
    cfg: FieldConfig,
) -> str:
    """Decide after emptying deposit box whether to start another harvest cycle or return home."""
    if not pending_vines:
        return Outcomes.RETURN_HOME

    needed_for_next_cycle = (
        cfg.min_harvest_cycle_sec
        + cfg.min_deposit_trip_sec
        + cfg.endgame_return_reserve_sec
    )
    if remaining_sec < needed_for_next_cycle:
        return Outcomes.RETURN_HOME

    return Outcomes.CONTINUE_HARVEST
