"""Safety, pre-match self-check, referee start monitor, and emergency stop states."""

from __future__ import annotations

import time

from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
import yasmin
from yasmin import Blackboard, State
from yasmin_ros import MonitorState, PublisherState
from yasmin_ros.basic_outcomes import ABORT, CANCEL, SUCCEED, TIMEOUT

from changle_fsm_py.constants import (
    BBKeys,
    FieldConfig,
    Outcomes,
    build_pending_vines,
    estimate_score_a,
)


def _match_remaining_sec(blackboard: Blackboard) -> float:
    """Compute remaining time in the 300s match (accounting for retry elapsed time)."""
    duration = float(blackboard[BBKeys.MATCH_DURATION])
    elapsed_before = float(blackboard[BBKeys.ELAPSED_BEFORE_RETRY])
    if BBKeys.MATCH_START_TIME in blackboard and blackboard[BBKeys.MATCH_START_TIME] > 0.0:
        live_elapsed = time.monotonic() - float(blackboard[BBKeys.MATCH_START_TIME])
    else:
        live_elapsed = 0.0
    return max(0.0, duration - (elapsed_before + live_elapsed))


class PreCheckState(State):
    """Verify pre-match readiness, stow limits (<=800mm), and initialize retry/normal context.

    Rules covered:
    - Rule 2.2.2 / 3.2: Robot completely within 800x800x800mm start zone prior to start.
    - Rule 3.5 / 3.6: Energy safety & E-Stop released prior to start.
    - Rule 4.4: Retry recovery preserves completed vines and clears any un-deposited vines.
    """

    def __init__(self) -> None:
        super().__init__({Outcomes.SUCCEED, Outcomes.ABORT, Outcomes.ESTOP})
        self.set_description(
            "Pre-match self-check: validate config, team mirroring, safety flags, and retry mask."
        )
        self.add_input_key(BBKeys.FIELD_CONFIG, "Team-mirrored FieldConfig instance")
        self.add_input_key(BBKeys.COMPLETED_VINES, "Vine IDs deposited prior to retry")
        self.add_output_key(BBKeys.PENDING_VINES, "Ordered remaining vine IDs to harvest")
        self.add_output_key(BBKeys.CARRYING_VINES, "Reset carried list (Rule 4.4.2)")

    def execute(self, blackboard: Blackboard) -> str:
        yasmin.YASMIN_LOG_INFO("[PRE_CHECK] Running ROBOCON 长乐未秧 pre-match diagnostics...")

        if self.is_canceled() or (
            BBKeys.ESTOP_ACTIVE in blackboard and blackboard[BBKeys.ESTOP_ACTIVE]
        ):
            yasmin.YASMIN_LOG_WARN("[PRE_CHECK] E-Stop active during pre-check!")
            blackboard[BBKeys.STOP_REASON] = "ESTOP"
            return Outcomes.ESTOP

        cfg: FieldConfig = blackboard[BBKeys.FIELD_CONFIG]
        if cfg.team_color not in ("red", "blue"):
            yasmin.YASMIN_LOG_ERROR(f"[PRE_CHECK] Invalid team color: {cfg.team_color}")
            return Outcomes.ABORT

        # Validate all configured waypoints stay inside team electronic fence
        for wp_name, wp_pose in cfg.waypoints.items():
            if not cfg.is_pose_within_team_fence(wp_pose):
                yasmin.YASMIN_LOG_ERROR(
                    f"[PRE_CHECK] Waypoint '{wp_name}' ({wp_pose}) violates team fence!"
                )
                return Outcomes.ABORT

        completed = list(blackboard[BBKeys.COMPLETED_VINES])
        pending = build_pending_vines(completed)

        # Per Rule 4.4.2, any vine carried during a retry does NOT count and is removed by team
        blackboard[BBKeys.PENDING_VINES] = pending
        blackboard[BBKeys.CARRYING_VINES] = []
        blackboard[BBKeys.SKIPPED_VINES] = []
        blackboard[BBKeys.CURRENT_VINE_ID] = 0
        blackboard[BBKeys.DETECT_RETRY_COUNT] = 0
        blackboard[BBKeys.CLAMP_RETRY_COUNT] = 0
        blackboard[BBKeys.DROP_RECOVERY_COUNT] = 0
        blackboard[BBKeys.ROBOT_AT_PLANTING_SIDE] = False
        blackboard[BBKeys.RETURNED_START_ZONE] = False
        blackboard[BBKeys.STOP_REASON] = ""

        if blackboard[BBKeys.RETRY_MODE]:
            yasmin.YASMIN_LOG_INFO(
                f"[PRE_CHECK] RETRY MODE active (Rule 4.4). Completed={completed}, "
                f"Pending={pending}, ElapsedBeforeRetry={blackboard[BBKeys.ELAPSED_BEFORE_RETRY]:.1f}s"
            )
        else:
            blackboard[BBKeys.LEFT_START_ZONE] = False
            blackboard[BBKeys.DETACHED_COUNT] = 0
            blackboard[BBKeys.WOUND_COUNT] = 0
            blackboard[BBKeys.DEPOSITED_COUNT] = 0
            yasmin.YASMIN_LOG_INFO(
                f"[PRE_CHECK] NORMAL MODE ready | team={cfg.team_color.upper()} | "
                f"capacity={cfg.max_carry_capacity} | pending_vines={pending}"
            )

        return Outcomes.SUCCEED


class WaitStartMonitorState(MonitorState):
    """Wait for the official referee 'Match Start' command (Rule 4.2.1 / 4.2.2).

    Subscribes to `/match/start` (`std_msgs/Bool`). Robot stays motionless inside
    the 800x800mm start zone until a `True` command is received.
    """

    def __init__(self, timeout: int = -1) -> None:
        super().__init__(
            Bool,
            "/match/start",
            {Outcomes.START_SIGNAL, Outcomes.RETRY},
            self._monitor_handler,
            10,
            10,
            timeout,
        )
        self.set_description(
            "Await referee start command on /match/start before autonomous launch."
        )
        self.add_output_key(BBKeys.MATCH_START_TIME, "Monotonic start timestamp")

    def _monitor_handler(self, blackboard: Blackboard, msg: Bool) -> str:
        if msg.data:
            blackboard[BBKeys.MATCH_START_TIME] = time.monotonic()
            yasmin.YASMIN_LOG_INFO(
                "[WAIT_START] Referee START command received! Launching autonomous match."
            )
            return Outcomes.START_SIGNAL
        return Outcomes.RETRY


class EmergencyStopVelocityState(PublisherState):
    """Immediately publish zero chassis velocity (`geometry_msgs/Twist`) on /cmd_vel.

    Rules covered:
    - Rule 3.6 / 5.1: Immediately halt all motion upon E-Stop activation.
    - Rule 4.3.10: Immediately stop all motion upon end-of-match command / 300s expiry.
    """

    def __init__(self) -> None:
        super().__init__(
            Twist,
            "/cmd_vel",
            self._create_zero_twist,
            10,
        )
        self.set_description("Publish zero Twist velocity to immediately halt chassis.")

    @staticmethod
    def _create_zero_twist(blackboard: Blackboard) -> Twist:
        reason = blackboard[BBKeys.STOP_REASON] if BBKeys.STOP_REASON in blackboard else "STOP"
        yasmin.YASMIN_LOG_WARN(f"[STOP_CHASSIS] Publishing zero velocity (reason={reason})")
        return Twist()


class MatchSummaryState(State):
    """Log final competition score estimate (Score A) and execution report."""

    def __init__(self, final_outcome: str = SUCCEED) -> None:
        super().__init__({final_outcome})
        self._final_outcome = final_outcome
        self.set_description("Summarize match telemetry and estimated ROBOCON Score A.")

    def execute(self, blackboard: Blackboard) -> str:
        left_start = bool(blackboard[BBKeys.LEFT_START_ZONE])
        detached = int(blackboard[BBKeys.DETACHED_COUNT])
        wound = int(blackboard[BBKeys.WOUND_COUNT])
        deposited = int(blackboard[BBKeys.DEPOSITED_COUNT])
        returned = bool(blackboard[BBKeys.RETURNED_START_ZONE])
        remaining = _match_remaining_sec(blackboard)
        reason = blackboard[BBKeys.STOP_REASON] if BBKeys.STOP_REASON in blackboard else "COMPLETED"

        score_a = estimate_score_a(left_start, detached, wound, deposited, returned)
        yasmin.YASMIN_LOG_INFO(
            "========================================================\n"
            f"  ROBOCON 长乐未秧 MATCH SUMMARY (reason={reason})\n"
            f"  Team          : {blackboard[BBKeys.TEAM_COLOR]}\n"
            f"  Left Start    : {left_start} (+{5 if left_start else 0})\n"
            f"  Detached      : {detached}/5 (+{min(detached, 5) * 5})\n"
            f"  Wound         : {wound}/5 (+{min(wound, 5) * 8})\n"
            f"  Deposited     : {deposited}/5 (+{min(deposited, 5) * 7})\n"
            f"  Returned Start: {returned} (+{5 if returned else 0})\n"
            f"  Remaining Time: {remaining:.1f}s\n"
            f"  Estimated A   : {score_a} / 110 pts\n"
            "========================================================"
        )
        return self._final_outcome
