"""Navigation states: waypoint preparation and zone-aware ROS 2 ActionState."""

from __future__ import annotations

import math

from geometry_msgs.msg import PoseStamped
import yasmin
from yasmin import Blackboard, State
from yasmin_ros import ActionState
from yasmin_ros.basic_outcomes import ABORT, CANCEL, SUCCEED, TIMEOUT

from changle_fsm_interfaces.action import NavigateZone
from changle_fsm_py.constants import BBKeys, FieldConfig, FieldPose, Outcomes


def field_pose_to_pose_stamped(pose: FieldPose, frame_id: str = "map") -> PoseStamped:
    """Convert planar FieldPose(x, y, yaw) to ROS 2 PoseStamped."""
    msg = PoseStamped()
    msg.header.frame_id = frame_id
    msg.pose.position.x = float(pose.x)
    msg.pose.position.y = float(pose.y)
    msg.pose.position.z = 0.0
    half_yaw = 0.5 * float(pose.yaw)
    msg.pose.orientation.z = math.sin(half_yaw)
    msg.pose.orientation.w = math.cos(half_yaw)
    return msg


class PrepareWaypointState(State):
    """Populate Blackboard navigation target (pose, zone, motion profile, speed cap).

    Supports both named waypoints (from FieldConfig) and dynamic vine slot poses
    (`waypoint_name="CURRENT_VINE"`). Also enforces the electronic fence check
    (Rule 2.1.4 / 4.6.1(5)) before any navigation action is dispatched.
    """

    def __init__(
        self,
        waypoint_name: str,
        zone_name: str,
        motion_profile: int,
        speed_mode: str = "normal",
    ) -> None:
        super().__init__({Outcomes.SUCCEED, Outcomes.ABORT})
        self._waypoint_name = waypoint_name
        self._zone_name = zone_name
        self._motion_profile = motion_profile
        self._speed_mode = speed_mode

        self.set_description(
            f"Prepare navigation target '{waypoint_name}' (zone={zone_name}, profile={motion_profile})."
        )
        self.add_input_key(BBKeys.FIELD_CONFIG, "Team-mirrored FieldConfig")
        self.add_output_key(BBKeys.TARGET_ZONE, "Target functional zone name")
        self.add_output_key(BBKeys.TARGET_POSE, "Validated FieldPose target")
        self.add_output_key(BBKeys.MOTION_PROFILE, "NavigateZone motion profile enum")
        self.add_output_key(BBKeys.MAX_SPEED_MPS, "Velocity cap in m/s")

    def execute(self, blackboard: Blackboard) -> str:
        cfg: FieldConfig = blackboard[BBKeys.FIELD_CONFIG]
        if self._waypoint_name == "CURRENT_VINE":
            vine_id = int(blackboard[BBKeys.CURRENT_VINE_ID])
            pose = cfg.get_vine_pose(vine_id)
        else:
            pose = cfg.get_waypoint(self._waypoint_name)

        if not cfg.is_pose_within_team_fence(pose):
            yasmin.YASMIN_LOG_ERROR(
                f"[PREP_NAV] Target pose {pose} for '{self._waypoint_name}' breaches team fence!"
            )
            return Outcomes.ABORT

        speed_map = {
            "normal": cfg.normal_speed_mps,
            "obstacle": cfg.obstacle_speed_mps,
            "precision": cfg.precision_speed_mps,
        }
        max_speed = speed_map.get(self._speed_mode, cfg.normal_speed_mps)

        blackboard[BBKeys.TARGET_ZONE] = self._zone_name
        blackboard[BBKeys.TARGET_POSE] = pose
        blackboard[BBKeys.MOTION_PROFILE] = self._motion_profile
        blackboard[BBKeys.MAX_SPEED_MPS] = max_speed

        yasmin.YASMIN_LOG_INFO(
            f"[PREP_NAV] Waypoint='{self._waypoint_name}' -> pose=({pose.x:.2f}, {pose.y:.2f}, "
            f"{pose.yaw:.2f}rad), zone={self._zone_name}, v_max={max_speed:.2f}m/s"
        )
        return Outcomes.SUCCEED


class NavigateZoneActionState(ActionState):
    """Execute ROS 2 `NavigateZone` action with obstacle-crossing and anti-collision feedback.

    Handles:
    - Leaving start zone (+5 pts, Rule 4.5.1)
    - Crossing 3x12mm obstacle strips at low stabilized speed (Rule 2.3)
    - Precision alignment to planting crossbar or 300mm deposit box
    - Returning to touch start zone (+5 pts, Rule 4.3.7)
    - Opponent collision avoidance yielding feedback (Rule 4.3.9)
    """

    def __init__(
        self,
        action_name: str = "/navigate_zone",
        mark_left_start: bool = False,
        mark_at_planting: bool | None = None,
        mark_returned_start: bool = False,
        wait_timeout: int = 10,
        response_timeout: int = 45,
    ) -> None:
        super().__init__(
            NavigateZone,
            action_name,
            self._create_goal,
            {SUCCEED, ABORT, CANCEL, TIMEOUT},
            self._handle_result,
            self._handle_feedback,
            None,
            wait_timeout,
            response_timeout,
        )
        self._mark_left_start = mark_left_start
        self._mark_at_planting = mark_at_planting
        self._mark_returned_start = mark_returned_start

        self.set_description(
            f"ROS 2 NavigateZone ActionState on {action_name} with fence and yield monitoring."
        )
        self.add_input_key(BBKeys.TARGET_ZONE, "Target functional zone")
        self.add_input_key(BBKeys.TARGET_POSE, "Target planar FieldPose")
        self.add_input_key(BBKeys.MOTION_PROFILE, "Motion profile enum")
        self.add_input_key(BBKeys.MAX_SPEED_MPS, "Max allowed linear speed")

    def _create_goal(self, blackboard: Blackboard) -> NavigateZone.Goal:
        goal = NavigateZone.Goal()
        goal.zone_name = str(blackboard[BBKeys.TARGET_ZONE])
        goal.motion_profile = int(blackboard[BBKeys.MOTION_PROFILE])
        goal.target_pose = field_pose_to_pose_stamped(blackboard[BBKeys.TARGET_POSE])
        goal.enforce_team_fence = True
        goal.max_speed_mps = float(blackboard[BBKeys.MAX_SPEED_MPS])
        yasmin.YASMIN_LOG_INFO(
            f"[NAV_ZONE] Dispatching goal -> zone={goal.zone_name}, profile={goal.motion_profile}, "
            f"v_max={goal.max_speed_mps:.2f}m/s"
        )
        return goal

    def _handle_feedback(self, blackboard: Blackboard, feedback: NavigateZone.Feedback) -> None:
        if feedback.yielding_to_opponent:
            yasmin.YASMIN_LOG_WARN(
                f"[NAV_ZONE] Yielding to opponent in public zone (Rule 4.3.9)! "
                f"dist_rem={feedback.distance_remaining_m:.2f}m"
            )
        else:
            yasmin.YASMIN_LOG_DEBUG(
                f"[NAV_ZONE] dist_rem={feedback.distance_remaining_m:.2f}m, "
                f"speed={feedback.current_speed_mps:.2f}m/s"
            )

    def _handle_result(self, blackboard: Blackboard, result: NavigateZone.Result) -> str:
        if result.success and result.zone_confirmed:
            if self._mark_left_start:
                blackboard[BBKeys.LEFT_START_ZONE] = True
                yasmin.YASMIN_LOG_INFO("[NAV_ZONE] Confirmed fully exited start zone (+5 pts)!")
            if self._mark_at_planting is not None:
                blackboard[BBKeys.ROBOT_AT_PLANTING_SIDE] = self._mark_at_planting
            if self._mark_returned_start:
                blackboard[BBKeys.RETURNED_START_ZONE] = True
                yasmin.YASMIN_LOG_INFO(
                    "[NAV_ZONE] Confirmed contact with team start zone (+5 pts)!"
                )
            return SUCCEED

        yasmin.YASMIN_LOG_WARN(
            f"[NAV_ZONE] Navigation failed: error_code={result.error_code}, msg='{result.message}'"
        )
        return ABORT
