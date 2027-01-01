"""Full-pipeline ROS 2 Mock Robot Simulator for ROBOCON 2026 《长乐未秧》.

Provides simulated ROS 2 servers for all 4 Actions and 2 Services, plus auto-publishing
`/match/start`, allowing both `changle_fsm_py` and `changle_fsm_cpp` to execute end-to-end
and be visualized live inside `yasmin_viewer` before physical hardware is assembled.

Also simulates realistic competition edge cases:
- Opponent yielding feedback in yellow public zone (Rule 4.3.9)
- Vine #2 dropping once during detachment -> exercises Rule 4.3.3 Ground Recovery Sub-FSM!
"""

from __future__ import annotations

import time

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool

from changle_fsm_interfaces.action import (
    ClampAndDetachVine,
    NavigateZone,
    PlaceVine,
    WindVine,
)
from changle_fsm_interfaces.msg import VineInfo
from changle_fsm_interfaces.srv import DetectVine, SetMechanismMode


class ChangleMockRobotSim(Node):
    """Simulated robot hardware & perception backend for both Python and C++ FSMs."""

    def __init__(self) -> None:
        super().__init__("changle_mock_robot_sim")
        self._cb_group = ReentrantCallbackGroup()
        self._vine2_dropped_once = False
        self._start_sent = False

        # Action servers
        self._nav_server = ActionServer(
            self,
            NavigateZone,
            "/navigate_zone",
            execute_callback=self._execute_navigate,
            goal_callback=self._accept_goal,
            cancel_callback=self._accept_cancel,
            callback_group=self._cb_group,
        )
        self._clamp_server = ActionServer(
            self,
            ClampAndDetachVine,
            "/clamp_and_detach_vine",
            execute_callback=self._execute_clamp,
            goal_callback=self._accept_goal,
            cancel_callback=self._accept_cancel,
            callback_group=self._cb_group,
        )
        self._wind_server = ActionServer(
            self,
            WindVine,
            "/wind_vine",
            execute_callback=self._execute_wind,
            goal_callback=self._accept_goal,
            cancel_callback=self._accept_cancel,
            callback_group=self._cb_group,
        )
        self._place_server = ActionServer(
            self,
            PlaceVine,
            "/place_vine",
            execute_callback=self._execute_place,
            goal_callback=self._accept_goal,
            cancel_callback=self._accept_cancel,
            callback_group=self._cb_group,
        )

        # Service servers
        self._detect_srv = self.create_service(
            DetectVine,
            "/detect_vine",
            self._handle_detect_vine,
            callback_group=self._cb_group,
        )
        self._mech_srv = self.create_service(
            SetMechanismMode,
            "/set_mechanism_mode",
            self._handle_set_mechanism,
            callback_group=self._cb_group,
        )

        # Simulated referee start button publisher (fires 2.0s after boot)
        self._start_pub = self.create_publisher(Bool, "/match/start", 10)
        self._start_timer = self.create_timer(2.0, self._publish_referee_start)
        self.get_logger().info("[MOCK_SIM] ROBOCON 《长乐未秧》 mock robot ready!")

    def _accept_goal(self, goal_request) -> GoalResponse:
        return GoalResponse.ACCEPT

    def _accept_cancel(self, goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _publish_referee_start(self) -> None:
        if not self._start_sent:
            self._start_sent = True
            msg = Bool()
            msg.data = True
            self._start_pub.publish(msg)
            self.get_logger().info("[MOCK_SIM] Published simulated referee START on /match/start")

    def _handle_set_mechanism(
        self, request: SetMechanismMode.Request, response: SetMechanismMode.Response
    ) -> SetMechanismMode.Response:
        time.sleep(0.25)
        response.success = True
        response.current_mode = request.target_mode
        response.within_size_limit = True
        response.message = f"Mock mechanism mode {request.target_mode} confirmed"
        return response

    def _handle_detect_vine(
        self, request: DetectVine.Request, response: DetectVine.Response
    ) -> DetectVine.Response:
        time.sleep(0.25)
        response.found = True
        info = VineInfo()
        info.vine_id = request.vine_id
        info.status = (
            VineInfo.STATUS_DROPPED
            if request.search_mode == DetectVine.Request.MODE_GROUND_DROP
            else VineInfo.STATUS_HANGING
        )
        info.confidence = 0.96
        info.stem_intact = True
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.pose.position.x = 4.85 - 0.70 * max(0, request.vine_id - 1)
        pose.pose.position.y = 1.15 if request.team_color == "red" else 2.85
        pose.pose.position.z = 0.05 if request.search_mode == 1 else 0.78
        pose.pose.orientation.w = 1.0
        info.stem_pose = pose
        response.vine = info
        response.message = "Mock stem localized"
        return response

    def _execute_navigate(self, goal_handle):
        req = goal_handle.request
        fb = NavigateZone.Feedback()
        steps = 5
        for idx in range(steps):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                res = NavigateZone.Result()
                res.success = False
                res.zone_confirmed = False
                res.message = "Canceled"
                return res
            fb.distance_remaining_m = max(0.0, (steps - idx - 1) * 0.35)
            fb.current_speed_mps = req.max_speed_mps
            # Simulate brief opponent yield when approaching deposit zone
            fb.yielding_to_opponent = (req.zone_name == "DEPOSIT_APPROACH" and idx == 2)
            goal_handle.publish_feedback(fb)
            time.sleep(0.18)

        goal_handle.succeed()
        res = NavigateZone.Result()
        res.success = True
        res.zone_confirmed = True
        res.error_code = 0
        res.message = f"Reached {req.zone_name}"
        return res

    def _execute_clamp(self, goal_handle):
        req = goal_handle.request
        fb = ClampAndDetachVine.Feedback()
        stages = [
            ("APPROACH", 5.0, False),
            ("CLAMP", 18.0, True),
            ("PEEL_VELCRO", 92.5, True),  # Inside Rule 2.6.2 70N~110N window
            ("LIFT_OFF_BAR", 12.0, True),
        ]
        for stage, force, closed in stages:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                res = ClampAndDetachVine.Result()
                res.result_code = ClampAndDetachVine.Result.RESULT_HARDWARE_FAULT
                res.holding_vine = False
                res.message = "Canceled"
                return res
            fb.stage = stage
            fb.current_force_n = force
            fb.gripper_closed = closed
            goal_handle.publish_feedback(fb)
            time.sleep(0.18)

        goal_handle.succeed()
        res = ClampAndDetachVine.Result()
        res.peak_pull_force_n = 92.5

        # Demonstrate Rule 4.3.3 Ground Recovery once on Vine #2
        if req.vine_id == 2 and (not req.is_ground_recovery) and (not self._vine2_dropped_once):
            self._vine2_dropped_once = True
            res.result_code = ClampAndDetachVine.Result.RESULT_DROPPED
            res.holding_vine = False
            res.message = "Simulated slip on Vine #2 -> testing Rule 4.3.3 ground recovery"
            return res

        res.result_code = ClampAndDetachVine.Result.RESULT_DETACHED
        res.holding_vine = True
        res.message = "Cleanly detached from Velcro & bar"
        return res

    def _execute_wind(self, goal_handle):
        fb = WindVine.Feedback()
        for step in range(4):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                res = WindVine.Result()
                res.success = False
                return res
            fb.wound_length_m = 0.30 * (step + 1)
            fb.current_torque_nm = 2.8
            goal_handle.publish_feedback(fb)
            time.sleep(0.15)

        goal_handle.succeed()
        res = WindVine.Result()
        res.success = True
        res.fully_coiled = True
        res.no_ground_or_bar_contact = True
        res.error_code = 0
        res.message = "1200mm vine coiled cleanly"
        return res

    def _execute_place(self, goal_handle):
        req = goal_handle.request
        fb = PlaceVine.Feedback()
        stages = ["EXTEND_OVER_BOX", "LOWER_GENTLY", "RELEASE", "VERIFY_CLEAR", "RETRACT"]
        for i, stage in enumerate(stages):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                res = PlaceVine.Result()
                res.success = False
                return res
            fb.stage = stage
            fb.progress_ratio = float(i + 1) / float(len(stages))
            goal_handle.publish_feedback(fb)
            time.sleep(0.15)

        goal_handle.succeed()
        res = PlaceVine.Result()
        res.success = True
        res.deposited_count = len(req.vine_ids)
        res.fully_detached_from_robot = True
        res.message = "Gently deposited without throwing"
        return res


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ChangleMockRobotSim()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
