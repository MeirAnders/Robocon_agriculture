"""ROS 2 main entry point for ROBOCON 2026 《长乐未秧》 Python YASMIN 6.1.4 FSM.

Features:
- Connects YASMIN loggers to ROS 2 (`set_ros_loggers`)
- Publishes real-time FSM hierarchy to `yasmin_viewer` (`YasminViewerPub`)
- Runs a Preemptive Safety Supervisor subscribing to `/safety/estop`, `/match/stop`,
  and enforcing the 300s match clock via `root_sm.cancel_state()`
- Supports Red/Blue team mirroring and referee-approved Retry resume (Rule 4.4)
"""

from __future__ import annotations

import threading
import time
from typing import List

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool
import yasmin
from yasmin import Blackboard
from yasmin_ros import YasminNode, set_ros_loggers
from yasmin_viewer import YasminViewerPub

from changle_fsm_interfaces.msg import MatchState, SafetyStatus
from changle_fsm_py.constants import (
    BBKeys,
    FieldConfig,
    FieldPose,
    estimate_score_a,
)
from changle_fsm_py.fsm_builder import build_changle_root_fsm


class ChangleFsmSupervisorNode(Node):
    """Parameter loader, MatchState telemetry publisher, and Preemptive Safety Supervisor."""

    def __init__(self) -> None:
        super().__init__("changle_fsm_node")

        # Declare core match parameters
        self.declare_parameter("team_color", "red")
        self.declare_parameter("retry_mode", False)
        self.declare_parameter("completed_vines", [0])  # ROS 2 integer_array default sentinel
        self.declare_parameter("elapsed_before_retry_sec", 0.0)
        self.declare_parameter("max_carry_capacity", 1)

        self.declare_parameter("match_duration_sec", 300.0)
        self.declare_parameter("endgame_return_reserve_sec", 28.0)
        self.declare_parameter("min_harvest_cycle_sec", 35.0)
        self.declare_parameter("min_deposit_trip_sec", 20.0)

        self.declare_parameter("max_pull_force_n", 122.0)
        self.declare_parameter("min_detach_force_n", 65.0)
        self.declare_parameter("vine_length_m", 1.20)
        self.declare_parameter("max_winding_torque_nm", 6.5)
        self.declare_parameter("max_detect_retries", 3)
        self.declare_parameter("max_clamp_retries", 2)
        self.declare_parameter("max_ground_recovery_retries", 2)

        self.declare_parameter("normal_speed_mps", 1.20)
        self.declare_parameter("obstacle_speed_mps", 0.35)
        self.declare_parameter("precision_speed_mps", 0.25)
        self.declare_parameter("opponent_yield_distance_m", 0.85)

        self.declare_parameter("action_wait_timeout_sec", 10)
        self.declare_parameter("nav_response_timeout_sec", 45)
        self.declare_parameter("manip_response_timeout_sec", 25)
        self.declare_parameter("service_wait_timeout_sec", 5)
        self.declare_parameter("service_response_timeout_sec", 5)
        self.declare_parameter("start_signal_timeout_sec", -1)

        self._telemetry_pub = self.create_publisher(MatchState, "/match/fsm_state", 10)
        self._cancel_lock = threading.Lock()
        self._cancel_triggered = False
        self._root_sm = None
        self._blackboard: Blackboard | None = None

        # Preemptive Safety Subscriptions (Rule 3.6 / 5.1 E-Stop & Rule 4.3.10 Match End)
        self.create_subscription(Bool, "/safety/estop", self._on_estop_msg, 10)
        self.create_subscription(Bool, "/match/stop", self._on_match_stop_msg, 10)
        self.create_subscription(SafetyStatus, "/safety/status", self._on_safety_status, 10)

        # 10Hz watchdog timer enforcing the 300.0s hard match cutoff (Rule 4.3.1 / 4.3.10)
        self.create_timer(0.1, self._on_match_clock_tick)

    def load_field_config(self) -> tuple[FieldConfig, bool, List[int], float]:
        team_color = str(self.get_parameter("team_color").value).lower()
        cfg = FieldConfig.default_for_team(team_color)

        cfg.max_carry_capacity = int(self.get_parameter("max_carry_capacity").value)
        cfg.match_duration_sec = float(self.get_parameter("match_duration_sec").value)
        cfg.endgame_return_reserve_sec = float(
            self.get_parameter("endgame_return_reserve_sec").value
        )
        cfg.min_harvest_cycle_sec = float(self.get_parameter("min_harvest_cycle_sec").value)
        cfg.min_deposit_trip_sec = float(self.get_parameter("min_deposit_trip_sec").value)
        cfg.max_pull_force_n = float(self.get_parameter("max_pull_force_n").value)
        cfg.min_detach_force_n = float(self.get_parameter("min_detach_force_n").value)
        cfg.vine_length_m = float(self.get_parameter("vine_length_m").value)
        cfg.max_winding_torque_nm = float(self.get_parameter("max_winding_torque_nm").value)
        cfg.max_detect_retries = int(self.get_parameter("max_detect_retries").value)
        cfg.max_clamp_retries = int(self.get_parameter("max_clamp_retries").value)
        cfg.max_ground_recovery_retries = int(
            self.get_parameter("max_ground_recovery_retries").value
        )
        cfg.normal_speed_mps = float(self.get_parameter("normal_speed_mps").value)
        cfg.obstacle_speed_mps = float(self.get_parameter("obstacle_speed_mps").value)
        cfg.precision_speed_mps = float(self.get_parameter("precision_speed_mps").value)
        cfg.opponent_yield_distance_m = float(
            self.get_parameter("opponent_yield_distance_m").value
        )
        cfg.action_wait_timeout_sec = int(self.get_parameter("action_wait_timeout_sec").value)
        cfg.nav_response_timeout_sec = int(self.get_parameter("nav_response_timeout_sec").value)
        cfg.manip_response_timeout_sec = int(self.get_parameter("manip_response_timeout_sec").value)
        cfg.service_wait_timeout_sec = int(self.get_parameter("service_wait_timeout_sec").value)
        cfg.service_response_timeout_sec = int(
            self.get_parameter("service_response_timeout_sec").value
        )
        cfg.start_signal_timeout_sec = int(self.get_parameter("start_signal_timeout_sec").value)

        # Optional YAML override for red waypoints/vines (automatically mirrored if blue)
        self._apply_optional_waypoint_overrides(cfg)

        retry_mode = bool(self.get_parameter("retry_mode").value)
        raw_completed = list(self.get_parameter("completed_vines").value)
        completed_vines = [int(v) for v in raw_completed if 1 <= int(v) <= 5]
        elapsed_before = float(self.get_parameter("elapsed_before_retry_sec").value)
        return cfg, retry_mode, completed_vines, elapsed_before

    def _apply_optional_waypoint_overrides(self, cfg: FieldConfig) -> None:
        for wp_name in list(cfg.waypoints.keys()):
            param_name = f"red_waypoints.{wp_name}"
            if not self.has_parameter(param_name):
                self.declare_parameter(param_name, [0.0, 0.0, 0.0])
            val = list(self.get_parameter(param_name).value)
            if len(val) == 3 and any(abs(float(x)) > 1e-6 for x in val):
                pose = FieldPose(float(val[0]), float(val[1]), float(val[2]))
                cfg.waypoints[wp_name] = (
                    pose.mirrored_for_blue() if cfg.team_color == "blue" else pose
                )

        for vid in range(1, 6):
            param_name = f"red_vine_slots.vine_{vid}"
            if not self.has_parameter(param_name):
                self.declare_parameter(param_name, [0.0, 0.0, 0.0])
            val = list(self.get_parameter(param_name).value)
            if len(val) == 3 and any(abs(float(x)) > 1e-6 for x in val):
                pose = FieldPose(float(val[0]), float(val[1]), float(val[2]))
                cfg.vine_slots[vid] = (
                    pose.mirrored_for_blue() if cfg.team_color == "blue" else pose
                )

    def bind_fsm(self, root_sm, blackboard: Blackboard) -> None:
        self._root_sm = root_sm
        self._blackboard = blackboard

    def publish_telemetry(
        self, bb: Blackboard, from_state: str, to_state: str, outcome: str
    ) -> None:
        msg = MatchState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.team_color = str(bb[BBKeys.TEAM_COLOR])
        msg.current_phase = to_state
        msg.current_state = f"{from_state}->{to_state}({outcome})"

        duration = float(bb[BBKeys.MATCH_DURATION])
        elapsed_before = float(bb[BBKeys.ELAPSED_BEFORE_RETRY])
        start_ts = float(bb[BBKeys.MATCH_START_TIME]) if BBKeys.MATCH_START_TIME in bb else 0.0
        live = (time.monotonic() - start_ts) if start_ts > 0.0 else 0.0
        elapsed = min(duration, elapsed_before + live)
        msg.match_elapsed_sec = float(elapsed)
        msg.match_remaining_sec = float(max(0.0, duration - elapsed))

        msg.left_start_zone = bool(bb[BBKeys.LEFT_START_ZONE])
        msg.detached_count = int(bb[BBKeys.DETACHED_COUNT])
        msg.wound_count = int(bb[BBKeys.WOUND_COUNT])
        msg.deposited_count = int(bb[BBKeys.DEPOSITED_COUNT])
        msg.carrying_count = len(bb[BBKeys.CARRYING_VINES])
        msg.returned_start_zone = bool(bb[BBKeys.RETURNED_START_ZONE])
        msg.estimated_score_a = int(
            estimate_score_a(
                msg.left_start_zone,
                msg.detached_count,
                msg.wound_count,
                msg.deposited_count,
                msg.returned_start_zone,
            )
        )
        msg.retry_mode = bool(bb[BBKeys.RETRY_MODE])
        msg.completed_vine_ids = [int(v) for v in bb[BBKeys.COMPLETED_VINES]]
        self._telemetry_pub.publish(msg)

    def _trigger_preemptive_cancel(self, reason: str) -> None:
        with self._cancel_lock:
            if self._cancel_triggered or self._root_sm is None or self._blackboard is None:
                return
            self._cancel_triggered = True
            self._blackboard[BBKeys.STOP_REASON] = reason
            if reason == "ESTOP":
                self._blackboard[BBKeys.ESTOP_ACTIVE] = True
            elif reason == "MATCH_TIMEOUT":
                self._blackboard[BBKeys.MATCH_STOP_REQUESTED] = True
            self.get_logger().error(
                f"[SAFETY_SUPERVISOR] Preemptive cancel triggered! reason={reason}"
            )
            self._root_sm.cancel_state()

    def _on_estop_msg(self, msg: Bool) -> None:
        if msg.data:
            self._trigger_preemptive_cancel("ESTOP")

    def _on_match_stop_msg(self, msg: Bool) -> None:
        if msg.data:
            self._trigger_preemptive_cancel("MATCH_TIMEOUT")

    def _on_safety_status(self, msg: SafetyStatus) -> None:
        if msg.estop_pressed:
            self._trigger_preemptive_cancel("ESTOP")
        elif msg.match_stop_signal:
            self._trigger_preemptive_cancel("MATCH_TIMEOUT")

    def _on_match_clock_tick(self) -> None:
        if self._blackboard is None or BBKeys.MATCH_START_TIME not in self._blackboard:
            return
        start_ts = float(self._blackboard[BBKeys.MATCH_START_TIME])
        if start_ts <= 0.0:
            return
        duration = float(self._blackboard[BBKeys.MATCH_DURATION])
        elapsed_before = float(self._blackboard[BBKeys.ELAPSED_BEFORE_RETRY])
        if (elapsed_before + (time.monotonic() - start_ts)) >= duration:
            self._trigger_preemptive_cancel("MATCH_TIMEOUT")


def main(args=None) -> None:
    rclpy.init(args=args)

    # Bind YASMIN 6.1.4 internal logging to ROS 2 logging infrastructure
    set_ros_loggers()
    yasmin.YASMIN_LOG_INFO("Starting ROBOCON 2026 《长乐未秧》 Python YASMIN 6.1.4 FSM...")

    supervisor = ChangleFsmSupervisorNode()
    cfg, retry_mode, completed_vines, elapsed_before = supervisor.load_field_config()

    # Spin supervisor node in background thread so safety/timer callbacks run preemptively
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(supervisor)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    # Initialize Blackboard
    bb = Blackboard()
    bb[BBKeys.TEAM_COLOR] = cfg.team_color
    bb[BBKeys.FIELD_CONFIG] = cfg
    bb[BBKeys.RETRY_MODE] = retry_mode
    bb[BBKeys.MAX_CARRY_CAPACITY] = cfg.max_carry_capacity
    bb[BBKeys.MATCH_START_TIME] = 0.0
    bb[BBKeys.ELAPSED_BEFORE_RETRY] = elapsed_before
    bb[BBKeys.MATCH_DURATION] = cfg.match_duration_sec
    bb[BBKeys.STOP_REASON] = ""
    bb[BBKeys.ESTOP_ACTIVE] = False
    bb[BBKeys.MATCH_STOP_REQUESTED] = False
    bb[BBKeys.LEFT_START_ZONE] = retry_mode
    bb[BBKeys.RETURNED_START_ZONE] = False
    bb[BBKeys.COMPLETED_VINES] = completed_vines
    bb[BBKeys.PENDING_VINES] = []
    bb[BBKeys.SKIPPED_VINES] = []
    bb[BBKeys.CARRYING_VINES] = []
    bb[BBKeys.DETACHED_COUNT] = len(completed_vines)
    bb[BBKeys.WOUND_COUNT] = len(completed_vines)
    bb[BBKeys.DEPOSITED_COUNT] = len(completed_vines)

    # Build & strictly validate the hierarchical state machine
    root_sm = build_changle_root_fsm(
        cfg=cfg,
        telemetry_cb=supervisor.publish_telemetry,
        handle_sigint=True,
    )
    supervisor.bind_fsm(root_sm, bb)

    # Publish live FSM structure and transitions to YASMIN Viewer (http://localhost:5000)
    viewer_pub = YasminViewerPub(root_sm, "ROBOCON_CHANGLE_WEIYANG_PY")

    try:
        outcome = root_sm(bb)
        yasmin.YASMIN_LOG_INFO(f"ROBOCON 《长乐未秧》 FSM finished with outcome: {outcome}")
    except KeyboardInterrupt:
        if root_sm.is_running():
            root_sm.cancel_state()
    finally:
        del viewer_pub
        executor.shutdown()
        supervisor.destroy_node()
        YasminNode.destroy_instance()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
