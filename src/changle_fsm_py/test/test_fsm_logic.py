"""Offline unit tests for ROBOCON 2026 《长乐未秧》 FSM domain logic & strategies.

Runs directly with standard Python unittest / pytest without requiring ROS 2 runtime.
"""

from __future__ import annotations

import math
import os
import sys
import unittest

# Allow direct execution without colcon install
PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if PKG_ROOT not in sys.path:
    sys.path.insert(0, PKG_ROOT)

from changle_fsm_py.constants import (
    FIELD_WIDTH_M,
    FieldConfig,
    FieldPose,
    Outcomes,
    build_pending_vines,
    decide_post_deposit_action,
    decide_post_wind_action,
    estimate_score_a,
)


class TestChangleDomainLogic(unittest.TestCase):
    def test_red_blue_mirroring_and_fence_enforcement(self) -> None:
        red = FieldConfig.default_for_team("red")
        blue = FieldConfig.default_for_team("blue")

        # Every configured waypoint and vine slot must obey its own team fence
        for name, pose in red.waypoints.items():
            self.assertTrue(red.is_pose_within_team_fence(pose), f"Red WP {name} invalid")
        for name, pose in blue.waypoints.items():
            self.assertTrue(blue.is_pose_within_team_fence(pose), f"Blue WP {name} invalid")

        # Verify exact Y symmetry around Y = 2.00m (FIELD_WIDTH_M = 4.00m)
        for vid in range(1, 6):
            rp = red.get_vine_pose(vid)
            bp = blue.get_vine_pose(vid)
            self.assertAlmostEqual(rp.x, bp.x, places=4)
            self.assertAlmostEqual(rp.y + bp.y, FIELD_WIDTH_M, places=4)
            self.assertAlmostEqual(rp.yaw, math.pi / 2.0, places=4)
            self.assertAlmostEqual(bp.yaw, -math.pi / 2.0, places=4)

        # Red robot must NOT cross into Blue planting zone (Rule 2.1.4 / 4.6.1(5))
        self.assertFalse(red.is_pose_within_team_fence(FieldPose(3.45, 2.20, 0.0)))
        # Blue robot must NOT cross into Red planting zone
        self.assertFalse(blue.is_pose_within_team_fence(FieldPose(3.45, 1.80, 0.0)))

    def test_retry_pending_vines_filter(self) -> None:
        # Rule 4.4.2: completed vines before retry remain scored; resume remaining only
        self.assertEqual(build_pending_vines([]), [1, 2, 3, 4, 5])
        self.assertEqual(build_pending_vines([1, 2]), [3, 4, 5])
        self.assertEqual(build_pending_vines([1, 3, 5]), [2, 4])
        self.assertEqual(build_pending_vines([1, 2, 3, 4, 5]), [])

    def test_score_a_table_1_calculation(self) -> None:
        # Full sweep: 5 + 5*5 + 5*8 + 5*7 + 5 = 110 pts (Table 1)
        self.assertEqual(estimate_score_a(True, 5, 5, 5, True), 110)
        # Mid-match: left start + 2 detached/wound/deposited, not yet returned -> 5 + 40 = 45
        self.assertEqual(estimate_score_a(True, 2, 2, 2, False), 45)
        # Rule 4.3.10: vine detached/held at buzzer still counts detach (+5), not deposit
        self.assertEqual(estimate_score_a(True, 3, 2, 2, False), 5 + 15 + 16 + 14)

    def test_post_wind_strategy_single_and_multi_vine(self) -> None:
        cfg = FieldConfig.default_for_team("red")

        # Single-vine capacity (1): go deposit immediately after winding 1 vine
        self.assertEqual(
            decide_post_wind_action([2, 3, 4, 5], [1], 1, 240.0, cfg),
            Outcomes.GO_DEPOSIT,
        )

        # Multi-vine capacity (2): plenty of time -> continue harvesting 2nd vine before deposit
        self.assertEqual(
            decide_post_wind_action([2, 3, 4, 5], [1], 2, 240.0, cfg),
            Outcomes.CONTINUE_HARVEST,
        )

        # Multi-vine capacity (2): reached capacity -> go deposit
        self.assertEqual(
            decide_post_wind_action([3, 4, 5], [1, 2], 2, 200.0, cfg),
            Outcomes.GO_DEPOSIT,
        )

        # Multi-vine capacity (2): endgame tight clock (50s left) -> deposit carried now, don't start new harvest!
        self.assertEqual(
            decide_post_wind_action([3, 4, 5], [1], 2, 50.0, cfg),
            Outcomes.GO_DEPOSIT,
        )

        # Carrying 1 vine, only 15s left (< min_deposit_trip_sec=20s) -> prioritize return home
        self.assertEqual(
            decide_post_wind_action([3, 4, 5], [1], 2, 15.0, cfg),
            Outcomes.RETURN_HOME,
        )

        # No pending vines, carrying 0 -> return home immediately
        self.assertEqual(
            decide_post_wind_action([], [], 1, 120.0, cfg),
            Outcomes.RETURN_HOME,
        )

    def test_post_deposit_endgame_decision(self) -> None:
        cfg = FieldConfig.default_for_team("red")

        # Plenty of time & pending vines -> continue harvesting
        self.assertEqual(
            decide_post_deposit_action([4, 5], 150.0, cfg),
            Outcomes.CONTINUE_HARVEST,
        )
        # All vines deposited -> return to start zone (+5 pts & tie-breaker)
        self.assertEqual(
            decide_post_deposit_action([], 150.0, cfg),
            Outcomes.RETURN_HOME,
        )
        # Pending vines exist, but only 60s left (< 35 + 20 + 28 = 83s) -> secure return bonus!
        self.assertEqual(
            decide_post_deposit_action([5], 60.0, cfg),
            Outcomes.RETURN_HOME,
        )


if __name__ == "__main__":
    unittest.main()
