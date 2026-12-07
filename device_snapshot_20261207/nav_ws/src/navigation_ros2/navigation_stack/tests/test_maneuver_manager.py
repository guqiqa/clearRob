import math
import unittest
from pathlib import Path

from navigation_stack.geometry import Pose2D
from navigation_stack.maneuver_manager import (
    ManeuverManager,
    ManeuverPlanningError,
    ManeuverRequest,
)
from navigation_stack.profiles import load_config


ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "config" / "operation_profiles.yaml"


class ManeuverManagerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.manager = ManeuverManager(load_config(CONFIG))
        cls.start = Pose2D(0.0, 0.0, 0.0)

    def test_intent_selects_template(self):
        plan = self.manager.plan(ManeuverRequest(
            intent="RUN_DISTANCE",
            start_pose=self.start,
            distance_m=2.0,
        ))
        self.assertEqual(plan.template_id, "STRAIGHT_RUN")
        self.assertEqual(plan.validation_issues, ())

    def test_auto_change_row_selects_smooth_n_shift(self):
        plan = self.manager.plan(ManeuverRequest(
            intent="CHANGE_TO_NEXT_ROW",
            start_pose=self.start,
            lateral_offset_m=0.5,
            forward_length_m=2.0,
        ))
        self.assertEqual(plan.template_id, "N_SHIFT")
        self.assertAlmostEqual(plan.final_pose.y, 0.5, places=6)

    def test_auto_change_row_without_offset_selects_u_turn(self):
        plan = self.manager.plan(ManeuverRequest(
            intent="CHANGE_TO_NEXT_ROW",
            start_pose=self.start,
        ))
        self.assertEqual(plan.template_id, "U_TURN")
        self.assertAlmostEqual(abs(plan.final_pose.yaw), math.pi, places=6)

    def test_space_limited_turn_selects_three_point_template(self):
        plan = self.manager.plan(ManeuverRequest(
            intent="SPACE_LIMITED_TURN",
            start_pose=self.start,
        ))
        self.assertEqual(plan.template_id, "THREE_POINT_TURN")
        self.assertAlmostEqual(abs(plan.final_pose.yaw), math.pi, places=6)

    def test_required_parameters_are_rejected(self):
        with self.assertRaises(ManeuverPlanningError):
            self.manager.plan(ManeuverRequest(
                intent="RUN_DISTANCE",
                start_pose=self.start,
            ))
        with self.assertRaises(ManeuverPlanningError):
            self.manager.plan(ManeuverRequest(
                intent="SHIFT_TO_NEXT_ROW",
                start_pose=self.start,
            ))

    def test_template_override_changes_limits_not_geometry_algorithm(self):
        plan = self.manager.plan(ManeuverRequest(
            intent="TURN_AROUND",
            start_pose=self.start,
            operation_mode="SWEEPING",
        ))
        # SWEEPING 主速度上限 0.50 m/s，U_TURN 模板 speed_scale=0.75 -> 0.375 m/s
        self.assertAlmostEqual(plan.template_limits.max_speed, 0.375, places=6)
        self.assertAlmostEqual(plan.final_pose.y, 2.07, places=6)

    def test_unknown_mode_and_template_are_rejected(self):
        with self.assertRaises(ManeuverPlanningError):
            self.manager.plan(ManeuverRequest(
                intent="RUN_DISTANCE",
                start_pose=self.start,
                distance_m=1.0,
                operation_mode="UNKNOWN",
            ))
        with self.assertRaises(ManeuverPlanningError):
            self.manager.plan(ManeuverRequest(
                intent="RUN_DISTANCE",
                start_pose=self.start,
                template_id="BAD_TEMPLATE",
                distance_m=1.0,
            ))


if __name__ == "__main__":
    unittest.main()
