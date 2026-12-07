import math
import unittest

from navigation_stack.geometry import Pose2D
from navigation_stack.templates import (
    MotionTemplateError,
    TemplateLimits,
    generate_n_shift,
    generate_straight,
    generate_three_point_turn,
    generate_u_turn,
)
from navigation_stack.validator import validate_template


LIMITS = TemplateLimits(
    min_turn_radius=1.2,
    max_speed=0.4,
    max_angular_velocity=0.5,
    max_angular_acceleration=2.0,
)


class NavigationTemplateTests(unittest.TestCase):
    def test_straight_reaches_requested_distance(self):
        start = Pose2D(0.0, 0.0, 0.0)
        trajectory = generate_straight(start, 2.0, LIMITS)
        self.assertAlmostEqual(trajectory[-1].pose.x, 2.0, places=6)
        self.assertAlmostEqual(trajectory[-1].pose.y, 0.0, places=6)
        self.assertEqual(validate_template(trajectory, LIMITS), [])

    def test_u_turn_changes_heading_and_respects_radius(self):
        start = Pose2D(0.0, 0.0, 0.0)
        trajectory = generate_u_turn(start, 1.3, LIMITS)
        self.assertAlmostEqual(
            abs(trajectory[-1].pose.yaw), math.pi, places=6
        )
        self.assertAlmostEqual(trajectory[-1].pose.y, 2.6, places=6)
        self.assertEqual(validate_template(trajectory, LIMITS), [])

    def test_u_turn_rejects_small_radius(self):
        with self.assertRaises(MotionTemplateError):
            generate_u_turn(Pose2D(0.0, 0.0, 0.0), 0.5, LIMITS)

    def test_three_point_turn_reverses_middle_segment_and_finishes_opposite(self):
        trajectory = generate_three_point_turn(
            Pose2D(0.0, 0.0, 0.0),
            1.3,
            LIMITS,
        )
        self.assertAlmostEqual(abs(trajectory[-1].pose.yaw), math.pi, places=6)
        self.assertTrue(any(point.linear_velocity < 0.0 for point in trajectory))
        phases = [point.phase for point in trajectory]
        self.assertIn("THREE_POINT_BRAKE_TO_REVERSE", phases)
        self.assertIn("THREE_POINT_SETTLE_REVERSE", phases)
        self.assertIn("THREE_POINT_BRAKE_TO_FORWARD", phases)
        self.assertTrue(all(
            point.linear_velocity == 0.0 and point.angular_velocity == 0.0
            for point in trajectory
            if "BRAKE" in point.phase or "SETTLE" in point.phase
        ))
        self.assertEqual(validate_template(trajectory, LIMITS), [])
        self.assertTrue(all(
            not (
                abs(point.linear_velocity) < 1e-9
                and abs(point.angular_velocity) > 1e-9
            )
            for point in trajectory
        ))

    def test_n_shift_preserves_final_heading(self):
        start = Pose2D(1.0, 2.0, 0.0)
        trajectory = generate_n_shift(start, 0.5, 2.0, LIMITS)
        self.assertAlmostEqual(trajectory[-1].pose.x, 3.0, places=6)
        self.assertAlmostEqual(trajectory[-1].pose.y, 2.5, places=6)
        self.assertAlmostEqual(trajectory[-1].pose.yaw, 0.0, places=6)
        self.assertEqual(validate_template(trajectory, LIMITS), [])

    def test_all_templates_use_the_same_validation_entry_point(self):
        start = Pose2D(0.0, 0.0, 0.0)
        trajectories = [
            generate_straight(start, 2.0, LIMITS),
            generate_u_turn(start, 1.3, LIMITS),
            generate_three_point_turn(start, 1.3, LIMITS),
            generate_n_shift(start, 0.5, 2.0, LIMITS),
        ]
        for trajectory in trajectories:
            self.assertEqual(validate_template(trajectory, LIMITS), [])


if __name__ == "__main__":
    unittest.main()
