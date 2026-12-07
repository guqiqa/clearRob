import math
import unittest

from navigation_stack.geometry import Pose2D
from navigation_stack.templates import TemplateLimits, generate_straight, generate_u_turn
from navigation_stack.tracker import (
    MotionCommand,
    SimulatedChassis,
    TrackerLimits,
    TrajectoryTracker,
)


class TrackerTests(unittest.TestCase):
    def test_straight_trajectory_completes_in_simulation(self):
        template_limits = TemplateLimits(
            min_turn_radius=1.2,
            max_speed=0.35,
            max_angular_velocity=0.4,
            sample_period=0.05,
        )
        trajectory = generate_straight(
            Pose2D(0.0, 0.0, 0.0),
            2.0,
            template_limits,
        )
        tracker = TrajectoryTracker(
            trajectory,
            TrackerLimits(
                max_speed=0.35,
                max_angular_velocity=0.4,
                min_turn_radius=1.2,
                position_tolerance=0.10,
            ),
        )
        chassis = SimulatedChassis(Pose2D(0.0, 0.0, 0.0))

        status = None
        for tick in range(600):
            elapsed = tick * 0.05
            command, status = tracker.update(chassis.pose, elapsed)
            chassis.step(command, 0.05)
            if status.state == "COMPLETED":
                break

        self.assertIsNotNone(status)
        self.assertEqual(status.state, "COMPLETED")
        self.assertAlmostEqual(chassis.pose.x, 2.0, delta=0.16)

    def test_u_turn_completes_without_zero_turn_command(self):
        template_limits = TemplateLimits(
            min_turn_radius=1.2,
            max_speed=0.35,
            max_angular_velocity=0.4,
            sample_period=0.05,
        )
        trajectory = generate_u_turn(
            Pose2D(0.0, 0.0, 0.0),
            1.3,
            template_limits,
        )
        tracker = TrajectoryTracker(
            trajectory,
            TrackerLimits(
                max_speed=0.35,
                max_angular_velocity=0.4,
                min_turn_radius=1.2,
                position_tolerance=0.12,
                heading_tolerance=math.radians(10.0),
                max_cross_track_error=0.85,
            ),
        )
        chassis = SimulatedChassis(Pose2D(0.0, 0.0, 0.0))

        status = None
        commands = []
        for tick in range(1000):
            elapsed = tick * 0.05
            command, status = tracker.update(chassis.pose, elapsed)
            commands.append(command)
            chassis.step(command, 0.05)
            if status.state == "COMPLETED":
                break

        self.assertEqual(status.state, "COMPLETED")
        self.assertTrue(all(
            not (abs(command.linear_x) < 1e-9 and abs(command.angular_z) > 1e-9)
            for command in commands
        ))

    def test_simulated_chassis_rejects_non_positive_dt(self):
        chassis = SimulatedChassis(Pose2D(0.0, 0.0, 0.0))
        with self.assertRaises(ValueError):
            chassis.step(MotionCommand(0.1, 0.0, "TEST"), 0.0)

    def test_nearest_point_does_not_jump_to_nearby_end_of_three_point_turn(self):
        from navigation_stack.templates import generate_three_point_turn

        limits = TemplateLimits(
            min_turn_radius=1.2,
            max_speed=0.4,
            max_angular_velocity=0.5,
            sample_period=0.05,
        )
        trajectory = generate_three_point_turn(
            Pose2D(0.0, 0.0, 0.0),
            1.3,
            limits,
        )
        tracker = TrajectoryTracker(
            trajectory,
            TrackerLimits(
                max_speed=0.4,
                max_angular_velocity=0.5,
                min_turn_radius=1.2,
                nearest_search_window_points=64,
                max_nearest_index_step=16,
            ),
        )
        _, status = tracker.update(Pose2D(0.0, 0.0, 0.0), 0.0)
        self.assertLess(status.nearest_index, 10)


if __name__ == "__main__":
    unittest.main()
