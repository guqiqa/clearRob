import math
import unittest
from pathlib import Path

from navigation_stack.direct_navigator import (
    DirectNavigationRequest,
    DirectNavigator,
)
from navigation_stack.direct_navigation_runner import run_direct_navigation_matrix
from navigation_stack.geometry import Pose2D
from navigation_stack.grid_planner import PlannerLimits, plan
from navigation_stack.obstacle_model import FREE, OCCUPIED, UNKNOWN, OccupancyGrid
from navigation_stack.path_smoother import smooth_path
from navigation_stack.profiles import load_config
from navigation_stack.tracker import TrajectoryTracker
from navigation_stack.validator import validate_template


ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "config" / "operation_profiles.yaml"


def grid(width=40, height=30, resolution=0.25):
    return OccupancyGrid.empty(
        width=width,
        height=height,
        resolution_m=resolution,
        unknown_is_blocked=True,
    )


class DirectNavigationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config = load_config(CONFIG)
        cls.navigator = DirectNavigator(cls.config)
        cls.profile = cls.config.profiles["SWEEPING"]

    def test_empty_grid_astar_reaches_goal(self):
        world = grid()
        result = plan(
            world,
            Pose2D(1.0, 1.0, 0.0),
            Pose2D(6.0, 1.0, 0.0),
            PlannerLimits(robot_radius_m=0.0, safety_margin_m=0.0),
        )
        self.assertTrue(result.ok)
        self.assertGreater(len(result.points), 1)
        self.assertAlmostEqual(result.points[0].x, 1.0)
        self.assertAlmostEqual(result.points[-1].x, 6.0)

    def test_inflation_blocks_cells_around_obstacle(self):
        world = grid(width=10, height=10, resolution=0.5).with_cells([
            (5, 5, OCCUPIED),
        ])
        inflated = world.inflate(0.75)
        self.assertFalse(inflated.is_passable_cell(5, 5))
        self.assertFalse(inflated.is_passable_cell(5, 6))
        self.assertTrue(world.is_passable_cell(5, 6))

    def test_start_goal_and_no_path_failures_are_explicit(self):
        blocked_start = grid(width=12, height=12, resolution=0.5).with_cells([
            (1, 1, OCCUPIED),
        ])
        start_result = plan(
            blocked_start,
            Pose2D(0.75, 0.75, 0.0),
            Pose2D(4.0, 4.0, 0.0),
            PlannerLimits(robot_radius_m=0.0, safety_margin_m=0.0),
        )
        self.assertEqual(start_result.failure_reason, "START_BLOCKED")

        wall = [
            (5, y, OCCUPIED) for y in range(12)
        ]
        no_path = grid(width=12, height=12, resolution=0.5).with_cells(wall)
        no_path_result = plan(
            no_path,
            Pose2D(1.0, 2.0, 0.0),
            Pose2D(5.0, 2.0, 0.0),
            PlannerLimits(robot_radius_m=0.0, safety_margin_m=0.0),
        )
        self.assertEqual(no_path_result.failure_reason, "NO_PATH")

    def test_diagonal_move_does_not_cut_obstacle_corner(self):
        world = grid(width=4, height=4, resolution=1.0).with_cells([
            (1, 0, OCCUPIED),
            (0, 1, OCCUPIED),
        ])
        result = plan(
            world,
            Pose2D(0.5, 0.5, 0.0),
            Pose2D(2.5, 2.5, 0.0),
            PlannerLimits(robot_radius_m=0.0, safety_margin_m=0.0),
        )
        self.assertEqual(result.failure_reason, "NO_PATH")

    def test_unknown_cells_can_be_blocked(self):
        world = grid(width=5, height=5, resolution=1.0).with_cells([
            (2, 2, UNKNOWN),
        ])
        self.assertFalse(world.is_passable_cell(2, 2))

    def test_smoother_preserves_endpoints_and_validates_trajectory(self):
        world = grid(width=80, height=40, resolution=0.25)
        points = (
            Pose2D(1.0, 2.0, 0.0),
            Pose2D(4.0, 2.0, 0.0),
            Pose2D(4.0, 5.0, 0.0),
            Pose2D(8.0, 5.0, 0.0),
        )
        smoothed = smooth_path(points, world, self.profile.template_limits)
        self.assertTrue(smoothed.ok, smoothed.failure_reason)
        self.assertAlmostEqual(smoothed.trajectory[0].pose.x, 1.0)
        self.assertAlmostEqual(smoothed.trajectory[-1].pose.x, 8.0)
        self.assertEqual(
            validate_template(list(smoothed.trajectory), self.profile.template_limits),
            [],
        )

    def test_smoother_fails_without_returning_partial_collision_path(self):
        world = grid(width=40, height=30, resolution=0.25).with_cells([
            (x, 8, OCCUPIED) for x in range(4, 25)
        ])
        points = (
            Pose2D(1.0, 2.0, 0.0),
            Pose2D(7.0, 2.0, 0.0),
        )
        smoothed = smooth_path(points, world, self.profile.template_limits)
        self.assertFalse(smoothed.ok)
        self.assertEqual(smoothed.trajectory, ())

    def test_direct_navigation_empty_grid_uses_direct_path_and_tracker(self):
        request = DirectNavigationRequest(
            start_pose=Pose2D(1.0, 1.0, 0.0),
            goal_pose=Pose2D(5.0, 1.0, 0.0),
            occupancy_grid=grid(width=40, height=20, resolution=0.25),
            planner_limits=PlannerLimits(robot_radius_m=0.0, safety_margin_m=0.0),
        )
        nav_plan = self.navigator.navigate(request)
        self.assertEqual(nav_plan.status, "OK")
        self.assertEqual(nav_plan.execution_mode, "DIRECT_PATH")
        tracker = TrajectoryTracker(list(nav_plan.trajectory), self.profile.tracker_limits)
        command, status = tracker.update(request.start_pose, 0.0)
        self.assertEqual(status.state, "RUNNING")
        self.assertGreater(command.linear_x, 0.0)

    def test_dynamic_obstacle_waits_for_clearance(self):
        request = DirectNavigationRequest(
            start_pose=Pose2D(1.0, 1.0, 0.0),
            goal_pose=Pose2D(5.0, 1.0, 0.0),
            occupancy_grid=grid(),
            dynamic_obstacle_state="BLOCKED",
        )
        nav_plan = self.navigator.navigate(request)
        self.assertEqual(nav_plan.execution_mode, "WAIT_FOR_CLEARANCE")
        self.assertEqual(nav_plan.status, "WAIT")

    def test_static_obstacle_can_plan_direct_path_around_block(self):
        world = grid(width=100, height=60, resolution=0.25).with_cells([
            (x, y, OCCUPIED)
            for x in range(24, 36)
            for y in range(8, 18)
        ])
        request = DirectNavigationRequest(
            start_pose=Pose2D(1.0, 3.0, 0.0),
            goal_pose=Pose2D(16.0, 3.0, 0.0),
            occupancy_grid=world,
            planner_limits=PlannerLimits(robot_radius_m=0.0, safety_margin_m=0.0),
        )
        nav_plan = self.navigator.navigate(request)
        self.assertEqual(nav_plan.status, "OK")
        self.assertEqual(nav_plan.execution_mode, "DIRECT_PATH")
        self.assertGreater(len(nav_plan.trajectory), 2)

    def test_blocked_goal_returns_abort(self):
        world = grid(width=20, height=20, resolution=0.5).with_cells([
            (10, 10, OCCUPIED),
        ])
        request = DirectNavigationRequest(
            start_pose=Pose2D(1.0, 1.0, 0.0),
            goal_pose=Pose2D(5.25, 5.25, 0.0),
            occupancy_grid=world,
            planner_limits=PlannerLimits(robot_radius_m=0.0, safety_margin_m=0.0),
            allow_maneuver_templates=False,
        )
        nav_plan = self.navigator.navigate(request)
        self.assertEqual(nav_plan.execution_mode, "ABORT")
        self.assertEqual(nav_plan.failure_reason, "GOAL_BLOCKED")

    def test_space_limited_turn_uses_three_point_template(self):
        world = grid(width=20, height=20, resolution=0.5)
        request = DirectNavigationRequest(
            start_pose=Pose2D(5.0, 5.0, 0.0),
            goal_pose=Pose2D(5.1, 5.0, math.pi),
            occupancy_grid=world,
            allow_reverse=True,
            allow_maneuver_templates=True,
            planner_limits=PlannerLimits(robot_radius_m=0.0, safety_margin_m=0.0),
        )
        nav_plan = self.navigator.navigate(request)
        self.assertEqual(nav_plan.execution_mode, "THREE_POINT_TURN")
        self.assertEqual(nav_plan.selected_template, "THREE_POINT_TURN")

    def test_wide_turn_without_reverse_uses_u_turn_template(self):
        world = grid(width=20, height=20, resolution=0.5)
        request = DirectNavigationRequest(
            start_pose=Pose2D(5.0, 5.0, 0.0),
            goal_pose=Pose2D(5.1, 5.0, math.pi),
            occupancy_grid=world,
            allow_reverse=False,
            allow_maneuver_templates=True,
            planner_limits=PlannerLimits(robot_radius_m=0.0, safety_margin_m=0.0),
        )
        nav_plan = self.navigator.navigate(request)
        self.assertEqual(nav_plan.execution_mode, "U_TURN")
        self.assertEqual(nav_plan.selected_template, "U_TURN")

    def test_direct_navigation_matrix_covers_core_scenarios(self):
        results = run_direct_navigation_matrix(
            CONFIG,
            profiles=("SWEEPING",),
            scenario_names=(
                "CLEAR_DIRECT",
                "DYNAMIC_WAIT",
                "SPACE_LIMITED_TURN",
                "NO_PATH",
            ),
        )
        self.assertEqual(len(results), 16)
        scenarios = {result.scenario for result in results}
        self.assertEqual(scenarios, {
            "CLEAR_DIRECT",
            "DYNAMIC_WAIT",
            "SPACE_LIMITED_TURN",
            "NO_PATH",
        })
        self.assertTrue(all(
            result.classification in {"PASS", "DEGRADED", "ABORT"}
            for result in results
        ))


if __name__ == "__main__":
    unittest.main()
