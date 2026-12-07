import unittest
from pathlib import Path

from navigation_stack.direct_navigator import DirectNavigationRequest, DirectNavigator
from navigation_stack.geometry import Pose2D
from navigation_stack.grid_planner import PlannerLimits
from navigation_stack.maneuver_manager import ManeuverManager, ManeuverRequest
from navigation_stack.motion_backends import ExternalSpeedControllerBackend
from navigation_stack.motion_request_adapter import (
    MotionRequestAdapter,
    NavigationPlanExecutor,
)
from navigation_stack.obstacle_model import OCCUPIED, OccupancyGrid
from navigation_stack.profiles import load_config
from navigation_stack.tracker import MotionCommand, TrackingStatus


ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "config" / "operation_profiles.yaml"


class MotionRequestAdapterTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config = load_config(CONFIG)
        cls.profile = cls.config.profiles["SWEEPING"]
        cls.navigator = DirectNavigator(cls.config)
        cls.maneuver_manager = ManeuverManager(cls.config)

    def test_tracker_command_converts_to_motion_request(self):
        adapter = MotionRequestAdapter("req-001")
        request = adapter.from_tracker(
            MotionCommand(0.2, 0.1, "TEST"),
            TrackingStatus("RUNNING", 0.2, 5, 1.0, 0.0, 0.0, 1.0),
            1.0,
        )
        self.assertEqual(request.sequence, 1)
        self.assertEqual(request.linear_x, 0.2)
        self.assertEqual(request.angular_z, 0.1)
        self.assertFalse(request.stop_required)

    def test_motion_request_sequence_is_monotonic(self):
        adapter = MotionRequestAdapter("req-seq")
        first = adapter.from_tracker(
            MotionCommand(0.2, 0.0, "TEST"),
            TrackingStatus("RUNNING", 0.1, 1, 1.0, 0.0, 0.0, 0.0),
            0.0,
        )
        second = adapter.stop(0.1, "manual_stop")
        self.assertEqual(first.sequence, 1)
        self.assertEqual(second.sequence, 2)

    def test_ttl_must_be_positive(self):
        with self.assertRaises(ValueError):
            MotionRequestAdapter("bad-ttl", ttl_s=0.0)

    def test_completed_and_aborted_requests_are_zero_speed(self):
        adapter = MotionRequestAdapter("req-002")
        request = adapter.from_tracker(
            MotionCommand(0.2, 0.1, "TEST"),
            TrackingStatus("ABORTED", 0.4, 7, 0.5, 0.1, 0.3, 2.0, "test_abort"),
            2.0,
        )
        self.assertEqual(request.linear_x, 0.0)
        self.assertEqual(request.angular_z, 0.0)
        self.assertTrue(request.stop_required)
        self.assertEqual(request.reason, "test_abort")

    def test_zero_radius_rotation_is_rejected(self):
        adapter = MotionRequestAdapter("req-003")
        with self.assertRaises(ValueError):
            adapter.from_tracker(
                MotionCommand(0.0, 0.1, "BAD"),
                TrackingStatus("RUNNING", 0.0, 0, 0.0, 0.0, 0.0, 0.0),
                0.0,
            )

    def test_wait_plan_outputs_stop_request(self):
        grid = OccupancyGrid.empty(20, 20, 0.5)
        plan = self.navigator.navigate(DirectNavigationRequest(
            Pose2D(1.0, 1.0, 0.0),
            Pose2D(5.0, 1.0, 0.0),
            grid,
            dynamic_obstacle_state="BLOCKED",
        ))
        executor = NavigationPlanExecutor(plan, self.profile.tracker_limits, "wait-001")
        request, status = executor.update(Pose2D(1.0, 1.0, 0.0), 0.0)
        self.assertIsNone(status)
        self.assertTrue(request.stop_required)
        self.assertEqual(request.linear_x, 0.0)
        self.assertIn("dynamic_obstacle_stop", request.safety_constraints)

    def test_direct_path_plan_emits_running_request(self):
        grid = OccupancyGrid.empty(40, 20, 0.25)
        plan = self.navigator.navigate(DirectNavigationRequest(
            Pose2D(1.0, 1.0, 0.0),
            Pose2D(5.0, 1.0, 0.0),
            grid,
            planner_limits=PlannerLimits(robot_radius_m=0.0, safety_margin_m=0.0),
        ))
        executor = NavigationPlanExecutor(plan, self.profile.tracker_limits, "nav-001")
        request, status = executor.update(Pose2D(1.0, 1.0, 0.0), 0.0)
        self.assertIsNotNone(status)
        self.assertEqual(request.state, "RUNNING")
        self.assertGreater(request.linear_x, 0.0)
        self.assertFalse(request.is_zero_turn)

    def test_no_path_plan_outputs_abort_stop_request(self):
        wall = [(5, y, OCCUPIED) for y in range(12)]
        grid = OccupancyGrid.empty(12, 12, 0.5).with_cells(wall)
        plan = self.navigator.navigate(DirectNavigationRequest(
            Pose2D(1.0, 2.0, 0.0),
            Pose2D(5.0, 2.0, 0.0),
            grid,
            allow_maneuver_templates=False,
            planner_limits=PlannerLimits(robot_radius_m=0.0, safety_margin_m=0.0),
        ))
        executor = NavigationPlanExecutor(plan, self.profile.tracker_limits, "abort-001")
        request, status = executor.update(Pose2D(1.0, 2.0, 0.0), 0.0)
        self.assertIsNone(status)
        self.assertTrue(request.stop_required)
        self.assertEqual(request.linear_x, 0.0)
        self.assertEqual(request.angular_z, 0.0)
        self.assertEqual(request.reason, "NO_PATH")

    def test_external_speed_controller_backend_uses_same_contract(self):
        class Controller:
            def update(self, pose, elapsed):
                return (
                    MotionCommand(0.15, 0.02, "EXTERNAL"),
                    TrackingStatus("RUNNING", 0.3, 2, 0.5, 0.0, 0.0, elapsed),
                )

        grid = OccupancyGrid.empty(40, 20, 0.25)
        plan = self.navigator.navigate(DirectNavigationRequest(
            Pose2D(1.0, 1.0, 0.0),
            Pose2D(5.0, 1.0, 0.0),
            grid,
            planner_limits=PlannerLimits(robot_radius_m=0.0, safety_margin_m=0.0),
        ))
        backend = ExternalSpeedControllerBackend(Controller())
        executor = NavigationPlanExecutor(
            plan,
            self.profile.tracker_limits,
            "external-001",
            backend=backend,
        )
        request, status = executor.update(Pose2D(1.0, 1.0, 0.0), 0.4)
        self.assertEqual(status.state, "RUNNING")
        self.assertEqual(request.phase, "EXTERNAL")
        self.assertEqual(request.linear_x, 0.15)
        self.assertFalse(request.stop_required)

    def test_external_backend_zero_radius_rotation_is_rejected(self):
        class BadController:
            def update(self, pose, elapsed):
                return (
                    MotionCommand(0.0, 0.1, "BAD_EXTERNAL"),
                    TrackingStatus("RUNNING", 0.0, 0, 1.0, 0.0, 0.0, elapsed),
                )

        grid = OccupancyGrid.empty(40, 20, 0.25)
        plan = self.navigator.navigate(DirectNavigationRequest(
            Pose2D(1.0, 1.0, 0.0),
            Pose2D(5.0, 1.0, 0.0),
            grid,
            planner_limits=PlannerLimits(robot_radius_m=0.0, safety_margin_m=0.0),
        ))
        executor = NavigationPlanExecutor(
            plan,
            self.profile.tracker_limits,
            "external-bad",
            backend=ExternalSpeedControllerBackend(BadController()),
        )
        with self.assertRaises(ValueError):
            executor.update(Pose2D(1.0, 1.0, 0.0), 0.0)

    def test_templates_emit_requests_through_unified_backend(self):
        cases = (
            ManeuverRequest("RUN_DISTANCE", Pose2D(0.0, 0.0, 0.0), distance_m=1.0),
            ManeuverRequest("TURN_AROUND", Pose2D(0.0, 0.0, 0.0)),
            ManeuverRequest("SPACE_LIMITED_TURN", Pose2D(0.0, 0.0, 0.0)),
            ManeuverRequest(
                "SHIFT_TO_NEXT_ROW",
                Pose2D(0.0, 0.0, 0.0),
                lateral_offset_m=0.5,
                forward_length_m=2.0,
            ),
        )
        for index, maneuver_request in enumerate(cases):
            with self.subTest(intent=maneuver_request.intent):
                maneuver_plan = self.maneuver_manager.plan(maneuver_request)
                nav_plan = type("Plan", (), {
                    "trajectory": maneuver_plan.trajectory,
                    "execution_mode": maneuver_plan.template_id,
                    "status": "OK",
                    "failure_reason": "",
                    "safety_constraints": (),
                })()
                executor = NavigationPlanExecutor(
                    nav_plan,
                    maneuver_plan.tracker_limits,
                    f"template-{index}",
                )
                request, status = executor.update(maneuver_request.start_pose, 0.0)
                self.assertIsNotNone(status)
                self.assertFalse(request.is_zero_turn)


if __name__ == "__main__":
    unittest.main()
