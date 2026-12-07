import math
import unittest
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from demo_mission_manager.mission import (
    MissionConfig,
    MissionExecutor,
    Pose,
    STATE_ABORTED,
    STATE_COMPLETED,
    STATE_ESTOP,
    STATE_RUNNING,
    STATE_STOPPED,
    STATE_TIMEOUT,
    TASK_BACKWARD,
    TASK_FORWARD,
    TASK_RECTANGLE,
    TASK_STOP,
)


START = Pose(0.0, 0.0, 0.0)


class MissionConfigTests(unittest.TestCase):
    def test_unknown_task_rejected(self):
        with self.assertRaises(ValueError):
            MissionConfig(task="FLY").validate()

    def test_bad_corner_radius_rejected(self):
        with self.assertRaises(ValueError):
            MissionConfig(task=TASK_RECTANGLE, side_m=2.0, corner_radius_m=1.2).validate()


class MissionSequencingTests(unittest.TestCase):
    def test_forward_single_goal(self):
        ex = MissionExecutor(MissionConfig(task=TASK_FORWARD, distance_m=1.0))
        goal = ex.start(START, 0.0)
        self.assertEqual(goal.kind, "forward")
        self.assertAlmostEqual(goal.pose.x, 1.0, places=6)
        self.assertAlmostEqual(goal.pose.y, 0.0, places=6)

    def test_backward_single_goal(self):
        ex = MissionExecutor(MissionConfig(task=TASK_BACKWARD, distance_m=1.0))
        goal = ex.start(START, 0.0)
        self.assertEqual(goal.kind, "reverse")
        self.assertAlmostEqual(goal.pose.x, -1.0, places=6)

    def test_rectangle_goals_close_the_loop(self):
        ex = MissionExecutor(MissionConfig(
            task=TASK_RECTANGLE, side_m=2.0, corner_radius_m=0.8, waypoint_step_m=0.4))
        first = ex.start(START, 0.0)
        kinds = [g.kind for g in ex.goals]
        self.assertEqual(kinds.count("arc"), 4)
        self.assertTrue(all(k in ("forward", "straight", "arc") for k in kinds))
        self.assertGreater(len(ex.goals), 6)
        for a, b in zip(ex.goals, ex.goals[1:]):
            step = math.hypot(b.pose.x - a.pose.x, b.pose.y - a.pose.y)
            self.assertLessEqual(step, 2.0 * 0.8 * math.sin(math.pi / 4.0) + 0.01)
        last = ex.goals[-1].pose
        self.assertLess(math.hypot(last.x - first.pose.x, last.y - first.pose.y), 0.61)
        self.assertAlmostEqual(abs(last.yaw - first.pose.yaw) % (2.0 * math.pi), 0.0, places=6)

    def test_completed_statuses_advance_and_finish(self):
        ex = MissionExecutor(MissionConfig(task=TASK_FORWARD, distance_m=1.0))
        ex.start(START, 0.0)
        goal = ex.on_navigation_status(1.0, "COMPLETED", "goal_tolerance", True, "nav-1", True)
        self.assertIsNone(goal)
        self.assertEqual(ex.state, STATE_COMPLETED)

    def test_stale_status_from_previous_goal_ignored(self):
        ex = MissionExecutor(MissionConfig(task=TASK_RECTANGLE, side_m=2.0, corner_radius_m=0.8, waypoint_step_m=0.4))
        ex.start(START, 0.0)
        ex.on_navigation_status(1.0, "RUNNING", "", False, "nav-1")
        # a stale COMPLETED from an older request id must not advance the mission
        self.assertIsNone(ex.on_navigation_status(1.1, "COMPLETED", "goal_tolerance", True, "nav-0", True))
        self.assertEqual(ex.index, 0)
        goal = ex.on_navigation_status(1.2, "COMPLETED", "goal_tolerance", True, "nav-1", True)
        self.assertIsNotNone(goal)
        self.assertEqual(ex.index, 1)

    def test_navigation_abort_stops_mission(self):
        ex = MissionExecutor(MissionConfig(task=TASK_FORWARD))
        ex.start(START, 0.0)
        ex.on_navigation_status(2.0, "ABORT", "LOCALIZATION_FEEDBACK_STALE", True, "nav-1", True)
        self.assertEqual(ex.state, STATE_ABORTED)
        self.assertIn("localization_feedback_stale", ex.reason.lower())

    def test_goal_timeout(self):
        ex = MissionExecutor(MissionConfig(task=TASK_FORWARD, goal_timeout_s=5.0, mission_timeout_s=100.0))
        ex.start(START, 0.0)
        self.assertIsNone(ex.tick(3.0))
        self.assertEqual(ex.tick(6.0), STATE_TIMEOUT)

    def test_mission_timeout(self):
        ex = MissionExecutor(MissionConfig(task=TASK_FORWARD, goal_timeout_s=100.0, mission_timeout_s=5.0))
        ex.start(START, 0.0)
        self.assertEqual(ex.tick(6.0), STATE_TIMEOUT)

    def test_stop_and_estop(self):
        ex = MissionExecutor(MissionConfig(task=TASK_FORWARD))
        ex.start(START, 0.0)
        ex.stop()
        self.assertEqual(ex.state, STATE_STOPPED)

        ex2 = MissionExecutor(MissionConfig(task=TASK_FORWARD))
        ex2.start(START, 0.0)
        ex2.on_fault(STATE_ESTOP, "emergency_stop")
        self.assertEqual(ex2.state, STATE_ESTOP)

    def test_explicit_stop_task_stops_without_creating_goals(self):
        ex = MissionExecutor(MissionConfig(task=TASK_STOP))
        self.assertIsNone(ex.start(START, 1.0))
        self.assertEqual(ex.state, STATE_STOPPED)
        self.assertEqual(ex.reason, "explicit_stop_task")
        self.assertEqual(ex.goals, [])

    def test_navigation_stop_required_without_completion_aborts(self):
        ex = MissionExecutor(MissionConfig(task=TASK_FORWARD))
        ex.start(START, 1.0)
        ex.on_navigation_status(2.0, "RUNNING", "safety_stop", False, "nav-1", True)
        self.assertEqual(ex.state, STATE_ABORTED)
        self.assertIn("safety_stop", ex.reason)

    def test_summary_contains_state_and_segment(self):
        ex = MissionExecutor(MissionConfig(task=TASK_RECTANGLE, side_m=2.0, corner_radius_m=0.8, waypoint_step_m=0.4))
        ex.start(START, 0.0)
        text = ex.summary(1.5)
        self.assertIn("state=RUNNING", text)
        self.assertIn("task=RECTANGLE_LOOP", text)
        self.assertIn("segment=1/", text)


if __name__ == "__main__":
    unittest.main()
