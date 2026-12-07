"""Fixed-mission execution logic for the ground demo (ROS-free).

Supports only FORWARD, BACKWARD, RECTANGLE_LOOP and STOP. The module has no
ROS dependency so the sequencing, timeout and fault behaviour can be tested
offline; node.py is a thin ROS wrapper around MissionExecutor.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

TASK_FORWARD = "FORWARD"
TASK_BACKWARD = "BACKWARD"
TASK_RECTANGLE = "RECTANGLE_LOOP"
TASK_STOP = "STOP"
TASKS = (TASK_FORWARD, TASK_BACKWARD, TASK_RECTANGLE, TASK_STOP)

STATE_IDLE = "IDLE"
STATE_RUNNING = "RUNNING"
STATE_COMPLETED = "COMPLETED"
STATE_STOPPED = "STOPPED"
STATE_ESTOP = "ESTOP"
STATE_CHASSIS_FAULT = "CHASSIS_FAULT"
STATE_LOCALIZATION_FAULT = "LOCALIZATION_FAULT"
STATE_TIMEOUT = "TIMEOUT"
STATE_ABORTED = "ABORTED"


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class MissionConfig:
    task: str = TASK_FORWARD
    distance_m: float = 1.0
    side_m: float = 2.0
    corner_radius_m: float = 0.8
    waypoint_step_m: float = 0.4
    goal_timeout_s: float = 90.0
    mission_timeout_s: float = 900.0

    def validate(self) -> None:
        if self.task not in TASKS:
            raise ValueError("unknown task: %s" % self.task)
        if self.task in (TASK_FORWARD, TASK_BACKWARD) and self.distance_m <= 0.0:
            raise ValueError("distance_m must be positive")
        if self.task == TASK_RECTANGLE:
            if self.side_m <= 0.0:
                raise ValueError("side_m must be positive")
            if self.corner_radius_m <= 0.0 or 2.0 * self.corner_radius_m >= self.side_m:
                raise ValueError("corner_radius_m must be positive and below side_m/2")
            if self.waypoint_step_m <= 0.0:
                raise ValueError("waypoint_step_m must be positive")
        if self.goal_timeout_s <= 0.0 or self.mission_timeout_s <= 0.0:
            raise ValueError("timeouts must be positive")


@dataclass(frozen=True)
class GoalCommand:
    kind: str          # "forward", "reverse" or "arc"
    pose: Pose


def straight_goal(start: Pose, distance_m: float, reverse: bool = False) -> GoalCommand:
    sign = -1.0 if reverse else 1.0
    pose = Pose(
        start.x + sign * distance_m * math.cos(start.yaw),
        start.y + sign * distance_m * math.sin(start.yaw),
        start.yaw,
    )
    return GoalCommand("reverse" if reverse else "forward", pose)


def _straight(start: Pose, length_m: float, step_m: float) -> list[GoalCommand]:
    goals: list[GoalCommand] = []
    remaining = length_m
    pose = start
    while remaining > 1e-6:
        step = min(step_m, remaining)
        # grid-free straight segment: navigation_node builds the trajectory directly
        goal = GoalCommand("straight", straight_goal(pose, step).pose)
        goals.append(goal)
        pose = goal.pose
        remaining -= step
    return goals


def _arc_goal(start: Pose, radius_m: float, delta_yaw: float) -> GoalCommand:
    """Single circular-arc goal: target position and target heading of the arc end."""
    sign = 1.0 if delta_yaw >= 0.0 else -1.0
    radius = sign * radius_m
    theta = start.yaw + delta_yaw
    x = start.x + radius * (math.sin(theta) - math.sin(start.yaw))
    y = start.y - radius * (math.cos(theta) - math.cos(start.yaw))
    return GoalCommand("arc", Pose(x, y, theta))


def rounded_rectangle_path(
    start: Pose,
    side_m: float,
    radius_m: float,
    step_m: float,
) -> list[GoalCommand]:
    """Closed rounded-rectangle loop, counter-clockwise, starting at heading +x.

    Straights are split into short forward goals; each 90 degree corner is one
    arc goal executed by navigation_node as a constant-curvature arc.
    """
    straight_len = side_m - 2.0 * radius_m
    quarter = math.pi / 2.0
    goals: list[GoalCommand] = []
    pose = start
    for _corner in range(4):
        goals += _straight(pose, straight_len, step_m)
        pose = goals[-1].pose
        goal = _arc_goal(pose, radius_m, quarter)
        goals.append(goal)
        pose = goal.pose
    return goals


class MissionExecutor:
    """Deterministic mission state machine.

    The ROS wrapper feeds odometry-derived start pose, navigation status and
    fault flags, and publishes the returned goal commands.
    """

    def __init__(self, config: MissionConfig):
        config.validate()
        self.config = config
        self.state = STATE_IDLE
        self.reason = ""
        self.goals: list[GoalCommand] = []
        self.index = -1
        self.started_s = 0.0
        self.goal_started_s = 0.0
        self.request_id = None
        self._seen_status = False

    # ------------------------------------------------------------------ start
    def start(self, start_pose: Pose, now_s: float) -> GoalCommand | None:
        if self.state == STATE_RUNNING:
            raise RuntimeError("mission already running")
        self.reason = ""
        self.started_s = now_s
        self.request_id = None
        self._seen_status = False
        self.goals = self._build_goals(start_pose)
        self.index = -1
        if self.config.task == TASK_STOP:
            self.state = STATE_STOPPED
            self.reason = "explicit_stop_task"
            return None
        self.state = STATE_RUNNING
        return self._advance(now_s)

    def _build_goals(self, start_pose: Pose) -> list[GoalCommand]:
        if self.config.task == TASK_FORWARD:
            return [straight_goal(start_pose, self.config.distance_m, reverse=False)]
        if self.config.task == TASK_BACKWARD:
            return [straight_goal(start_pose, self.config.distance_m, reverse=True)]
        if self.config.task == TASK_RECTANGLE:
            return rounded_rectangle_path(
                start_pose, self.config.side_m, self.config.corner_radius_m,
                self.config.waypoint_step_m,
            )
        return []

    def _advance(self, now_s: float) -> GoalCommand | None:
        self.index += 1
        if self.index >= len(self.goals):
            self.state = STATE_COMPLETED
            self.reason = "mission_done" if self.goals else "empty_mission"
            return None
        self.goal_started_s = now_s
        self.request_id = None
        self._seen_status = False
        return self.goals[self.index]

    # --------------------------------------------------------------- feedback
    def on_navigation_status(
        self,
        now_s: float,
        state: str,
        reason: str,
        goal_reached: bool,
        request_id: str = "",
        stop_required: bool = False,
    ) -> GoalCommand | None:
        if self.state != STATE_RUNNING:
            return None
        if request_id:
            if self.request_id is None:
                self.request_id = request_id
            elif request_id != self.request_id:
                return None  # stale status from the previous goal
        if state == "COMPLETED" and goal_reached:
            return self._advance(now_s)
        if state in ("ABORT", "FAILED", "ABORTED", "TIMEOUT") or stop_required:
            self.state = STATE_ABORTED
            label = state.lower() if state else "unknown"
            self.reason = "navigation_%s:%s" % (label, reason or "stop_required")
        return None

    def on_fault(self, state: str, reason: str) -> None:
        if self.state == STATE_RUNNING:
            self.state = state
            self.reason = reason

    def stop(self, reason: str = "operator_stop") -> None:
        if self.state in (STATE_RUNNING, STATE_IDLE):
            self.state = STATE_STOPPED
            self.reason = reason

    # ------------------------------------------------------------------ ticks
    def tick(self, now_s: float) -> str | None:
        """Return a failure state string when a mission/goal timeout expires."""
        if self.state != STATE_RUNNING:
            return None
        if now_s - self.started_s > self.config.mission_timeout_s:
            self.state = STATE_TIMEOUT
            self.reason = "mission_timeout"
            return self.state
        if self.index >= 0 and now_s - self.goal_started_s > self.config.goal_timeout_s:
            self.state = STATE_TIMEOUT
            self.reason = "goal_timeout:segment_%d" % self.index
            return self.state
        return None

    # ---------------------------------------------------------------- summary
    def summary(self, now_s: float) -> str:
        total = len(self.goals)
        segment = min(self.index + 1, total)
        elapsed = max(0.0, now_s - self.started_s) if self.started_s > 0.0 else 0.0
        return "state=%s;task=%s;segment=%d/%d;reason=%s;elapsed=%.1f" % (
            self.state, self.config.task, segment, total, self.reason, elapsed,
        )
