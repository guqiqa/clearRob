"""Local replanning and deterministic left/right detour selection.

This module is ROS-free. It builds on the existing grid A* planner and the
conservative path smoother, adding:

* remaining-path collision checks against the inflated occupancy grid;
* left/right A* candidate generation with a deterministic tie-break;
* the documented 1e-3 cost tie tolerance (left wins ties);
* clearance-based side selection;
* side hysteresis so the robot does not oscillate between equal channels;
* a small state machine with the 0.5 s replan cooldown and automatic
  WAIT_FOR_CLEARANCE recovery.

The ROS node only publishes the resulting NavigationPlan; all decision logic
stays here so it can be unit tested without ROS or hardware.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from .direct_navigator import NavigationPlan
from .geometry import Pose2D, TrajectoryPoint, distance
from .grid_planner import PlannedPath, PlannerLimits, plan as plan_grid_path
from .obstacle_model import OccupancyGrid
from .path_smoother import smooth_path
from .profiles import NavigationConfig, OperationProfile

SIDE_LEFT = "LEFT"
SIDE_RIGHT = "RIGHT"
SIDE_NONE = "NONE"
SIDES = (SIDE_LEFT, SIDE_RIGHT)

REASON_NO_SAFE_DETOUR = "NO_SAFE_DETOUR"
REASON_AVOID_LEFT = "AVOID_LEFT"
REASON_AVOID_RIGHT = "AVOID_RIGHT"

TIE_COST_TOLERANCE_M = 1e-3
SIDE_SWITCH_COST_MARGIN_M = 0.05
DEFAULT_MIN_CLEARANCE_M = 0.30
SIDE_DETECTION_MIN_OFFSET_M = 0.20

STATUS_NONE = "NONE"
STATUS_REPLANNED = "REPLANNED"
STATUS_WAIT = "WAIT"


@dataclass(frozen=True)
class DetourCandidate:
    """One side-preferring A* + smoothing attempt."""

    side: str
    trajectory: tuple[TrajectoryPoint, ...] = ()
    planned: PlannedPath | None = None
    cost_m: float = float("inf")
    clearance_m: float = 0.0
    failure_reason: str = ""

    @property
    def ok(self) -> bool:
        return (
            bool(self.trajectory)
            and self.planned is not None
            and self.planned.ok
            and not self.failure_reason
        )


@dataclass(frozen=True)
class DetourPlan:
    """Selected forward-only detour, or the explicit NO_SAFE_DETOUR result."""

    ok: bool
    side: str = SIDE_NONE
    trajectory: tuple[TrajectoryPoint, ...] = ()
    planned: PlannedPath | None = None
    cost_m: float = float("inf")
    clearance_m: float = 0.0
    failure_reason: str = ""
    detail: str = ""
    candidates: tuple[DetourCandidate, ...] = ()


@dataclass(frozen=True)
class ReplanSettings:
    """Tunables for the local replanning state machine."""

    enabled: bool = True
    cooldown_s: float = 0.50
    min_clearance_m: float = DEFAULT_MIN_CLEARANCE_M
    tie_cost_tolerance_m: float = TIE_COST_TOLERANCE_M
    side_switch_margin_m: float = SIDE_SWITCH_COST_MARGIN_M
    failure_confirmations: int = 1

    def validate(self) -> None:
        if self.cooldown_s < 0.0:
            raise ValueError("cooldown_s must not be negative")
        if self.min_clearance_m < 0.0:
            raise ValueError("min_clearance_m must not be negative")
        if self.tie_cost_tolerance_m < 0.0:
            raise ValueError("tie_cost_tolerance_m must not be negative")
        if self.side_switch_margin_m < 0.0:
            raise ValueError("side_switch_margin_m must not be negative")
        if self.failure_confirmations < 1:
            raise ValueError("failure_confirmations must be positive")


@dataclass(frozen=True)
class ReplanOutcome:
    """Result of one grid-triggered replanning opportunity."""

    status: str = STATUS_NONE
    plan: NavigationPlan | None = None
    side: str = SIDE_NONE
    reason: str = ""
    cost_m: float = float("inf")
    trajectory: tuple[TrajectoryPoint, ...] = ()
    candidates: tuple[DetourCandidate, ...] = ()
    detail: str = ""

    @property
    def changed(self) -> bool:
        return self.status != STATUS_NONE


def detour_reason(side: str) -> str:
    if side == SIDE_LEFT:
        return REASON_AVOID_LEFT
    if side == SIDE_RIGHT:
        return REASON_AVOID_RIGHT
    return "LOCAL_REPLAN"


def path_side(
    points: tuple[Pose2D, ...] | list[Pose2D],
    start: Pose2D,
    goal: Pose2D,
) -> str:
    """Classify a path by its dominant lateral offset from start->goal.

    Positive lateral offset is the robot-left side of the initial bearing
    (odom +Y for heading 0 rad). Paths on the direct line are SIDE_NONE.
    """
    dx = goal.x - start.x
    dy = goal.y - start.y
    length = math.hypot(dx, dy)
    if length < 1e-9 or not points:
        return SIDE_NONE
    dominant = 0.0
    for point in points:
        lateral = (dx * (point.y - start.y) - dy * (point.x - start.x)) / length
        if abs(lateral) > abs(dominant):
            dominant = lateral
    if dominant > SIDE_DETECTION_MIN_OFFSET_M:
        return SIDE_LEFT
    if dominant < -SIDE_DETECTION_MIN_OFFSET_M:
        return SIDE_RIGHT
    return SIDE_NONE


def inflate_for_planning(grid: OccupancyGrid, limits: PlannerLimits) -> OccupancyGrid:
    return grid.inflate(limits.robot_radius_m + limits.safety_margin_m)


def remaining_trajectory_is_blocked(
    inflated: OccupancyGrid,
    trajectory: tuple[TrajectoryPoint, ...] | list[TrajectoryPoint],
    from_index: int = 0,
) -> bool:
    """Return True when any trajectory point at/after from_index is blocked."""
    points = list(trajectory)
    if not points:
        return True
    start = max(0, min(int(from_index), len(points) - 1))
    for point in points[start:]:
        if not inflated.is_passable_world(point.pose.x, point.pose.y):
            return True
    return False


def nearest_trajectory_index(
    trajectory: tuple[TrajectoryPoint, ...] | list[TrajectoryPoint],
    pose: Pose2D,
    start_index: int = 0,
    search_window: int = 64,
) -> int:
    """Forward-only nearest index, matching the tracker search policy."""
    points = list(trajectory)
    if not points:
        return 0
    start = max(0, min(int(start_index), len(points) - 1))
    end = min(len(points), start + max(1, int(search_window)))
    best_index = start
    best_distance = float("inf")
    for index in range(start, end):
        candidate = distance(pose, points[index].pose)
        if candidate < best_distance:
            best_index = index
            best_distance = candidate
    return best_index


def plan_side_candidate(
    grid: OccupancyGrid,
    start: Pose2D,
    goal: Pose2D,
    limits: PlannerLimits,
    profile: OperationProfile,
    side_preference: int,
) -> DetourCandidate:
    """Plan A* towards goal with a left/right expansion tie-break and smooth."""
    preference_side = SIDE_LEFT if side_preference > 0 else SIDE_RIGHT
    planned = plan_grid_path(
        grid, start, goal, limits, side_preference=side_preference,
    )
    if not planned.ok:
        return DetourCandidate(
            side=preference_side,
            planned=planned,
            failure_reason=planned.failure_reason,
        )
    inflated = inflate_for_planning(grid, limits)
    smoothed = smooth_path(
        planned.points, inflated, profile.template_limits, "DIRECT_PATH",
    )
    if not smoothed.ok:
        return DetourCandidate(
            side=path_side(planned.points, start, goal),
            planned=planned,
            cost_m=planned.cost,
            clearance_m=planned.clearance_min_m,
            failure_reason=smoothed.failure_reason,
        )
    return DetourCandidate(
        side=path_side(planned.points, start, goal),
        trajectory=smoothed.trajectory,
        planned=planned,
        cost_m=planned.cost,
        clearance_m=planned.clearance_min_m,
    )


def _bounded_cost(candidate: DetourCandidate) -> float:
    return candidate.cost_m if math.isfinite(candidate.cost_m) else float("inf")


def select_detour(
    grid: OccupancyGrid,
    start: Pose2D,
    goal: Pose2D,
    limits: PlannerLimits,
    profile: OperationProfile,
    previous_side: str = SIDE_NONE,
    previous_cost_m: float = float("inf"),
    min_clearance_m: float = DEFAULT_MIN_CLEARANCE_M,
    tie_cost_tolerance_m: float = TIE_COST_TOLERANCE_M,
    side_switch_margin_m: float = SIDE_SWITCH_COST_MARGIN_M,
) -> DetourPlan:
    """Plan both side-preferred candidates and apply the selection rules.

    Rules, in order:
    1. Only candidates that pass A*, smoothing and validation are eligible.
    2. A candidate whose minimum clearance is below min_clearance_m loses to
       one that satisfies it (a too-narrow channel is a last resort).
    3. Total costs within tie_cost_tolerance_m of each other are a tie and
       the robot-left candidate wins (odom +Y for initial heading 0).
    4. Otherwise the smaller total cost wins.
    5. If the previous side is still available and the alternative is not
       clearly better (side_switch_margin_m), the previous side is kept.
    """
    left = plan_side_candidate(grid, start, goal, limits, profile, 1)
    right = plan_side_candidate(grid, start, goal, limits, profile, -1)
    candidates = (left, right)
    eligible = [candidate for candidate in candidates if candidate.ok]
    if not eligible:
        detail = ";".join(
            f"{candidate.side}:{candidate.failure_reason}"
            for candidate in candidates
        )
        return DetourPlan(
            ok=False,
            failure_reason=REASON_NO_SAFE_DETOUR,
            detail=detail,
            candidates=candidates,
        )

    def has_clearance(candidate: DetourCandidate) -> bool:
        return candidate.clearance_m + 1e-9 >= min_clearance_m

    if len(eligible) == 1:
        selected = eligible[0]
    else:
        left_ok = has_clearance(left)
        right_ok = has_clearance(right)
        if left_ok != right_ok:
            selected = left if left_ok else right
        elif abs(_bounded_cost(left) - _bounded_cost(right)) <= tie_cost_tolerance_m:
            selected = _tie_break(left, right)
        elif _bounded_cost(left) < _bounded_cost(right):
            selected = left
        else:
            selected = right

    if previous_side in SIDES and selected.side != previous_side:
        previous = next(
            (candidate for candidate in eligible if candidate.side == previous_side),
            None,
        )
        if previous is not None and abs(
            _bounded_cost(selected) - _bounded_cost(previous)
        ) < side_switch_margin_m:
            selected = previous

    return DetourPlan(
        ok=True,
        side=selected.side,
        trajectory=selected.trajectory,
        planned=selected.planned,
        cost_m=selected.cost_m,
        clearance_m=selected.clearance_m,
        candidates=candidates,
    )


def _tie_break(left: DetourCandidate, right: DetourCandidate) -> DetourCandidate:
    """Tie selection: direct path first, then the geometrically left path."""
    for candidate in (left, right):
        if candidate.side == SIDE_NONE:
            return candidate
    for candidate in (left, right):
        if candidate.side == SIDE_LEFT:
            return candidate
    if _bounded_cost(left) <= _bounded_cost(right):
        return left
    return right


def wait_navigation_plan() -> NavigationPlan:
    return NavigationPlan(
        status="WAIT_FOR_CLEARANCE",
        execution_mode="WAIT_FOR_CLEARANCE",
        failure_reason=REASON_NO_SAFE_DETOUR,
        safety_constraints=("NO_SAFE_DETOUR", "LOCAL_REPLAN"),
    )


class LocalReplanner:
    """Stateful local replanner shared by the ROS node and offline tests."""

    def __init__(
        self,
        config: NavigationConfig,
        operation_mode: str = "SWEEPING",
        limits: PlannerLimits | None = None,
        settings: ReplanSettings | None = None,
    ):
        if operation_mode not in config.profiles:
            raise ValueError(f"unknown operation mode: {operation_mode}")
        self.config = config
        self.operation_mode = operation_mode
        self.limits = limits or PlannerLimits()
        self.settings = settings or ReplanSettings()
        self.settings.validate()
        self.goal_pose: Pose2D | None = None
        self.trajectory: tuple[TrajectoryPoint, ...] = ()
        self.active_side = SIDE_NONE
        self.active_cost_m = float("inf")
        self.last_replan_at: float | None = None
        self.waiting = False
        self.consecutive_failures = 0
        self.last_outcome = ReplanOutcome()

    @property
    def profile(self) -> OperationProfile:
        return self.config.profiles[self.operation_mode]

    def activate(
        self,
        goal_pose: Pose2D,
        trajectory: tuple[TrajectoryPoint, ...] | list[TrajectoryPoint] = (),
        now_s: float | None = None,
        side: str = SIDE_NONE,
        cost_m: float = float("inf"),
    ) -> None:
        self.goal_pose = goal_pose
        self.trajectory = tuple(trajectory)
        self.active_side = side
        self.active_cost_m = cost_m
        self.waiting = False
        self.consecutive_failures = 0
        self.consecutive_failures = 0
        self.last_replan_at = now_s
        self.last_outcome = ReplanOutcome()

    def deactivate(self) -> None:
        self.goal_pose = None
        self.trajectory = ()
        self.active_side = SIDE_NONE
        self.active_cost_m = float("inf")
        self.last_replan_at = None
        self.waiting = False
        self.consecutive_failures = 0
        self.last_outcome = ReplanOutcome()

    def cooldown_ready(self, now_s: float) -> bool:
        if self.last_replan_at is None:
            return True
        return (now_s - self.last_replan_at) >= self.settings.cooldown_s

    def remaining_path_blocked(
        self,
        grid: OccupancyGrid,
        from_index: int = 0,
    ) -> bool:
        if not self.trajectory:
            return True
        inflated = inflate_for_planning(grid, self.limits)
        return remaining_trajectory_is_blocked(inflated, self.trajectory, from_index)

    def replan_if_needed(
        self,
        pose: Pose2D,
        grid: OccupancyGrid,
        now_s: float,
        from_index: int = 0,
        force: bool = False,
    ) -> ReplanOutcome:
        """Attempt a local replan; returns NONE when the current path is fine."""
        if not self.settings.enabled or self.goal_pose is None:
            return ReplanOutcome()
        if not self.cooldown_ready(now_s):
            return ReplanOutcome()
        if (
            not force
            and not self.waiting
            and not self.remaining_path_blocked(grid, from_index)
        ):
            self.consecutive_failures = 0
            return ReplanOutcome()

        self.last_replan_at = now_s
        was_waiting = self.waiting
        detour = select_detour(
            grid,
            pose,
            self.goal_pose,
            self.limits,
            self.profile,
            previous_side=self.active_side,
            previous_cost_m=self.active_cost_m,
            min_clearance_m=self.settings.min_clearance_m,
            tie_cost_tolerance_m=self.settings.tie_cost_tolerance_m,
            side_switch_margin_m=self.settings.side_switch_margin_m,
        )
        if not detour.ok:
            self.consecutive_failures += 1
            if (
                not was_waiting
                and self.consecutive_failures < self.settings.failure_confirmations
            ):
                return ReplanOutcome(detail=detour.detail, candidates=detour.candidates)
            self.waiting = True
            self.trajectory = ()
            outcome = ReplanOutcome(
                status=STATUS_WAIT,
                plan=wait_navigation_plan(),
                reason=REASON_NO_SAFE_DETOUR,
                detail=detour.detail,
                candidates=detour.candidates,
            )
            self.last_outcome = outcome
            return outcome

        self.consecutive_failures = 0
        constraints = ["LOCAL_REPLAN"]
        reason = detour_reason(detour.side)
        if detour.side in SIDES:
            constraints.insert(0, f"AVOID_{detour.side}")
        if was_waiting:
            constraints.append("CLEARANCE_RECOVERED")
        plan = NavigationPlan(
            status="OK",
            execution_mode="DIRECT_PATH",
            trajectory=detour.trajectory,
            planner_path=detour.planned,
            safety_constraints=tuple(constraints),
        )
        self.trajectory = detour.trajectory
        self.active_side = detour.side
        self.active_cost_m = detour.cost_m
        self.waiting = False
        self.consecutive_failures = 0
        outcome = ReplanOutcome(
            status=STATUS_REPLANNED,
            plan=plan,
            side=detour.side,
            reason=reason,
            cost_m=detour.cost_m,
            trajectory=detour.trajectory,
            candidates=detour.candidates,
        )
        self.last_outcome = outcome
        return outcome

    def adopt_trajectory(
        self,
        trajectory: tuple[TrajectoryPoint, ...] | list[TrajectoryPoint],
        side: str = SIDE_NONE,
        cost_m: float = float("inf"),
    ) -> None:
        self.trajectory = tuple(trajectory)
        self.active_side = side
        self.active_cost_m = cost_m
        self.waiting = False


def remaining_path_clear(
    grid: OccupancyGrid,
    trajectory: tuple[TrajectoryPoint, ...] | list[TrajectoryPoint],
    limits: PlannerLimits,
    from_index: int = 0,
) -> bool:
    inflated = inflate_for_planning(grid, limits)
    return not remaining_trajectory_is_blocked(inflated, trajectory, from_index)
