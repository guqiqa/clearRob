"""Direct navigation MVP built on grid planning and motion templates."""

from __future__ import annotations

from dataclasses import dataclass
import math

from .geometry import Pose2D, TrajectoryPoint, distance, wrap_angle
from .grid_planner import PlannedPath, PlannerLimits, plan as plan_grid_path
from .maneuver_manager import ManeuverManager, ManeuverPlanningError, ManeuverRequest
from .obstacle_model import OccupancyGrid
from .path_smoother import SmoothedTrajectory, smooth_path
from .profiles import NavigationConfig


@dataclass(frozen=True)
class DirectNavigationRequest:
    start_pose: Pose2D
    goal_pose: Pose2D
    occupancy_grid: OccupancyGrid
    operation_mode: str = "SWEEPING"
    localization_quality: str = "GOOD"
    allow_reverse: bool = True
    allow_maneuver_templates: bool = True
    dynamic_obstacle_state: str = "CLEAR"
    planner_limits: PlannerLimits = PlannerLimits()


@dataclass(frozen=True)
class NavigationPlan:
    status: str
    execution_mode: str
    trajectory: tuple[TrajectoryPoint, ...] = ()
    selected_template: str = ""
    planner_path: PlannedPath | None = None
    failure_reason: str = ""
    safety_constraints: tuple[str, ...] = ()

    @property
    def ok(self) -> bool:
        return self.status == "OK"


class DirectNavigator:
    """Plan a safe local trajectory without ROS or chassis dependencies."""

    def __init__(self, config: NavigationConfig):
        self.config = config
        self.maneuver_manager = ManeuverManager(config)

    def navigate(self, request: DirectNavigationRequest) -> NavigationPlan:
        if request.dynamic_obstacle_state.upper() in {"BLOCKED", "DANGER", "STOP"}:
            return NavigationPlan(
                status="WAIT",
                execution_mode="WAIT_FOR_CLEARANCE",
                failure_reason="DYNAMIC_OBSTACLE",
                safety_constraints=("dynamic_obstacle_stop",),
            )

        try:
            profile = self.config.profiles[request.operation_mode]
        except KeyError:
            return NavigationPlan("FAILED", "ABORT", failure_reason="UNKNOWN_OPERATION_MODE")

        if self._near_goal(request, profile):
            return self._short_goal_plan(request)

        planned = plan_grid_path(
            request.occupancy_grid,
            request.start_pose,
            request.goal_pose,
            request.planner_limits,
        )
        if planned.ok:
            inflated = request.occupancy_grid.inflate(
                request.planner_limits.robot_radius_m
                + request.planner_limits.safety_margin_m
            )
            smoothed = smooth_path(
                planned.points,
                inflated,
                profile.template_limits,
                "DIRECT_PATH",
            )
            if smoothed.ok:
                return NavigationPlan(
                    status="OK",
                    execution_mode="DIRECT_PATH",
                    trajectory=smoothed.trajectory,
                    planner_path=planned,
                )
            template_plan = self._fallback_template(request, smoothed.failure_reason)
            if template_plan is not None:
                return template_plan
            return NavigationPlan(
                status="FAILED",
                execution_mode="ABORT",
                planner_path=planned,
                failure_reason=f"SMOOTHING_FAILED:{smoothed.failure_reason}",
            )

        template_plan = self._fallback_template(request, planned.failure_reason)
        if template_plan is not None:
            return template_plan
        return NavigationPlan(
            status="FAILED",
            execution_mode="ABORT",
            planner_path=planned,
            failure_reason=planned.failure_reason,
        )

    def _near_goal(self, request: DirectNavigationRequest, profile) -> bool:
        return (
            distance(request.start_pose, request.goal_pose)
            <= profile.tracker_limits.position_tolerance
            and abs(wrap_angle(request.goal_pose.yaw - request.start_pose.yaw))
            <= profile.tracker_limits.heading_tolerance
        )

    def _short_goal_plan(self, request: DirectNavigationRequest) -> NavigationPlan:
        try:
            plan = self.maneuver_manager.plan(ManeuverRequest(
                intent="RUN_DISTANCE",
                template_id="STRAIGHT_RUN",
                start_pose=request.start_pose,
                distance_m=0.0,
                operation_mode=request.operation_mode,
            ))
        except ManeuverPlanningError as exc:
            return NavigationPlan("FAILED", "ABORT", failure_reason=str(exc))
        return NavigationPlan(
            status="OK",
            execution_mode="DIRECT_PATH",
            trajectory=plan.trajectory,
            selected_template=plan.template_id,
        )

    def _fallback_template(
        self,
        request: DirectNavigationRequest,
        reason: str,
    ) -> NavigationPlan | None:
        if not request.allow_maneuver_templates:
            return None

        yaw_error = abs(wrap_angle(request.goal_pose.yaw - request.start_pose.yaw))
        if yaw_error < math.radians(120.0):
            return None

        intent = "SPACE_LIMITED_TURN" if request.allow_reverse else "TURN_AROUND"
        try:
            plan = self.maneuver_manager.plan(ManeuverRequest(
                intent=intent,
                template_id="AUTO",
                start_pose=request.start_pose,
                target_pose=request.goal_pose,
                operation_mode=request.operation_mode,
            ))
        except ManeuverPlanningError as exc:
            return NavigationPlan(
                status="FAILED",
                execution_mode="ABORT",
                failure_reason=f"TEMPLATE_FAILED:{exc}",
            )
        return NavigationPlan(
            status="OK",
            execution_mode=plan.template_id,
            trajectory=plan.trajectory,
            selected_template=plan.template_id,
            failure_reason=f"GRID_FALLBACK:{reason}",
        )
