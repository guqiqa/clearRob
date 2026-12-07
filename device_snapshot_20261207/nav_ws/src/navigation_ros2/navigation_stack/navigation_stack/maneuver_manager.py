"""Task-intent to validated motion-template planning.

This module is deliberately ROS-free.  It is the stable seam between a task
planner and the geometric templates, so a future ROS2 Action server can call
the same code used by offline simulation.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
import math
from pathlib import Path

from .geometry import Pose2D, TrajectoryPoint
from .profiles import NavigationConfig, OperationProfile, TemplateOverride
from .templates import (
    MotionTemplateError,
    TemplateLimits,
    generate_n_shift,
    generate_straight,
    generate_three_point_turn,
    generate_u_turn,
)
from .tracker import TrackerLimits
from .validator import ValidationIssue, validate_template


class ManeuverPlanningError(ValueError):
    """Raised when an intent cannot be converted into a safe template plan."""


@dataclass(frozen=True)
class ManeuverRequest:
    """Hardware-independent request for one bounded motion maneuver."""

    intent: str
    start_pose: Pose2D
    template_id: str = "AUTO"
    target_pose: Pose2D | None = None
    distance_m: float | None = None
    lateral_offset_m: float | None = None
    forward_length_m: float | None = None
    radius_m: float | None = None
    operation_mode: str = "SWEEPING"
    direction: int = 1


@dataclass(frozen=True)
class ManeuverPlan:
    """Validated trajectory and the exact limits used to generate it."""

    intent: str
    template_id: str
    operation_mode: str
    trajectory: tuple[TrajectoryPoint, ...]
    template_limits: TemplateLimits
    tracker_limits: TrackerLimits
    validation_issues: tuple[ValidationIssue, ...] = ()

    @property
    def duration_s(self) -> float:
        return self.trajectory[-1].time_from_start

    @property
    def final_pose(self) -> Pose2D:
        return self.trajectory[-1].pose


class ManeuverManager:
    """Select, parameterize and validate all supported motion templates."""

    _INTENT_TO_TEMPLATE = {
        "RUN_DISTANCE": "STRAIGHT_RUN",
        "TURN_AROUND": "U_TURN",
        "THREE_POINT_TURN": "THREE_POINT_TURN",
        "SPACE_LIMITED_TURN": "THREE_POINT_TURN",
        "SHIFT_TO_NEXT_ROW": "N_SHIFT",
    }
    _SUPPORTED_TEMPLATES = {
        "STRAIGHT_RUN",
        "U_TURN",
        "THREE_POINT_TURN",
        "N_SHIFT",
    }

    def __init__(self, config: NavigationConfig):
        self.config = config

    @classmethod
    def from_config_path(cls, path: str | Path) -> "ManeuverManager":
        from .profiles import load_config

        return cls(load_config(path))

    def plan(self, request: ManeuverRequest) -> ManeuverPlan:
        profile = self._profile(request.operation_mode)
        template_id = self._select_template(request)
        template_limits, tracker_limits, override = self._effective_limits(
            profile,
            template_id,
        )

        try:
            trajectory = self._generate(
                request,
                template_id,
                template_limits,
                override,
            )
        except (MotionTemplateError, ValueError) as exc:
            raise ManeuverPlanningError(str(exc)) from exc

        issues = tuple(validate_template(trajectory, template_limits))
        if issues:
            summary = "; ".join(issue.code for issue in issues[:3])
            raise ManeuverPlanningError(
                f"{template_id} failed shared trajectory validation: {summary}"
            )

        return ManeuverPlan(
            intent=request.intent,
            template_id=template_id,
            operation_mode=request.operation_mode,
            trajectory=tuple(trajectory),
            template_limits=template_limits,
            tracker_limits=tracker_limits,
            validation_issues=issues,
        )

    def _profile(self, operation_mode: str) -> OperationProfile:
        try:
            return self.config.profiles[operation_mode]
        except KeyError as exc:
            available = ", ".join(sorted(self.config.profiles))
            raise ManeuverPlanningError(
                f"unknown operation_mode {operation_mode!r}; available: {available}"
            ) from exc

    def _select_template(self, request: ManeuverRequest) -> str:
        requested = request.template_id.upper()
        if requested != "AUTO":
            if requested not in self._SUPPORTED_TEMPLATES:
                raise ManeuverPlanningError(
                    f"unsupported template_id {request.template_id!r}"
                )
            return requested

        intent = request.intent.upper()
        if intent == "CHANGE_TO_NEXT_ROW":
            # A lateral offset explicitly requests the smooth N-shift.  If
            # there is no row geometry, use the more general U-turn action.
            return "N_SHIFT" if request.lateral_offset_m is not None else "U_TURN"
        try:
            return self._INTENT_TO_TEMPLATE[intent]
        except KeyError as exc:
            raise ManeuverPlanningError(
                f"cannot infer a template for intent {request.intent!r}"
            ) from exc

    def _effective_limits(
        self,
        profile: OperationProfile,
        template_id: str,
    ) -> tuple[TemplateLimits, TrackerLimits, TemplateOverride]:
        override = profile.template_overrides.get(template_id, TemplateOverride())
        template_limits = replace(
            profile.template_limits,
            max_speed=profile.template_limits.max_speed * override.speed_scale,
        )
        tracker_limits = replace(
            profile.tracker_limits,
            max_speed=profile.tracker_limits.max_speed * override.speed_scale,
            lookahead_points=(
                override.lookahead_points
                if override.lookahead_points is not None
                else profile.tracker_limits.lookahead_points
            ),
        )
        template_limits.validate()
        tracker_limits.validate()
        return template_limits, tracker_limits, override

    @staticmethod
    def _generate(
        request: ManeuverRequest,
        template_id: str,
        limits: TemplateLimits,
        override: TemplateOverride,
    ) -> list[TrajectoryPoint]:
        if request.direction not in (-1, 1):
            raise ManeuverPlanningError("direction must be -1 or 1")

        if template_id == "STRAIGHT_RUN":
            distance_m = request.distance_m
            if distance_m is None and request.target_pose is not None:
                dx = request.target_pose.x - request.start_pose.x
                dy = request.target_pose.y - request.start_pose.y
                distance_m = math.hypot(dx, dy)
            if distance_m is None:
                raise ManeuverPlanningError(
                    "STRAIGHT_RUN requires distance_m or target_pose"
                )
            return generate_straight(request.start_pose, distance_m, limits)

        if template_id == "U_TURN":
            radius_m = request.radius_m
            if radius_m is None:
                radius_m = limits.min_turn_radius
            radius_m *= override.radius_scale
            return generate_u_turn(
                request.start_pose,
                radius_m,
                limits,
                direction=request.direction,
            )

        if template_id == "THREE_POINT_TURN":
            radius_m = request.radius_m
            if radius_m is None:
                radius_m = limits.min_turn_radius
            radius_m *= override.radius_scale
            return generate_three_point_turn(
                request.start_pose,
                radius_m,
                limits,
                direction=request.direction,
            )

        lateral_offset_m = request.lateral_offset_m
        if lateral_offset_m is None:
            raise ManeuverPlanningError("N_SHIFT requires lateral_offset_m")
        forward_length_m = request.forward_length_m
        if forward_length_m is None:
            forward_length_m = 2.0
        return generate_n_shift(
            request.start_pose,
            lateral_offset_m,
            forward_length_m,
            limits,
            direction=request.direction,
        )
