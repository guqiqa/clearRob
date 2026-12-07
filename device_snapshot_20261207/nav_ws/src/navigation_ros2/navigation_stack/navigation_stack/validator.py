"""Trajectory validation independent of ROS and chassis hardware."""

from __future__ import annotations

from dataclasses import dataclass
import math

from .geometry import TrajectoryPoint
from .templates import TemplateLimits


@dataclass(frozen=True)
class ValidationIssue:
    code: str
    message: str
    index: int


def validate_template(
    trajectory: list[TrajectoryPoint],
    limits: TemplateLimits,
) -> list[ValidationIssue]:
    """Validate any generated template through one shared entry point."""
    limits.validate()
    return validate_trajectory(
        trajectory,
        min_turn_radius=limits.min_turn_radius,
        max_speed=limits.max_speed,
        max_angular_velocity=limits.max_angular_velocity,
        max_angular_acceleration=limits.max_angular_acceleration,
    )


def validate_trajectory(
    trajectory: list[TrajectoryPoint],
    min_turn_radius: float,
    max_speed: float,
    max_angular_velocity: float,
    reject_zero_turn: bool = True,
    max_angular_acceleration: float | None = None,
) -> list[ValidationIssue]:
    issues: list[ValidationIssue] = []
    if not trajectory:
        return [ValidationIssue("EMPTY", "trajectory is empty", 0)]
    if min_turn_radius <= 0.0:
        return [ValidationIssue("BAD_LIMIT", "min_turn_radius must be positive", 0)]

    previous_time = -1.0
    previous_angular_velocity = None
    for index, point in enumerate(trajectory):
        dt = point.time_from_start - previous_time
        if point.time_from_start < previous_time:
            issues.append(ValidationIssue("TIME_ORDER", "timestamps are not monotonic", index))

        if abs(point.linear_velocity) > max_speed + 1e-9:
            issues.append(ValidationIssue("SPEED_LIMIT", "linear speed exceeds limit", index))
        if abs(point.angular_velocity) > max_angular_velocity + 1e-9:
            issues.append(ValidationIssue("ANGULAR_LIMIT", "angular speed exceeds limit", index))

        if previous_angular_velocity is not None:
            if max_angular_acceleration is not None and dt > 1e-9:
                angular_acceleration = abs(
                    point.angular_velocity - previous_angular_velocity
                ) / dt
                if angular_acceleration > max_angular_acceleration + 1e-9:
                    issues.append(ValidationIssue(
                        "ANGULAR_ACCELERATION",
                        "angular acceleration exceeds limit",
                        index,
                    ))
        previous_time = point.time_from_start
        previous_angular_velocity = point.angular_velocity

        if abs(point.angular_velocity) > 1e-9:
            radius = abs(point.linear_velocity / point.angular_velocity)
            if radius + 1e-9 < min_turn_radius:
                issues.append(ValidationIssue("TURN_RADIUS", "turn radius is too small", index))
            if reject_zero_turn and abs(point.linear_velocity) < 1e-9:
                issues.append(ValidationIssue("ZERO_TURN", "zero-radius rotation is forbidden", index))

    return issues
