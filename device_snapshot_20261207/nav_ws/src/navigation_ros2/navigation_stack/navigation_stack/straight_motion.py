"""Straight / arc trajectories for direct (grid-free) mission segments.

These builders are used by navigation_node for the explicit straight, arc and
reverse goal topics. Every trajectory ends with a short braking ramp so the
tracker never needs a pure in-place rotation to reach the final heading.
"""

from __future__ import annotations

import math

from .geometry import Pose2D, TrajectoryPoint
from .templates import TemplateLimits

MAX_BRAKE_DISTANCE_M = 0.15
BRAKE_FRACTION = 0.15
END_SPEED_MIN_MPS = 0.02


def _brake_distance(total_length_m: float) -> float:
    """Brake distance scales with segment length (short legs must not crawl)."""
    return max(0.05, min(MAX_BRAKE_DISTANCE_M, BRAKE_FRACTION * total_length_m))


def _ramp_velocity(remaining_m: float, speed: float, brake_m: float) -> float:
    """Scale the commanded speed down over the last brake_m metres."""
    if remaining_m <= 0.0:
        return 0.0
    if brake_m <= 0.0 or remaining_m >= brake_m:
        return speed
    ratio = remaining_m / brake_m
    return max(END_SPEED_MIN_MPS, speed * ratio)


def build_straight_to_point(
    start: Pose2D,
    target_x: float,
    target_y: float,
    limits: TemplateLimits,
    speed_scale: float = 1.0,
) -> tuple[TrajectoryPoint, ...]:
    """Straight trajectory from the current pose to a point, ending with a ramp."""
    dx = target_x - start.x
    dy = target_y - start.y
    length = math.hypot(dx, dy)
    if length < 0.05:
        raise ValueError("straight goal too close")
    bearing = math.atan2(dy, dx)
    speed = max(0.01, min(limits.max_speed * speed_scale, limits.max_speed))
    brake = _brake_distance(length)
    count = max(4, int(math.ceil(length / 0.05)))
    points: list[TrajectoryPoint] = []
    for index in range(count + 1):
        ratio = index / float(count)
        distance = length * ratio
        pose = Pose2D(start.x + distance * math.cos(bearing),
                      start.y + distance * math.sin(bearing), bearing)
        remaining = length - distance
        if index == count:
            velocity = 0.0
            phase = "STRAIGHT_END"
        else:
            velocity = _ramp_velocity(remaining, speed, brake)
            phase = "STRAIGHT_RUN"
        points.append(TrajectoryPoint(
            pose=pose,
            linear_velocity=velocity,
            angular_velocity=0.0,
            time_from_start=distance / speed,
            phase=phase,
        ))
    return tuple(points)


def build_arc_trajectory(
    start: Pose2D,
    target_x: float,
    target_y: float,
    target_yaw: float,
    limits: TemplateLimits,
    speed_scale: float = 1.0,
) -> tuple[TrajectoryPoint, ...]:
    """Constant-curvature arc to the target pose, with feed-forward angular rate."""
    from .geometry import wrap_angle

    delta = wrap_angle(target_yaw - start.yaw)
    chord = math.hypot(target_x - start.x, target_y - start.y)
    if abs(delta) < math.radians(2.0):
        raise ValueError("arc turn angle too small")
    if chord < 1e-6:
        raise ValueError("arc chord too short")
    radius = chord / (2.0 * math.sin(abs(delta) / 2.0))
    if radius > 10.0:
        raise ValueError("arc radius too large")
    speed = max(0.01, min(limits.max_speed * speed_scale, limits.max_speed))
    sign = 1.0 if delta >= 0.0 else -1.0
    signed_radius = sign * radius
    arc_length = abs(delta) * radius
    brake = _brake_distance(arc_length)
    count = max(8, int(math.ceil(arc_length / (speed * 0.05))))
    points: list[TrajectoryPoint] = []
    for index in range(count + 1):
        ratio = index / float(count)
        theta = start.yaw + delta * ratio
        x = start.x + signed_radius * (math.sin(theta) - math.sin(start.yaw))
        y = start.y - signed_radius * (math.cos(theta) - math.cos(start.yaw))
        remaining = arc_length * (1.0 - ratio)
        if index == count:
            velocity = 0.0
            angular = 0.0
            phase = "ARC_END"
        else:
            velocity = _ramp_velocity(remaining, speed, brake)
            angular = velocity / signed_radius
            phase = "ARC_TURN"
        points.append(TrajectoryPoint(
            pose=Pose2D(x, y, theta),
            linear_velocity=velocity,
            angular_velocity=angular,
            time_from_start=arc_length * ratio / speed,
            phase=phase,
        ))
    return tuple(points)


def build_straight_trajectory(
    start: Pose2D,
    distance_m: float,
    limits: TemplateLimits,
    reverse: bool = False,
    speed_scale: float = 1.0,
) -> tuple[TrajectoryPoint, ...]:
    """Straight body-frame trajectory of the requested distance (forward/reverse)."""
    if not math.isfinite(distance_m) or distance_m <= 0.0:
        raise ValueError("distance_m must be positive")
    speed = max(0.01, min(limits.max_speed * speed_scale, limits.max_speed))
    direction = -1.0 if reverse else 1.0
    phase_run = "REVERSE_RUN" if reverse else "FORWARD_RUN"
    phase_end = "REVERSE_END" if reverse else "FORWARD_END"
    brake = _brake_distance(distance_m)

    sample_step = min(0.05, max(distance_m / 400.0, 0.005))
    count = max(4, int(math.ceil(distance_m / sample_step)))
    cos_yaw = math.cos(start.yaw)
    sin_yaw = math.sin(start.yaw)

    points: list[TrajectoryPoint] = []
    for index in range(count + 1):
        ratio = index / float(count)
        distance = distance_m * ratio
        pose = Pose2D(start.x + direction * distance * cos_yaw,
                      start.y + direction * distance * sin_yaw, start.yaw)
        remaining = distance_m - distance
        if index == count:
            velocity = 0.0
            phase = phase_end
        else:
            velocity = _ramp_velocity(remaining, speed, brake)
            if reverse:
                velocity = -velocity
            phase = phase_run
        points.append(TrajectoryPoint(
            pose=pose,
            linear_velocity=velocity,
            angular_velocity=0.0,
            time_from_start=distance / speed,
            phase=phase,
        ))
    return tuple(points)
