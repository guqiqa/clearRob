"""Deterministic motion template generators.

The functions in this module generate geometric trajectories only. They do
not publish commands and do not know about ROS, CAN, IMU, RTK or sensors.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from .geometry import Pose2D, TrajectoryPoint, wrap_angle


class MotionTemplateError(ValueError):
    """Raised when a template request cannot satisfy its constraints."""


@dataclass(frozen=True)
class TemplateLimits:
    min_turn_radius: float
    max_speed: float
    max_angular_velocity: float
    sample_period: float = 0.05
    max_angular_acceleration: float | None = None
    phase_transition_stop_s: float = 0.15
    phase_settle_s: float = 0.10

    def validate(self) -> None:
        if self.min_turn_radius <= 0.0:
            raise MotionTemplateError("min_turn_radius must be positive")
        if self.max_speed <= 0.0:
            raise MotionTemplateError("max_speed must be positive")
        if self.max_angular_velocity <= 0.0:
            raise MotionTemplateError("max_angular_velocity must be positive")
        if self.sample_period <= 0.0:
            raise MotionTemplateError("sample_period must be positive")
        if (
            self.max_angular_acceleration is not None
            and self.max_angular_acceleration <= 0.0
        ):
            raise MotionTemplateError("max_angular_acceleration must be positive")
        if self.phase_transition_stop_s < 0.0:
            raise MotionTemplateError("phase_transition_stop_s must not be negative")
        if self.phase_settle_s < 0.0:
            raise MotionTemplateError("phase_settle_s must not be negative")


def _sample_count(length: float, speed: float, period: float) -> int:
    return max(1, int(math.ceil(length / max(speed * period, 1e-6))))


def _speed_for_curvature(curvature: float, limits: TemplateLimits) -> float:
    """Choose the fastest safe speed for a local curvature."""
    if abs(curvature) < 1e-9:
        return limits.max_speed
    return min(
        limits.max_speed,
        limits.max_angular_velocity / abs(curvature),
    )


def generate_straight(
    start: Pose2D,
    distance_m: float,
    limits: TemplateLimits,
    phase: str = "STRAIGHT_RUN",
) -> list[TrajectoryPoint]:
    """Generate a constant-heading straight trajectory."""
    limits.validate()
    if distance_m < 0.0:
        raise MotionTemplateError("distance_m must not be negative")

    count = _sample_count(distance_m, limits.max_speed, limits.sample_period)
    points = []
    for index in range(count + 1):
        ratio = index / count
        points.append(
            TrajectoryPoint(
                pose=Pose2D(
                    start.x + distance_m * ratio * math.cos(start.yaw),
                    start.y + distance_m * ratio * math.sin(start.yaw),
                    start.yaw,
                ),
                linear_velocity=limits.max_speed,
                angular_velocity=0.0,
                time_from_start=distance_m * ratio / limits.max_speed,
                phase=phase,
            )
        )
    return points


def _arc(
    center_x: float,
    center_y: float,
    radius: float,
    start_angle: float,
    delta_angle: float,
    start_time: float,
    limits: TemplateLimits,
    phase: str,
) -> list[TrajectoryPoint]:
    arc_length = abs(radius * delta_angle)
    count = _sample_count(arc_length, limits.max_speed, limits.sample_period)
    curvature = (1.0 / radius) * (1.0 if delta_angle >= 0.0 else -1.0)
    speed = _speed_for_curvature(curvature, limits)
    angular_velocity = speed * curvature
    points = []
    for index in range(count + 1):
        ratio = index / count
        angle = start_angle + delta_angle * ratio
        points.append(
            TrajectoryPoint(
                pose=Pose2D(
                    center_x + radius * math.cos(angle),
                    center_y + radius * math.sin(angle),
                    wrap_angle(angle + (math.pi / 2.0 if delta_angle >= 0.0 else -math.pi / 2.0)),
                ),
                linear_velocity=speed,
                angular_velocity=angular_velocity,
                time_from_start=start_time + arc_length * ratio / speed,
                phase=phase,
            )
        )
    return points


def generate_u_turn(
    start: Pose2D,
    radius: float,
    limits: TemplateLimits,
    direction: int = 1,
) -> list[TrajectoryPoint]:
    """Generate a semicircular U-turn ending with the opposite heading.

    `direction=1` turns left and `direction=-1` turns right. The template
    begins at `start` and uses a constant-radius arc.
    """
    limits.validate()
    if radius < limits.min_turn_radius:
        raise MotionTemplateError("radius is below min_turn_radius")
    if direction not in (-1, 1):
        raise MotionTemplateError("direction must be -1 or 1")

    side = float(direction)
    center_x = start.x - side * radius * math.sin(start.yaw)
    center_y = start.y + side * radius * math.cos(start.yaw)
    start_angle = math.atan2(start.y - center_y, start.x - center_x)
    points = _arc(
        center_x,
        center_y,
        radius,
        start_angle,
        side * math.pi,
        0.0,
        limits,
        "U_TURN",
    )
    # Force exact endpoint pose to avoid accumulated trigonometric error.
    end = Pose2D(start.x, start.y + 2.0 * side * radius, wrap_angle(start.yaw + math.pi))
    points[-1] = TrajectoryPoint(
        pose=end,
        linear_velocity=points[-1].linear_velocity,
        angular_velocity=points[-1].angular_velocity,
        time_from_start=points[-1].time_from_start,
        phase="U_TURN",
    )
    return points


def _integrate_turn_segment(
    start: Pose2D,
    signed_speed: float,
    angular_velocity: float,
    duration: float,
    limits: TemplateLimits,
    phase: str,
) -> list[TrajectoryPoint]:
    """Sample a constant body-velocity arc, including reverse motion."""
    count = max(
        1,
        int(math.ceil(abs(signed_speed) * duration / (
            max(limits.max_speed, 1e-6) * limits.sample_period
        ))),
    )
    points: list[TrajectoryPoint] = []
    for index in range(count + 1):
        elapsed = duration * index / count
        if abs(angular_velocity) < 1e-9:
            pose = Pose2D(
                start.x + signed_speed * elapsed * math.cos(start.yaw),
                start.y + signed_speed * elapsed * math.sin(start.yaw),
                start.yaw,
            )
        else:
            yaw = wrap_angle(start.yaw + angular_velocity * elapsed)
            ratio = signed_speed / angular_velocity
            pose = Pose2D(
                start.x + ratio * (
                    math.sin(yaw) - math.sin(start.yaw)
                ),
                start.y + ratio * (
                    -math.cos(yaw) + math.cos(start.yaw)
                ),
                yaw,
            )
        points.append(TrajectoryPoint(
            pose=pose,
            linear_velocity=signed_speed,
            angular_velocity=angular_velocity,
            time_from_start=elapsed,
            phase=phase,
        ))
    return points


def _append_stationary_phase(
    points: list[TrajectoryPoint],
    pose: Pose2D,
    start_time: float,
    duration: float,
    phase: str,
) -> None:
    """Append a zero-velocity hold phase."""
    if duration <= 0.0:
        return
    points.append(TrajectoryPoint(
        pose=pose,
        linear_velocity=0.0,
        angular_velocity=0.0,
        time_from_start=start_time + duration,
        phase=phase,
    ))


def generate_three_point_turn(
    start: Pose2D,
    radius: float,
    limits: TemplateLimits,
    direction: int = 1,
    turn_angle: float = math.pi / 3.0,
) -> list[TrajectoryPoint]:
    """Generate a forward-reverse-forward three-point turn.

    Each segment changes the body heading by ``turn_angle`` in the same
    direction. The middle segment drives backward, creating the clearance
    correction characteristic of a three-point turn. The default three
    segments total pi radians and therefore finish with the opposite heading.
    It never emits a zero-linear-speed rotation command.
    """
    limits.validate()
    if radius < limits.min_turn_radius:
        raise MotionTemplateError("radius is below min_turn_radius")
    if direction not in (-1, 1):
        raise MotionTemplateError("direction must be -1 or 1")
    if not 0.0 < turn_angle < math.pi:
        raise MotionTemplateError("turn_angle must be in (0, pi)")

    speed = _speed_for_curvature(1.0 / radius, limits)
    angular_velocity = float(direction) * speed / radius
    duration = turn_angle * radius / speed
    segment_specs = (
        (speed, "THREE_POINT_FORWARD_1"),
        (-speed, "THREE_POINT_REVERSE"),
        (speed, "THREE_POINT_FORWARD_2"),
    )
    brake_duration = limits.phase_transition_stop_s
    if limits.max_angular_acceleration is not None:
        brake_duration = max(
            brake_duration,
            abs(angular_velocity) / limits.max_angular_acceleration,
        )
    ramp_duration = brake_duration

    points: list[TrajectoryPoint] = []
    current = start
    elapsed = 0.0
    for segment_index, (signed_speed, phase) in enumerate(segment_specs):
        if segment_index:
            # Leave a finite time gap after the stationary point so angular
            # velocity can rise from zero without an acceleration spike.
            elapsed += ramp_duration
        segment = _integrate_turn_segment(
            current,
            signed_speed,
            angular_velocity,
            duration,
            limits,
            phase,
        )
        for point_index, point in enumerate(segment):
            points.append(TrajectoryPoint(
                pose=point.pose,
                linear_velocity=point.linear_velocity,
                angular_velocity=point.angular_velocity,
                time_from_start=elapsed + point.time_from_start,
                phase=point.phase,
            ))
        current = segment[-1].pose
        elapsed += duration
        if segment_index == 0:
            _append_stationary_phase(
                points,
                current,
                elapsed,
                brake_duration,
                "THREE_POINT_BRAKE_TO_REVERSE",
            )
            elapsed += brake_duration
            _append_stationary_phase(
                points,
                current,
                elapsed,
                limits.phase_settle_s,
                "THREE_POINT_SETTLE_REVERSE",
            )
            elapsed += limits.phase_settle_s
        elif segment_index == 1:
            _append_stationary_phase(
                points,
                current,
                elapsed,
                brake_duration,
                "THREE_POINT_BRAKE_TO_FORWARD",
            )
            elapsed += brake_duration

    final = points[-1]
    points[-1] = TrajectoryPoint(
        pose=Pose2D(
            final.pose.x,
            final.pose.y,
            wrap_angle(start.yaw + direction * math.pi),
        ),
        linear_velocity=final.linear_velocity,
        angular_velocity=final.angular_velocity,
        time_from_start=final.time_from_start,
        phase="THREE_POINT_FORWARD_2",
    )
    return points


def generate_n_shift(
    start: Pose2D,
    lateral_offset: float,
    forward_length: float,
    limits: TemplateLimits,
    direction: int = 1,
) -> list[TrajectoryPoint]:
    """Generate a smooth N-shaped lateral shift.

    The path is a cubic Bezier curve with forward-facing tangents at both
    ends. The control-handle length is selected automatically so the sampled
    curvature stays above the chassis minimum turn radius. This is a smooth
    geometric template, not a direct chassis command.
    """
    limits.validate()
    if lateral_offset <= 0.0:
        raise MotionTemplateError("lateral_offset must be positive")
    if forward_length <= 0.0:
        raise MotionTemplateError("forward_length must be positive")
    if direction not in (-1, 1):
        raise MotionTemplateError("direction must be -1 or 1")

    local_end_y = direction * lateral_offset

    def derivatives(t: float, handle: float) -> tuple[float, float, float, float]:
        """Return cubic Bezier first and second derivatives in local frame."""
        u = 1.0 - t
        p0 = (0.0, 0.0)
        p1 = (handle, 0.0)
        p2 = (forward_length - handle, local_end_y)
        p3 = (forward_length, local_end_y)
        dx = (
            3.0 * u * u * (p1[0] - p0[0])
            + 6.0 * u * t * (p2[0] - p1[0])
            + 3.0 * t * t * (p3[0] - p2[0])
        )
        dy = (
            3.0 * u * u * (p1[1] - p0[1])
            + 6.0 * u * t * (p2[1] - p1[1])
            + 3.0 * t * t * (p3[1] - p2[1])
        )
        ddx = (
            6.0 * u * (p2[0] - 2.0 * p1[0] + p0[0])
            + 6.0 * t * (p3[0] - 2.0 * p2[0] + p1[0])
        )
        ddy = (
            6.0 * u * (p2[1] - 2.0 * p1[1] + p0[1])
            + 6.0 * t * (p3[1] - 2.0 * p2[1] + p1[1])
        )
        return dx, dy, ddx, ddy

    def max_curvature(handle: float) -> float:
        result = 0.0
        for sample in range(101):
            t = sample / 100.0
            dx, dy, ddx, ddy = derivatives(t, handle)
            speed_sq = dx * dx + dy * dy
            if speed_sq < 1e-12:
                return float("inf")
            curvature = abs(dx * ddy - dy * ddx) / (speed_sq ** 1.5)
            result = max(result, curvature)
        return result

    # Search a small, deterministic handle set. This keeps the real-machine
    # tuning surface small: users tune only the requested offset and length.
    candidates = [
        forward_length * ratio
        for ratio in (0.20, 0.25, 0.30, 0.35, 0.40, 0.45, 0.50, 0.60, 0.70, 0.80)
    ]
    selected_handle = None
    for handle in candidates:
        if max_curvature(handle) <= 1.0 / limits.min_turn_radius + 1e-9:
            selected_handle = handle
            break
    if selected_handle is None:
        raise MotionTemplateError(
            "N_SHIFT geometry cannot satisfy min_turn_radius; increase forward_length "
            "or reduce lateral_offset"
        )

    handle = selected_handle
    dense_count = max(
        40,
        _sample_count(
            math.hypot(forward_length, lateral_offset),
            limits.max_speed,
            limits.sample_period,
        ) * 3,
    )
    samples: list[tuple[float, float, float, float]] = []
    max_kappa = 0.0
    for index in range(dense_count + 1):
        t = index / dense_count
        u = 1.0 - t
        x = (
            3.0 * u * u * t * handle
            + 3.0 * u * t * t * (forward_length - handle)
            + t * t * t * forward_length
        )
        y = (
            3.0 * u * t * t * local_end_y
            + t * t * t * local_end_y
        )
        dx, dy, ddx, ddy = derivatives(t, handle)
        speed_sq = dx * dx + dy * dy
        curvature = 0.0 if speed_sq < 1e-12 else (dx * ddy - dy * ddx) / (speed_sq ** 1.5)
        max_kappa = max(max_kappa, abs(curvature))
        samples.append((x, y, math.atan2(dy, dx), curvature))

    speed = min(limits.max_speed, limits.max_angular_velocity / max(max_kappa, 1e-9))
    points: list[TrajectoryPoint] = []
    elapsed = 0.0
    for index, (x, y, local_yaw, curvature) in enumerate(samples):
        if index:
            prev_x, prev_y = samples[index - 1][0], samples[index - 1][1]
            elapsed += math.hypot(x - prev_x, y - prev_y) / speed
        world_x = start.x + x * math.cos(start.yaw) - y * math.sin(start.yaw)
        world_y = start.y + x * math.sin(start.yaw) + y * math.cos(start.yaw)
        points.append(
            TrajectoryPoint(
                pose=Pose2D(
                    world_x,
                    world_y,
                    wrap_angle(start.yaw + local_yaw),
                ),
                linear_velocity=speed,
                angular_velocity=speed * curvature,
                time_from_start=elapsed,
                phase="N_SHIFT",
            )
        )

    end = Pose2D(
        start.x + forward_length * math.cos(start.yaw)
        - local_end_y * math.sin(start.yaw),
        start.y + forward_length * math.sin(start.yaw)
        + local_end_y * math.cos(start.yaw),
        wrap_angle(start.yaw),
    )
    points[-1] = TrajectoryPoint(
        pose=end,
        linear_velocity=speed,
        # Keep the curve's terminal angular velocity. Forcing this to zero at
        # the same sample creates an artificial angular-acceleration spike.
        angular_velocity=points[-1].angular_velocity,
        time_from_start=points[-1].time_from_start,
        phase="N_SHIFT",
    )
    return points
