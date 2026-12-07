"""Conservative path simplification and trajectory smoothing."""

from __future__ import annotations

from dataclasses import dataclass
import math

from .geometry import Pose2D, TrajectoryPoint, distance, wrap_angle
from .obstacle_model import OccupancyGrid
from .templates import TemplateLimits
from .validator import ValidationIssue, validate_template


@dataclass(frozen=True)
class SmoothedTrajectory:
    trajectory: tuple[TrajectoryPoint, ...]
    status: str
    failure_reason: str = ""
    validation_issues: tuple[ValidationIssue, ...] = ()

    @property
    def ok(self) -> bool:
        return self.status == "OK"


def smooth_path(
    points: tuple[Pose2D, ...] | list[Pose2D],
    grid: OccupancyGrid,
    limits: TemplateLimits,
    phase: str = "DIRECT_PATH",
) -> SmoothedTrajectory:
    limits.validate()
    if len(points) < 2:
        return SmoothedTrajectory((), "FAILED", "PATH_TOO_SHORT")

    simplified = _simplify(tuple(points), grid)
    if len(simplified) < 2:
        return SmoothedTrajectory((), "FAILED", "PATH_TOO_SHORT")

    try:
        trajectory = _build_trajectory(simplified, grid, limits, phase)
    except ValueError as exc:
        return SmoothedTrajectory((), "FAILED", str(exc))

    if not grid.trajectory_is_free(trajectory):
        return SmoothedTrajectory((), "FAILED", "TRAJECTORY_COLLISION")

    issues = tuple(validate_template(trajectory, limits))
    if issues:
        return SmoothedTrajectory(
            (),
            "FAILED",
            issues[0].code,
            issues,
        )
    return SmoothedTrajectory(tuple(trajectory), "OK")


def _simplify(points: tuple[Pose2D, ...], grid: OccupancyGrid) -> tuple[Pose2D, ...]:
    result = [points[0]]
    index = 0
    while index < len(points) - 1:
        next_index = len(points) - 1
        while next_index > index + 1:
            if grid.line_is_free(points[index], points[next_index]):
                break
            next_index -= 1
        result.append(points[next_index])
        index = next_index
    return tuple(_remove_collinear(result))


def _remove_collinear(points: list[Pose2D]) -> list[Pose2D]:
    if len(points) <= 2:
        return points
    result = [points[0]]
    for index in range(1, len(points) - 1):
        prev = result[-1]
        current = points[index]
        nxt = points[index + 1]
        a = math.atan2(current.y - prev.y, current.x - prev.x)
        b = math.atan2(nxt.y - current.y, nxt.x - current.x)
        if abs(wrap_angle(b - a)) > math.radians(3.0):
            result.append(current)
    result.append(points[-1])
    return result


def _build_trajectory(
    points: tuple[Pose2D, ...],
    grid: OccupancyGrid,
    limits: TemplateLimits,
    phase: str,
) -> list[TrajectoryPoint]:
    trajectory: list[TrajectoryPoint] = []
    elapsed = 0.0
    current = Pose2D(points[0].x, points[0].y, _heading(points[0], points[1]))
    trajectory.append(TrajectoryPoint(current, limits.max_speed, 0.0, elapsed, phase))

    for index in range(1, len(points) - 1):
        prev = points[index - 1]
        corner = points[index]
        nxt = points[index + 1]
        in_heading = _heading(prev, corner)
        out_heading = _heading(corner, nxt)
        delta = wrap_angle(out_heading - in_heading)
        turn_angle = abs(delta)
        if turn_angle < math.radians(3.0):
            continue

        # A sine angular-velocity profile has peak curvature pi/2 times the
        # mean curvature. Inflate the arc length so the peak still respects
        # min_turn_radius.
        turn_length = limits.min_turn_radius * turn_angle * (math.pi / 2.0)
        trim = turn_length / 2.0
        prev_len = distance(prev, corner)
        next_len = distance(corner, nxt)
        if prev_len <= trim or next_len <= trim:
            raise ValueError("TURN_SEGMENT_TOO_SHORT")

        entry = _offset_from(corner, in_heading + math.pi, trim)
        exit_pose = _offset_from(corner, out_heading, trim)
        if not grid.line_is_free(current, entry):
            raise ValueError("LINE_COLLISION")
        if not grid.line_is_free(entry, exit_pose):
            raise ValueError("TURN_COLLISION")

        elapsed = _append_line(trajectory, current, entry, elapsed, limits, phase)
        elapsed = _append_turn(
            trajectory,
            entry,
            exit_pose,
            in_heading,
            delta,
            turn_length,
            elapsed,
            limits,
            phase,
        )
        current = Pose2D(exit_pose.x, exit_pose.y, out_heading)

    final_heading = _heading(current, points[-1])
    final = Pose2D(points[-1].x, points[-1].y, final_heading)
    if not grid.line_is_free(current, final):
        raise ValueError("LINE_COLLISION")
    _append_line(trajectory, current, final, elapsed, limits, phase)
    final_point = trajectory[-1]
    trajectory[-1] = TrajectoryPoint(
        Pose2D(final_point.pose.x, final_point.pose.y, final_heading),
        final_point.linear_velocity,
        final_point.angular_velocity,
        final_point.time_from_start,
        phase,
    )
    return trajectory


def _heading(a: Pose2D, b: Pose2D) -> float:
    return math.atan2(b.y - a.y, b.x - a.x)


def _offset_from(origin: Pose2D, heading: float, distance_m: float) -> Pose2D:
    return Pose2D(
        origin.x + distance_m * math.cos(heading),
        origin.y + distance_m * math.sin(heading),
        heading,
    )


def _append_line(
    trajectory: list[TrajectoryPoint],
    start: Pose2D,
    end: Pose2D,
    elapsed: float,
    limits: TemplateLimits,
    phase: str,
) -> float:
    length = distance(start, end)
    if length < 1e-9:
        return elapsed
    count = max(1, int(math.ceil(length / (limits.max_speed * limits.sample_period))))
    heading = _heading(start, end)
    for index in range(1, count + 1):
        ratio = index / count
        time_from_start = elapsed + length * ratio / limits.max_speed
        trajectory.append(TrajectoryPoint(
            Pose2D(
                start.x + (end.x - start.x) * ratio,
                start.y + (end.y - start.y) * ratio,
                heading,
            ),
            limits.max_speed,
            0.0,
            time_from_start,
            phase,
        ))
    return elapsed + length / limits.max_speed


def _append_turn(
    trajectory: list[TrajectoryPoint],
    start: Pose2D,
    end: Pose2D,
    start_heading: float,
    heading_delta: float,
    turn_length: float,
    elapsed: float,
    limits: TemplateLimits,
    phase: str,
) -> float:
    duration = turn_length / limits.max_speed
    duration = max(
        duration,
        abs(heading_delta) * math.pi / (2.0 * limits.max_angular_velocity),
    )
    if limits.max_angular_acceleration is not None:
        duration = max(
            duration,
            math.sqrt(
                abs(heading_delta) * math.pi * math.pi
                / (2.0 * limits.max_angular_acceleration)
            ),
        )
    linear_velocity = min(limits.max_speed, turn_length / duration)
    count = max(6, int(math.ceil(duration / limits.sample_period)))
    for index in range(1, count + 1):
        s = index / count
        yaw = wrap_angle(start_heading + heading_delta * (1.0 - math.cos(math.pi * s)) / 2.0)
        angular = heading_delta * math.pi * math.sin(math.pi * s) / (2.0 * duration)
        trajectory.append(TrajectoryPoint(
            Pose2D(
                start.x + (end.x - start.x) * s,
                start.y + (end.y - start.y) * s,
                yaw,
            ),
            linear_velocity,
            angular,
            elapsed + duration * s,
            phase,
        ))
    return elapsed + duration