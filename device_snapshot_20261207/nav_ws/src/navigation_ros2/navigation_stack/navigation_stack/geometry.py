"""Small ROS-free geometry primitives used by the navigation module."""

from __future__ import annotations

from dataclasses import dataclass
import math


def wrap_angle(angle: float) -> float:
    """Wrap an angle to [-pi, pi]."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class TrajectoryPoint:
    pose: Pose2D
    linear_velocity: float
    angular_velocity: float
    time_from_start: float
    phase: str = ""

    @property
    def curvature(self) -> float:
        if abs(self.linear_velocity) < 1e-9:
            return 0.0
        return self.angular_velocity / self.linear_velocity


def distance(a: Pose2D, b: Pose2D) -> float:
    return math.hypot(b.x - a.x, b.y - a.y)


def interpolate_pose(a: Pose2D, b: Pose2D, ratio: float) -> Pose2D:
    ratio = max(0.0, min(1.0, ratio))
    return Pose2D(
        x=a.x + (b.x - a.x) * ratio,
        y=a.y + (b.y - a.y) * ratio,
        yaw=wrap_angle(a.yaw + wrap_angle(b.yaw - a.yaw) * ratio),
    )


def make_point(
    pose: Pose2D,
    linear_velocity: float,
    time_from_start: float,
    phase: str = "",
) -> TrajectoryPoint:
    return TrajectoryPoint(
        pose=pose,
        linear_velocity=linear_velocity,
        angular_velocity=0.0,
        time_from_start=time_from_start,
        phase=phase,
    )
