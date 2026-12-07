"""Metrics and result classification for navigation simulations."""

from __future__ import annotations

from dataclasses import dataclass
import math

from .geometry import Pose2D, TrajectoryPoint, distance, wrap_angle
from .tracker import MotionCommand, TrackingStatus


@dataclass
class SimulationMetrics:
    template: str
    profile: str
    scenario: str
    state: str
    classification: str
    final_position_error_m: float
    final_heading_error_rad: float
    max_cross_track_error_m: float
    max_speed_mps: float
    max_angular_velocity_radps: float
    min_turn_radius_m: float
    zero_turn_detected: bool
    timeout: bool
    abort_reason: str
    samples: int

    def to_dict(self) -> dict:
        return {
            "template": self.template,
            "profile": self.profile,
            "scenario": self.scenario,
            "state": self.state,
            "classification": self.classification,
            "final_position_error_m": round(self.final_position_error_m, 4),
            "final_heading_error_rad": round(self.final_heading_error_rad, 4),
            "max_cross_track_error_m": round(self.max_cross_track_error_m, 4),
            "max_speed_mps": round(self.max_speed_mps, 4),
            "max_angular_velocity_radps": round(self.max_angular_velocity_radps, 4),
            "min_turn_radius_m": round(self.min_turn_radius_m, 4),
            "zero_turn_detected": self.zero_turn_detected,
            "timeout": self.timeout,
            "abort_reason": self.abort_reason,
            "samples": self.samples,
        }


def classify(status: TrackingStatus, metrics: dict, profile_name: str) -> str:
    if status.state == "COMPLETED":
        if (
            metrics["final_position_error_m"] <= metrics["position_tolerance_m"]
            and metrics["final_heading_error_rad"] <= metrics["heading_tolerance_rad"]
            and not metrics["zero_turn_detected"]
        ):
            return "PASS"
        return "DEGRADED"
    if status.state == "TIMEOUT":
        return "RETRY"
    return "ABORT"


def build_metrics(
    template: str,
    profile: str,
    scenario: str,
    trajectory: list[TrajectoryPoint],
    commands: list[MotionCommand],
    statuses: list[TrackingStatus],
    final_pose: Pose2D,
    position_tolerance: float,
    heading_tolerance: float,
) -> SimulationMetrics:
    final = trajectory[-1].pose
    final_position_error = distance(final_pose, final)
    final_heading_error = abs(wrap_angle(final.yaw - final_pose.yaw))
    max_cross_track = max((s.cross_track_error for s in statuses), default=0.0)
    max_speed = max((abs(c.linear_x) for c in commands), default=0.0)
    max_angular = max((abs(c.angular_z) for c in commands), default=0.0)
    radii = [
        abs(c.linear_x / c.angular_z)
        for c in commands
        if abs(c.angular_z) > 1e-9 and abs(c.linear_x) > 1e-9
    ]
    min_radius = min(radii) if radii else float("inf")
    zero_turn = any(
        abs(c.linear_x) < 1e-9 and abs(c.angular_z) > 1e-9
        for c in commands
    )
    final_status = statuses[-1] if statuses else TrackingStatus(
        "FAILED", 0.0, 0, final_position_error, final_heading_error, 0.0, 0.0
    )
    metric_values = {
        "final_position_error_m": final_position_error,
        "final_heading_error_rad": final_heading_error,
        "position_tolerance_m": position_tolerance,
        "heading_tolerance_rad": heading_tolerance,
        "zero_turn_detected": zero_turn,
    }
    return SimulationMetrics(
        template=template,
        profile=profile,
        scenario=scenario,
        state=final_status.state,
        classification=classify(final_status, metric_values, profile),
        final_position_error_m=final_position_error,
        final_heading_error_rad=final_heading_error,
        max_cross_track_error_m=max_cross_track,
        max_speed_mps=max_speed,
        max_angular_velocity_radps=max_angular,
        min_turn_radius_m=min_radius,
        zero_turn_detected=zero_turn,
        timeout=final_status.state == "TIMEOUT",
        abort_reason=final_status.reason,
        samples=len(statuses),
    )
