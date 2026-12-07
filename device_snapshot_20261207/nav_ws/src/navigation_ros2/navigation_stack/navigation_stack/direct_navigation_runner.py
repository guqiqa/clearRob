"""Offline scenario matrix for the direct navigator."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from .direct_navigator import DirectNavigationRequest, DirectNavigator
from .disturbances import DisturbanceConfig, DisturbedChassis
from .geometry import Pose2D, distance, wrap_angle
from .grid_planner import PlannerLimits
from .obstacle_model import OCCUPIED, OccupancyGrid
from .profiles import ScenarioConfig, load_config
from .tracker import TrajectoryTracker


@dataclass(frozen=True)
class DirectNavigationResult:
    profile: str
    scenario: str
    disturbance: str
    status: str
    execution_mode: str
    classification: str
    failure_reason: str
    final_position_error_m: float
    final_heading_error_rad: float
    samples: int

    def to_dict(self) -> dict:
        return {
            "profile": self.profile,
            "scenario": self.scenario,
            "disturbance": self.disturbance,
            "status": self.status,
            "execution_mode": self.execution_mode,
            "classification": self.classification,
            "failure_reason": self.failure_reason,
            "final_position_error_m": round(self.final_position_error_m, 4),
            "final_heading_error_rad": round(self.final_heading_error_rad, 4),
            "samples": self.samples,
        }


def run_direct_navigation_matrix(
    config_path: str | Path,
    profiles: tuple[str, ...] = ("SWEEPING",),
    scenario_names: tuple[str, ...] = (
        "CLEAR_DIRECT",
        "STATIC_OBSTACLE",
        "DYNAMIC_WAIT",
        "SPACE_LIMITED_TURN",
        "NO_PATH",
    ),
) -> list[DirectNavigationResult]:
    config = load_config(config_path)
    navigator = DirectNavigator(config)
    results: list[DirectNavigationResult] = []
    for profile_name in profiles:
        for nav_scenario in scenario_names:
            for disturbance in config.scenarios:
                request = _request_for(nav_scenario, profile_name)
                plan = navigator.navigate(request)
                results.append(_evaluate(
                    profile_name,
                    nav_scenario,
                    disturbance,
                    request,
                    plan,
                    config,
                ))
    return results


def _request_for(name: str, profile_name: str) -> DirectNavigationRequest:
    base = OccupancyGrid.empty(100, 60, 0.25, unknown_is_blocked=True)
    limits = PlannerLimits(robot_radius_m=0.0, safety_margin_m=0.0)
    if name == "CLEAR_DIRECT":
        return DirectNavigationRequest(
            Pose2D(1.0, 1.0, 0.0),
            Pose2D(8.0, 1.0, 0.0),
            base,
            operation_mode=profile_name,
            planner_limits=limits,
        )
    if name == "DYNAMIC_WAIT":
        return DirectNavigationRequest(
            Pose2D(1.0, 1.0, 0.0),
            Pose2D(8.0, 1.0, 0.0),
            base,
            operation_mode=profile_name,
            dynamic_obstacle_state="BLOCKED",
            planner_limits=limits,
        )
    if name == "STATIC_OBSTACLE":
        updates = [
            (x, y, OCCUPIED)
            for x in range(24, 36)
            for y in range(8, 18)
        ]
        blocked = base.with_cells(updates)
        return DirectNavigationRequest(
            Pose2D(1.0, 3.0, 0.0),
            Pose2D(16.0, 3.0, 0.0),
            blocked,
            operation_mode=profile_name,
            planner_limits=limits,
        )
    if name == "SPACE_LIMITED_TURN":
        return DirectNavigationRequest(
            Pose2D(5.0, 5.0, 0.0),
            Pose2D(5.1, 5.0, 3.141592653589793),
            base,
            operation_mode=profile_name,
            allow_reverse=True,
            planner_limits=limits,
        )
    if name == "NO_PATH":
        wall = [(20, y, OCCUPIED) for y in range(40)]
        blocked = base.with_cells(wall)
        return DirectNavigationRequest(
            Pose2D(1.0, 1.0, 0.0),
            Pose2D(12.0, 1.0, 0.0),
            blocked,
            operation_mode=profile_name,
            allow_maneuver_templates=False,
            planner_limits=limits,
        )
    raise ValueError(f"unknown direct navigation scenario: {name}")


def _evaluate(
    profile_name: str,
    scenario_name: str,
    disturbance: ScenarioConfig,
    request: DirectNavigationRequest,
    plan,
    config,
) -> DirectNavigationResult:
    if scenario_name == "DYNAMIC_WAIT":
        return _expected_non_motion(profile_name, scenario_name, disturbance, plan, "WAIT")
    if scenario_name == "NO_PATH":
        return _expected_non_motion(profile_name, scenario_name, disturbance, plan, "FAILED")
    if not plan.trajectory:
        return DirectNavigationResult(
            profile_name,
            scenario_name,
            disturbance.name,
            plan.status,
            plan.execution_mode,
            "ABORT",
            plan.failure_reason,
            float("inf"),
            float("inf"),
            0,
        )

    profile = config.profiles[profile_name]
    tracker = TrajectoryTracker(list(plan.trajectory), profile.tracker_limits)
    chassis = DisturbedChassis(
        request.start_pose,
        DisturbanceConfig(
            command_delay_s=disturbance.command_delay_s,
            linear_scale=disturbance.linear_scale,
            angular_scale=disturbance.angular_scale,
            lateral_slip_ratio=disturbance.lateral_slip_ratio,
            low_speed_deadzone_mps=disturbance.low_speed_deadzone_mps,
            position_noise_std_m=disturbance.position_noise_std_m,
            yaw_noise_std_rad=disturbance.yaw_noise_std_rad,
        ),
        seed=config.simulation.seed,
    )
    status = None
    max_ticks = int(config.simulation.max_duration_s / config.simulation.dt_s)
    for tick in range(max_ticks):
        elapsed = tick * config.simulation.dt_s
        command, status = tracker.update(chassis.pose, elapsed)
        chassis.step(command, config.simulation.dt_s, elapsed)
        if status.state in {"COMPLETED", "TIMEOUT", "ABORTED"}:
            break

    final = plan.trajectory[-1].pose
    position_error = distance(chassis.true_pose, final)
    heading_error = abs(wrap_angle(final.yaw - chassis.true_pose.yaw))
    classification = "PASS" if status and status.state == "COMPLETED" else "ABORT"
    if classification == "PASS" and (
        position_error > profile.tracker_limits.position_tolerance
        or heading_error > profile.tracker_limits.heading_tolerance
    ):
        classification = "DEGRADED"
    return DirectNavigationResult(
        profile_name,
        scenario_name,
        disturbance.name,
        status.state if status else "FAILED",
        plan.execution_mode,
        classification,
        status.reason if status else plan.failure_reason,
        position_error,
        heading_error,
        tick + 1 if status else 0,
    )


def _expected_non_motion(
    profile_name: str,
    scenario_name: str,
    disturbance: ScenarioConfig,
    plan,
    expected_status: str,
) -> DirectNavigationResult:
    return DirectNavigationResult(
        profile_name,
        scenario_name,
        disturbance.name,
        plan.status,
        plan.execution_mode,
        "PASS" if plan.status == expected_status else "ABORT",
        plan.failure_reason,
        0.0,
        0.0,
        0,
    )
