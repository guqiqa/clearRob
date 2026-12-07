"""Batch evaluation runner for templates, profiles and disturbance scenarios."""

from __future__ import annotations

from pathlib import Path

from .disturbances import DisturbanceConfig, DisturbedChassis
from .geometry import Pose2D
from .maneuver_manager import ManeuverManager, ManeuverRequest
from .metrics import SimulationMetrics, build_metrics
from .profiles import load_config
from .tracker import TrajectoryTracker


def run_case(
    template_name: str,
    profile_name: str,
    scenario,
    config,
) -> SimulationMetrics:
    start = Pose2D(0.0, 0.0, 0.0)
    manager = ManeuverManager(config)
    request = ManeuverRequest(
        intent=template_name,
        template_id=template_name,
        start_pose=start,
        distance_m=2.0 if template_name == "STRAIGHT_RUN" else None,
        lateral_offset_m=0.5 if template_name == "N_SHIFT" else None,
        forward_length_m=2.0 if template_name == "N_SHIFT" else None,
        operation_mode=profile_name,
        direction=1,
    )
    plan = manager.plan(request)
    trajectory = list(plan.trajectory)
    template_limits = plan.template_limits
    tracker_limits = plan.tracker_limits

    tracker = TrajectoryTracker(trajectory, tracker_limits)
    chassis = DisturbedChassis(
        start,
        DisturbanceConfig(
            command_delay_s=scenario.command_delay_s,
            linear_scale=scenario.linear_scale,
            angular_scale=scenario.angular_scale,
            lateral_slip_ratio=scenario.lateral_slip_ratio,
            low_speed_deadzone_mps=scenario.low_speed_deadzone_mps,
            position_noise_std_m=scenario.position_noise_std_m,
            yaw_noise_std_rad=scenario.yaw_noise_std_rad,
        ),
        seed=config.simulation.seed,
    )
    commands = []
    statuses = []
    dt = config.simulation.dt_s
    max_ticks = int(config.simulation.max_duration_s / dt)
    for tick in range(max_ticks):
        elapsed = tick * dt
        command, status = tracker.update(chassis.pose, elapsed)
        commands.append(command)
        statuses.append(status)
        chassis.step(command, dt, elapsed)
        if status.state in {"COMPLETED", "TIMEOUT", "ABORTED"}:
            break

    return build_metrics(
        template_name,
        profile_name,
        scenario.name,
        trajectory,
        commands,
        statuses,
        chassis.true_pose,
        tracker_limits.position_tolerance,
        tracker_limits.heading_tolerance,
    )


def run_matrix(
    config_path: str | Path,
    profiles: tuple[str, ...] = ("SWEEPING",),
    templates: tuple[str, ...] = ("STRAIGHT_RUN", "U_TURN", "N_SHIFT"),
) -> list[SimulationMetrics]:
    config = load_config(config_path)
    results = []
    for profile_name in profiles:
        for template_name in templates:
            for scenario in config.scenarios:
                results.append(run_case(template_name, profile_name, scenario, config))
    return results
