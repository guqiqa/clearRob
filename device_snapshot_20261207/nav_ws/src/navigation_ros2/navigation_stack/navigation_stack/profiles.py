"""Load operation profiles and simulation scenarios from YAML."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

from .templates import TemplateLimits
from .tracker import TrackerLimits


@dataclass(frozen=True)
class OperationProfile:
    name: str
    template_limits: TemplateLimits
    tracker_limits: TrackerLimits
    template_overrides: dict[str, "TemplateOverride"]


@dataclass(frozen=True)
class TemplateOverride:
    radius_scale: float = 1.0
    speed_scale: float = 1.0
    lookahead_points: int | None = None

    def validate(self) -> None:
        if self.radius_scale <= 0.0:
            raise ValueError("radius_scale must be positive")
        if self.speed_scale <= 0.0 or self.speed_scale > 1.0:
            raise ValueError("speed_scale must be in (0, 1]")
        if self.lookahead_points is not None and self.lookahead_points < 0:
            raise ValueError("lookahead_points must not be negative")


@dataclass(frozen=True)
class SimulationConfig:
    dt_s: float
    max_duration_s: float
    seed: int


@dataclass(frozen=True)
class ScenarioConfig:
    name: str
    command_delay_s: float
    linear_scale: float
    angular_scale: float
    lateral_slip_ratio: float
    low_speed_deadzone_mps: float
    position_noise_std_m: float
    yaw_noise_std_rad: float


@dataclass(frozen=True)
class NavigationConfig:
    profiles: dict[str, OperationProfile]
    simulation: SimulationConfig
    scenarios: tuple[ScenarioConfig, ...]


def _profile(name: str, raw: dict[str, Any]) -> OperationProfile:
    tracker = raw["tracker"]
    template_limits = TemplateLimits(
        min_turn_radius=float(raw["min_turn_radius_m"]),
        max_speed=float(raw["max_speed_mps"]),
        max_angular_velocity=float(raw["max_angular_velocity_radps"]),
        max_angular_acceleration=float(raw["max_angular_acceleration_radps2"]),
        phase_transition_stop_s=float(
            raw.get("phase_transition_stop_s", 0.15)
        ),
        phase_settle_s=float(raw.get("phase_settle_s", 0.10)),
    )
    tracker_limits = TrackerLimits(
        max_speed=template_limits.max_speed,
        max_angular_velocity=template_limits.max_angular_velocity,
        min_turn_radius=template_limits.min_turn_radius,
        lookahead_points=int(tracker["lookahead_points"]),
        nearest_search_window_points=int(
            tracker.get("nearest_search_window_points", 64)
        ),
        max_nearest_index_step=int(
            tracker.get("max_nearest_index_step", 16)
        ),
        heading_gain=float(tracker.get("heading_gain", 1.8)),
        pose_filter_alpha=float(tracker.get("pose_filter_alpha", 1.0)),
        position_tolerance=float(tracker["position_tolerance_m"]),
        heading_tolerance=float(tracker["heading_tolerance_rad"]),
        max_cross_track_error=float(tracker["max_cross_track_error_m"]),
        timeout_margin=float(tracker["timeout_margin_s"]),
        reverse_max_cross_track_error=(
            float(tracker["reverse_max_cross_track_error_m"])
            if "reverse_max_cross_track_error_m" in tracker
            else None
        ),
        reverse_timeout_margin=(
            float(tracker["reverse_timeout_margin_s"])
            if "reverse_timeout_margin_s" in tracker
            else None
        ),
        transition_max_cross_track_error=(
            float(tracker["transition_max_cross_track_error_m"])
            if "transition_max_cross_track_error_m" in tracker
            else None
        ),
        phase_transition_timeout_s=float(
            tracker.get("phase_transition_timeout_s", 1.0)
        ),
    )
    template_limits.validate()
    tracker_limits.validate()
    overrides = {}
    for template_name, override in raw.get("templates", {}).items():
        item = TemplateOverride(
            radius_scale=float(override.get("radius_scale", 1.0)),
            speed_scale=float(override.get("speed_scale", 1.0)),
            lookahead_points=(
                int(override["lookahead_points"])
                if "lookahead_points" in override
                else None
            ),
        )
        item.validate()
        overrides[template_name] = item
    return OperationProfile(name, template_limits, tracker_limits, overrides)


def load_config(path: str | Path) -> NavigationConfig:
    try:
        import yaml
    except ImportError as exc:
        raise RuntimeError("PyYAML is required to load navigation profiles") from exc

    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    profiles = {
        name: _profile(name, raw)
        for name, raw in data["profiles"].items()
    }
    simulation_raw = data["simulation"]
    simulation = SimulationConfig(
        dt_s=float(simulation_raw["dt_s"]),
        max_duration_s=float(simulation_raw["max_duration_s"]),
        seed=int(simulation_raw["seed"]),
    )
    scenarios = tuple(
        ScenarioConfig(
            name=str(raw["name"]),
            command_delay_s=float(raw["command_delay_s"]),
            linear_scale=float(raw["linear_scale"]),
            angular_scale=float(raw["angular_scale"]),
            lateral_slip_ratio=float(raw["lateral_slip_ratio"]),
            low_speed_deadzone_mps=float(raw["low_speed_deadzone_mps"]),
            position_noise_std_m=float(raw["position_noise_std_m"]),
            yaw_noise_std_rad=float(raw["yaw_noise_std_rad"]),
        )
        for raw in data["scenarios"]
    )
    return NavigationConfig(profiles, simulation, scenarios)
