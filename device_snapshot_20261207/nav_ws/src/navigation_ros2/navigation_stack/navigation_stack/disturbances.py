"""Deterministic execution disturbances for offline navigation evaluation."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import random

from .geometry import Pose2D, wrap_angle
from .tracker import MotionCommand


@dataclass(frozen=True)
class DisturbanceConfig:
    command_delay_s: float = 0.0
    linear_scale: float = 1.0
    angular_scale: float = 1.0
    lateral_slip_ratio: float = 0.0
    low_speed_deadzone_mps: float = 0.0
    position_noise_std_m: float = 0.0
    yaw_noise_std_rad: float = 0.0

    def validate(self) -> None:
        if self.command_delay_s < 0.0:
            raise ValueError("command_delay_s must not be negative")
        if self.linear_scale < 0.0 or self.angular_scale < 0.0:
            raise ValueError("velocity scales must not be negative")
        if not 0.0 <= self.lateral_slip_ratio < 1.0:
            raise ValueError("lateral_slip_ratio must be in [0, 1)")
        if self.low_speed_deadzone_mps < 0.0:
            raise ValueError("low_speed_deadzone_mps must not be negative")


class DisturbedChassis:
    """Unicycle model with reproducible command and measurement errors."""

    def __init__(self, pose: Pose2D, config: DisturbanceConfig, seed: int = 0):
        config.validate()
        self.pose = pose
        self.true_pose = pose
        self.config = config
        self._rng = random.Random(seed)
        self._queue: deque[tuple[float, MotionCommand]] = deque()
        self._active_command = MotionCommand(0.0, 0.0, "IDLE")

    def step(self, command: MotionCommand, dt: float, now: float) -> Pose2D:
        if dt <= 0.0:
            raise ValueError("dt must be positive")
        self._queue.append((now + self.config.command_delay_s, command))
        while self._queue and self._queue[0][0] <= now:
            _, self._active_command = self._queue.popleft()

        linear = self._active_command.linear_x * self.config.linear_scale
        angular = self._active_command.angular_z * self.config.angular_scale
        if abs(linear) < self.config.low_speed_deadzone_mps:
            linear = 0.0

        yaw = wrap_angle(self.true_pose.yaw + angular * dt)
        # Lateral slip is represented as a bounded reduction in forward
        # displacement; it does not invent a direct linear_y command.
        distance = linear * (1.0 - self.config.lateral_slip_ratio) * dt
        self.true_pose = Pose2D(
            self.true_pose.x + distance * math.cos(self.true_pose.yaw),
            self.true_pose.y + distance * math.sin(self.true_pose.yaw),
            yaw,
        )
        self.pose = Pose2D(
            self.true_pose.x + self._rng.gauss(0.0, self.config.position_noise_std_m),
            self.true_pose.y + self._rng.gauss(0.0, self.config.position_noise_std_m),
            wrap_angle(self.true_pose.yaw + self._rng.gauss(0.0, self.config.yaw_noise_std_rad)),
        )
        return self.pose
