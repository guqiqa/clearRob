"""Pure-Python trajectory tracker.

The tracker converts a geometric trajectory into a bounded body-velocity
command. It does not publish ROS messages or talk to a chassis.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from .geometry import Pose2D, TrajectoryPoint, distance, wrap_angle


@dataclass(frozen=True)
class TrackerLimits:
    max_speed: float
    max_angular_velocity: float
    min_turn_radius: float
    lookahead_points: int = 3
    nearest_search_window_points: int = 64
    max_nearest_index_step: int = 16
    heading_gain: float = 1.8
    pose_filter_alpha: float = 1.0
    position_tolerance: float = 0.08
    heading_tolerance: float = math.radians(6.0)
    max_cross_track_error: float = 0.75
    timeout_margin: float = 3.0
    reverse_max_cross_track_error: float | None = None
    reverse_timeout_margin: float | None = None
    transition_max_cross_track_error: float | None = None
    phase_transition_timeout_s: float = 1.0

    def validate(self) -> None:
        if self.max_speed <= 0.0:
            raise ValueError("max_speed must be positive")
        if self.max_angular_velocity <= 0.0:
            raise ValueError("max_angular_velocity must be positive")
        if self.min_turn_radius <= 0.0:
            raise ValueError("min_turn_radius must be positive")
        if self.lookahead_points < 0:
            raise ValueError("lookahead_points must not be negative")
        if self.nearest_search_window_points <= 0:
            raise ValueError("nearest_search_window_points must be positive")
        if self.max_nearest_index_step <= 0:
            raise ValueError("max_nearest_index_step must be positive")
        if self.heading_gain <= 0.0:
            raise ValueError("heading_gain must be positive")
        if not 0.0 < self.pose_filter_alpha <= 1.0:
            raise ValueError("pose_filter_alpha must be in (0, 1]")
        for name, value in (
            ("reverse_max_cross_track_error", self.reverse_max_cross_track_error),
            ("reverse_timeout_margin", self.reverse_timeout_margin),
            (
                "transition_max_cross_track_error",
                self.transition_max_cross_track_error,
            ),
        ):
            if value is not None and value <= 0.0:
                raise ValueError(f"{name} must be positive")
        if self.phase_transition_timeout_s <= 0.0:
            raise ValueError("phase_transition_timeout_s must be positive")


@dataclass(frozen=True)
class MotionCommand:
    linear_x: float
    angular_z: float
    phase: str


@dataclass(frozen=True)
class TrackingStatus:
    state: str
    progress: float
    nearest_index: int
    position_error: float
    heading_error: float
    cross_track_error: float
    elapsed: float
    reason: str = ""


class TrajectoryTracker:
    """Follow a trajectory with bounded curvature and a small lookahead."""

    def __init__(self, trajectory: list[TrajectoryPoint], limits: TrackerLimits):
        limits.validate()
        if not trajectory:
            raise ValueError("trajectory must not be empty")
        self.trajectory = trajectory
        self.limits = limits
        self._nearest_index = 0
        self._last_time = 0.0
        self._filtered_pose: Pose2D | None = None
        self._phase = trajectory[0].phase
        self._phase_started_at = 0.0
        self._phase_hold_until = 0.0

    def reset(self) -> None:
        self._nearest_index = 0
        self._last_time = 0.0
        self._filtered_pose = None
        self._phase = self.trajectory[0].phase
        self._phase_started_at = 0.0
        self._phase_hold_until = 0.0

    @property
    def expected_duration(self) -> float:
        return self.trajectory[-1].time_from_start

    @property
    def nearest_index(self) -> int:
        """Index of the trajectory point currently being tracked."""
        return self._nearest_index

    def update(self, current: Pose2D, elapsed: float) -> tuple[MotionCommand, TrackingStatus]:
        if elapsed < self._last_time:
            raise ValueError("elapsed time must be monotonic")
        self._last_time = elapsed

        current = self._filter_pose(current)
        nearest = self._find_nearest(current)
        phase = self.trajectory[nearest].phase
        self._update_phase(phase, elapsed, nearest)
        phase_end = self._phase_end_index(nearest)
        if (
            nearest == phase_end
            and phase_end + 1 < len(self.trajectory)
            and self._is_transition_phase(self.trajectory[phase_end + 1].phase)
        ):
            nearest = phase_end + 1
            self._nearest_index = nearest
            phase = self.trajectory[nearest].phase
            self._update_phase(phase, elapsed, nearest)
        if self._is_transition_phase(phase) and elapsed >= self._phase_hold_until:
            nearest = min(nearest + 1, len(self.trajectory) - 1)
            self._nearest_index = nearest
            phase = self.trajectory[nearest].phase
            self._update_phase(phase, elapsed, nearest)
        phase_end = self._phase_end_index(nearest)
        if (
            nearest == phase_end
            and phase_end + 1 < len(self.trajectory)
            and self._is_transition_phase(self.trajectory[phase_end + 1].phase)
        ):
            # Enter the explicit braking point instead of continuing with the
            # last moving command of the completed phase.
            target_index = phase_end + 1
        else:
            target_index = min(
                len(self.trajectory) - 1,
                min(nearest + self.limits.lookahead_points, phase_end),
            )
        target = self.trajectory[target_index]
        final = self.trajectory[-1]
        position_error = distance(current, final.pose)
        heading_error = wrap_angle(final.pose.yaw - current.yaw)
        cross_track_error = self._cross_track_error(current, nearest)
        transition_phase = self._is_transition_phase(phase)
        cross_track_limit = self._cross_track_limit(phase)

        if (
            position_error <= self.limits.position_tolerance
            and abs(heading_error) <= self.limits.heading_tolerance
            and nearest >= len(self.trajectory) - 1 - self.limits.lookahead_points
        ):
            return MotionCommand(0.0, 0.0, "STOP"), TrackingStatus(
                "COMPLETED",
                1.0,
                nearest,
                position_error,
                heading_error,
                cross_track_error,
                elapsed,
                "goal_tolerance",
            )

        if transition_phase:
            if elapsed - self._phase_started_at > self.limits.phase_transition_timeout_s:
                return MotionCommand(0.0, 0.0, "ABORT"), TrackingStatus(
                    "ABORTED",
                    self._progress(nearest),
                    nearest,
                    position_error,
                    heading_error,
                    cross_track_error,
                    elapsed,
                    "phase_transition_timeout",
                )
            if elapsed < self._phase_hold_until:
                return MotionCommand(0.0, 0.0, phase), TrackingStatus(
                    "RUNNING",
                    self._progress(nearest),
                    nearest,
                    position_error,
                    heading_error,
                    cross_track_error,
                    elapsed,
                    "phase_transition_hold",
                )

        timeout_margin = self.limits.timeout_margin
        if target.linear_velocity < 0.0 and self.limits.reverse_timeout_margin is not None:
            timeout_margin = self.limits.reverse_timeout_margin
        timeout = self.expected_duration + timeout_margin
        if elapsed > timeout:
            return MotionCommand(0.0, 0.0, "TIMEOUT"), TrackingStatus(
                "TIMEOUT",
                self._progress(nearest),
                nearest,
                position_error,
                heading_error,
                cross_track_error,
                elapsed,
                "trajectory_timeout",
            )

        if cross_track_error > cross_track_limit:
            return MotionCommand(0.0, 0.0, "ABORT"), TrackingStatus(
                "ABORTED",
                self._progress(nearest),
                nearest,
                position_error,
                heading_error,
                cross_track_error,
                elapsed,
                "cross_track_error",
            )

        # Use the lookahead point bearing for cross-track correction and keep
        # the trajectory angular velocity as feed-forward. Heading-only
        # control can follow the correct orientation while drifting away from
        # a curved path.
        target_bearing = math.atan2(
            target.pose.y - current.y,
            target.pose.x - current.x,
        )
        # During a reverse segment the robot body faces opposite the direction
        # of travel. Correct against the body heading, not the path tangent.
        desired_heading = target_bearing
        if target.linear_velocity < 0.0:
            desired_heading = wrap_angle(target_bearing + math.pi)
        target_error = wrap_angle(desired_heading - current.yaw)
        feedforward = target.angular_velocity
        proportional = self.limits.heading_gain * target_error
        angular = self._bounded_angular(
            feedforward + proportional,
            target.linear_velocity,
        )
        linear = min(abs(target.linear_velocity), self.limits.max_speed)

        # Reverse is represented by a negative trajectory velocity. The
        # heading correction remains bounded by the same curvature rule.
        if target.linear_velocity < 0.0:
            linear = -linear

        return MotionCommand(linear, angular, target.phase), TrackingStatus(
            "RUNNING",
            self._progress(nearest),
            nearest,
            position_error,
            heading_error,
            cross_track_error,
            elapsed,
        )

    def _find_nearest(self, current: Pose2D) -> int:
        start = self._nearest_index
        # Search only a forward window. Global nearest-point search is unsafe
        # for self-near trajectories such as three-point turns: their endpoint
        # can be physically close to the start, causing an impossible jump in
        # progress.
        end = min(
            len(self.trajectory),
            start
            + min(
                self.limits.nearest_search_window_points,
                self.limits.max_nearest_index_step,
            )
            + 1,
        )
        # Never jump across a phase boundary. This is essential for
        # forward/reverse maneuvers because a nearby future arc can be
        # geometrically closer than the required braking and settling points.
        end = min(end, self._phase_end_index(start) + 1)
        best = start
        best_distance = float("inf")
        for index in range(start, end):
            candidate_distance = distance(current, self.trajectory[index].pose)
            if candidate_distance < best_distance:
                best = index
                best_distance = candidate_distance
        self._nearest_index = max(self._nearest_index, best)
        return self._nearest_index

    def _phase_end_index(self, index: int) -> int:
        phase = self.trajectory[index].phase
        end = index
        while end + 1 < len(self.trajectory):
            if self.trajectory[end + 1].phase != phase:
                break
            end += 1
        return end

    def _update_phase(self, phase: str, elapsed: float, index: int) -> None:
        if phase == self._phase:
            return
        self._phase = phase
        self._phase_started_at = elapsed
        if self._is_transition_phase(phase):
            previous_time = (
                self.trajectory[index - 1].time_from_start
                if index > 0
                else self.trajectory[index].time_from_start
            )
            self._phase_hold_until = elapsed + max(
                0.0,
                self.trajectory[index].time_from_start - previous_time,
            )
        else:
            self._phase_hold_until = elapsed

    @staticmethod
    def _is_transition_phase(phase: str) -> bool:
        return "BRAKE" in phase or "SETTLE" in phase

    def _cross_track_limit(self, phase: str) -> float:
        if self._is_transition_phase(phase):
            return (
                self.limits.transition_max_cross_track_error
                if self.limits.transition_max_cross_track_error is not None
                else self.limits.max_cross_track_error
            )
        if "REVERSE" in phase:
            return (
                self.limits.reverse_max_cross_track_error
                if self.limits.reverse_max_cross_track_error is not None
                else self.limits.max_cross_track_error
            )
        return self.limits.max_cross_track_error

    def _filter_pose(self, current: Pose2D) -> Pose2D:
        alpha = self.limits.pose_filter_alpha
        if self._filtered_pose is None or alpha >= 1.0:
            self._filtered_pose = current
            return current
        previous = self._filtered_pose
        self._filtered_pose = Pose2D(
            previous.x + alpha * (current.x - previous.x),
            previous.y + alpha * (current.y - previous.y),
            wrap_angle(previous.yaw + alpha * wrap_angle(current.yaw - previous.yaw)),
        )
        return self._filtered_pose

    def _cross_track_error(self, current: Pose2D, index: int) -> float:
        point = self.trajectory[index].pose
        return distance(current, point)

    def _progress(self, index: int) -> float:
        if len(self.trajectory) == 1:
            return 1.0
        return index / float(len(self.trajectory) - 1)

    def _bounded_angular(self, angular: float, linear: float) -> float:
        maximum = self.limits.max_angular_velocity
        if abs(linear) > 1e-9:
            maximum = min(maximum, abs(linear) / self.limits.min_turn_radius)
        return max(-maximum, min(maximum, angular))


@dataclass
class SimulatedChassis:
    """Simple unicycle chassis model for offline navigation tests."""

    pose: Pose2D
    velocity_response: float = 8.0
    angular_response: float = 8.0
    position_scale: float = 1.0
    heading_scale: float = 1.0
    linear_velocity: float = 0.0
    angular_velocity: float = 0.0

    def step(self, command: MotionCommand, dt: float) -> Pose2D:
        if dt <= 0.0:
            raise ValueError("dt must be positive")
        self.linear_velocity = self._approach(
            self.linear_velocity,
            command.linear_x,
            self.velocity_response,
            dt,
        )
        self.angular_velocity = self._approach(
            self.angular_velocity,
            command.angular_z,
            self.angular_response,
            dt,
        )
        yaw = wrap_angle(self.pose.yaw + self.angular_velocity * self.heading_scale * dt)
        self.pose = Pose2D(
            self.pose.x + self.linear_velocity * self.position_scale * math.cos(self.pose.yaw) * dt,
            self.pose.y + self.linear_velocity * self.position_scale * math.sin(self.pose.yaw) * dt,
            yaw,
        )
        return self.pose

    @staticmethod
    def _approach(current: float, target: float, response: float, dt: float) -> float:
        ratio = max(0.0, min(1.0, response * dt))
        return current + (target - current) * ratio
