"""ROS-free adapter from navigation plans to future MotionRequest data."""

from __future__ import annotations

from dataclasses import dataclass

from .direct_navigator import NavigationPlan
from .geometry import Pose2D
from .motion_backends import MotionCommandBackend, TrajectoryTrackerBackend
from .tracker import MotionCommand, TrackerLimits, TrackingStatus


@dataclass(frozen=True)
class MotionRequest:
    """Serializable motion request intended for the future safety layer."""

    request_id: str
    source: str
    sequence: int
    timestamp_s: float
    ttl_s: float
    linear_x: float
    angular_z: float
    phase: str
    state: str
    progress: float
    nearest_index: int
    stop_required: bool = False
    reason: str = ""
    safety_constraints: tuple[str, ...] = ()

    @property
    def is_zero_turn(self) -> bool:
        return abs(self.linear_x) < 1e-9 and abs(self.angular_z) > 1e-9


class MotionRequestAdapter:
    """Convert tracker output into bounded MotionRequest-like objects."""

    def __init__(
        self,
        request_id: str,
        source: str = "navigation_stack",
        ttl_s: float = 0.20,
    ):
        if not request_id:
            raise ValueError("request_id must not be empty")
        if ttl_s <= 0.0:
            raise ValueError("ttl_s must be positive")
        self.request_id = request_id
        self.source = source
        self.ttl_s = ttl_s
        self._sequence = 0

    def from_tracker(
        self,
        command: MotionCommand,
        status: TrackingStatus,
        timestamp_s: float,
        safety_constraints: tuple[str, ...] = (),
    ) -> MotionRequest:
        self._sequence += 1
        stop_required = status.state in {"COMPLETED", "TIMEOUT", "ABORTED"}
        linear_x = 0.0 if stop_required else command.linear_x
        angular_z = 0.0 if stop_required else command.angular_z
        if abs(linear_x) < 1e-9 and abs(angular_z) > 1e-9:
            raise ValueError("MotionRequest forbids zero-radius rotation")
        return MotionRequest(
            request_id=self.request_id,
            source=self.source,
            sequence=self._sequence,
            timestamp_s=timestamp_s,
            ttl_s=self.ttl_s,
            linear_x=linear_x,
            angular_z=angular_z,
            phase=command.phase,
            state=status.state,
            progress=status.progress,
            nearest_index=status.nearest_index,
            stop_required=stop_required,
            reason=status.reason,
            safety_constraints=safety_constraints,
        )

    def stop(
        self,
        timestamp_s: float,
        reason: str,
        safety_constraints: tuple[str, ...] = (),
    ) -> MotionRequest:
        self._sequence += 1
        return MotionRequest(
            request_id=self.request_id,
            source=self.source,
            sequence=self._sequence,
            timestamp_s=timestamp_s,
            ttl_s=self.ttl_s,
            linear_x=0.0,
            angular_z=0.0,
            phase="STOP",
            state="STOPPED",
            progress=0.0,
            nearest_index=0,
            stop_required=True,
            reason=reason,
            safety_constraints=safety_constraints,
        )


class NavigationPlanExecutor:
    """Small offline executor that emits MotionRequest objects for a plan."""

    def __init__(
        self,
        plan: NavigationPlan,
        tracker_limits: TrackerLimits,
        request_id: str,
        backend: MotionCommandBackend | None = None,
    ):
        self.plan = plan
        self.adapter = MotionRequestAdapter(request_id)
        self._static_stop_reason = self._static_stop_reason_for(plan)
        self.backend = (
            backend
            if backend is not None
            else (
                TrajectoryTrackerBackend(plan.trajectory, tracker_limits)
                if plan.trajectory
                else None
            )
        )

    def update(self, pose: Pose2D, elapsed: float) -> tuple[MotionRequest, TrackingStatus | None]:
        if self._static_stop_reason is not None:
            request = self.adapter.stop(
                elapsed,
                self._static_stop_reason,
                self.plan.safety_constraints,
            )
            return request, None
        if self.backend is None:
            request = self.adapter.stop(
                elapsed,
                self.plan.failure_reason or "NO_TRAJECTORY",
                self.plan.safety_constraints,
            )
            return request, None
        command, status = self.backend.update(pose, elapsed)
        request = self.adapter.from_tracker(
            command,
            status,
            elapsed,
            self.plan.safety_constraints,
        )
        return request, status

    @staticmethod
    def _static_stop_reason_for(plan: NavigationPlan) -> str | None:
        if plan.execution_mode == "WAIT_FOR_CLEARANCE":
            return plan.failure_reason or "WAIT_FOR_CLEARANCE"
        if plan.execution_mode == "ABORT" or plan.status == "FAILED":
            return plan.failure_reason or "NAVIGATION_ABORT"
        return None
