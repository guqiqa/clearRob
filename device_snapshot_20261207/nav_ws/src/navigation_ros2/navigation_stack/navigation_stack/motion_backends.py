"""Motion-command backend contracts for navigation execution.

The current backend wraps TrajectoryTracker.  A future adapter can wrap an
external speed controller as long as it returns the same MotionCommand and
TrackingStatus pair.
"""

from __future__ import annotations

from typing import Protocol, runtime_checkable

from .geometry import Pose2D, TrajectoryPoint
from .tracker import MotionCommand, TrackerLimits, TrackingStatus, TrajectoryTracker


@runtime_checkable
class MotionCommandBackend(Protocol):
    """Common ROS-free contract for trajectory or speed-control backends."""

    def update(self, pose: Pose2D, elapsed: float) -> tuple[MotionCommand, TrackingStatus]:
        """Return the next bounded motion command and tracking state."""


class TrajectoryTrackerBackend:
    """Default backend that preserves the existing TrajectoryTracker behavior."""

    def __init__(
        self,
        trajectory: list[TrajectoryPoint] | tuple[TrajectoryPoint, ...],
        limits: TrackerLimits,
    ):
        self.tracker = TrajectoryTracker(list(trajectory), limits)

    def update(self, pose: Pose2D, elapsed: float) -> tuple[MotionCommand, TrackingStatus]:
        return self.tracker.update(pose, elapsed)


class ExternalSpeedControllerBackend:
    """Adapter shell for a future externally supplied speed controller.

    The external controller must expose an ``update(pose, elapsed)`` method
    that returns ``(MotionCommand, TrackingStatus)``.  Keeping this adapter
    narrow lets the chassis team's controller be reused later without changing
    the navigation-to-safety handoff.
    """

    def __init__(self, controller):
        if not hasattr(controller, "update"):
            raise TypeError("external speed controller must provide update()")
        self.controller = controller

    def update(self, pose: Pose2D, elapsed: float) -> tuple[MotionCommand, TrackingStatus]:
        result = self.controller.update(pose, elapsed)
        if not isinstance(result, tuple) or len(result) != 2:
            raise TypeError(
                "external speed controller update() must return "
                "(MotionCommand, TrackingStatus)"
            )
        command, status = result
        if not isinstance(command, MotionCommand):
            raise TypeError("external speed controller must return MotionCommand")
        if not isinstance(status, TrackingStatus):
            raise TypeError("external speed controller must return TrackingStatus")
        return command, status
