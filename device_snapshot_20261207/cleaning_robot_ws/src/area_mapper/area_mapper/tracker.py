"""Area collection state machine for RTK boundary and no-go capture."""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Tuple

from .geometry import distance, simplify_closed_ring

Point2D = Tuple[float, float]


@dataclass
class FeedResult:
    accepted: bool
    closed: bool = False
    reason: str = ""


class AreaTracker:
    def __init__(
        self,
        quality_gate: int = 4,
        max_covariance: float = 1.0,
        min_vertex_spacing_m: float = 0.05,
        loop_close_radius_m: float = 0.25,
        simplify_tolerance_m: float = 0.10,
        min_boundary_points: int = 4,
    ) -> None:
        self.quality_gate = int(quality_gate)
        self.max_covariance = float(max_covariance)
        self.min_vertex_spacing_m = float(min_vertex_spacing_m)
        self.loop_close_radius_m = float(loop_close_radius_m)
        self.simplify_tolerance_m = float(simplify_tolerance_m)
        self.min_boundary_points = int(min_boundary_points)

        self.boundary: List[Point2D] = []
        self.no_go: List[List[Point2D]] = []
        self._current_mode: Optional[str] = None
        self._current_points: List[Point2D] = []
        self._current_closed: bool = False

    @property
    def current_mode(self) -> Optional[str]:
        return self._current_mode

    def reset(self) -> None:
        self.boundary = []
        self.no_go = []
        self._current_mode = None
        self._current_points = []
        self._current_closed = False

    def discard_current(self) -> None:
        self._current_mode = None
        self._current_points = []
        self._current_closed = False

    def start_boundary(self) -> None:
        self._current_mode = "boundary"
        self._current_points = []
        self._current_closed = False

    def start_no_go(self) -> None:
        self._current_mode = "no_go"
        self._current_points = []
        self._current_closed = False

    def stop_record(self) -> FeedResult:
        if not self._current_mode:
            return FeedResult(False, reason="idle")
        result = self._finalize_current()
        self.discard_current()
        return result

    def feed_local_point(
        self,
        x: float,
        y: float,
        quality: int,
        covariance: float,
    ) -> FeedResult:
        if not self._current_mode:
            return FeedResult(False, reason="idle")
        if quality != self.quality_gate:
            return FeedResult(False, reason=f"quality!={self.quality_gate}")
        if covariance > self.max_covariance:
            return FeedResult(False, reason="covariance")

        point = (float(x), float(y))
        if self._current_points and distance(self._current_points[-1], point) < self.min_vertex_spacing_m:
            return FeedResult(False, reason="duplicate")

        if self._current_points:
            start = self._current_points[0]
            if (
                self._current_mode == "boundary"
                and len(self._current_points) >= self.min_boundary_points
                and distance(start, point) <= self.loop_close_radius_m
            ):
                self._current_points.append(start)
                result = self._finalize_current()
                self.discard_current()
                return FeedResult(True, closed=True, reason=result.reason)

        self._current_points.append(point)
        return FeedResult(True, reason="accepted")

    def _finalize_current(self) -> FeedResult:
        if len(self._current_points) < self.min_boundary_points:
            return FeedResult(False, reason="too_few_points")
        ring = simplify_closed_ring(self._current_points, self.simplify_tolerance_m)
        if self._current_mode == "boundary":
            self.boundary = ring[:-1] if len(ring) > 1 and ring[0] == ring[-1] else ring
        elif self._current_mode == "no_go":
            ring_xy = ring[:-1] if len(ring) > 1 and ring[0] == ring[-1] else ring
            self.no_go.append(ring_xy)
        return FeedResult(True, closed=True, reason="closed")

    def has_boundary(self) -> bool:
        return len(self.boundary) >= self.min_boundary_points

    def boundary_points(self) -> List[Point2D]:
        return list(self.boundary)

    def no_go_polygons(self) -> List[List[Point2D]]:
        return [list(poly) for poly in self.no_go]
