"""ROS-free 2D occupancy grid used by direct navigation."""

from __future__ import annotations

from dataclasses import dataclass, replace
import math
from typing import Iterable

from .geometry import Pose2D, TrajectoryPoint, distance


FREE = 0
OCCUPIED = 1
UNKNOWN = -1


class OccupancyGridError(ValueError):
    """Raised when a grid or coordinate request is invalid."""


@dataclass(frozen=True)
class OccupancyGrid:
    resolution_m: float
    width: int
    height: int
    origin_x: float
    origin_y: float
    cells: tuple[int, ...]
    unknown_is_blocked: bool = True
    timestamp_s: float = 0.0
    valid_duration_s: float | None = None
    obstacle_layer: str = "static"
    is_dynamic: bool = False

    def __post_init__(self) -> None:
        if self.resolution_m <= 0.0:
            raise OccupancyGridError("resolution_m must be positive")
        if self.width <= 0 or self.height <= 0:
            raise OccupancyGridError("width and height must be positive")
        if len(self.cells) != self.width * self.height:
            raise OccupancyGridError("cells length does not match dimensions")
        invalid = [
            value for value in self.cells
            if value not in (FREE, OCCUPIED, UNKNOWN)
        ]
        if invalid:
            raise OccupancyGridError("cells must contain FREE, OCCUPIED or UNKNOWN")

    @classmethod
    def empty(
        cls,
        width: int,
        height: int,
        resolution_m: float,
        origin_x: float = 0.0,
        origin_y: float = 0.0,
        unknown_is_blocked: bool = True,
    ) -> "OccupancyGrid":
        return cls(
            resolution_m=resolution_m,
            width=width,
            height=height,
            origin_x=origin_x,
            origin_y=origin_y,
            cells=(FREE,) * (width * height),
            unknown_is_blocked=unknown_is_blocked,
        )

    def index(self, gx: int, gy: int) -> int:
        if not self.in_bounds(gx, gy):
            raise OccupancyGridError("grid coordinate is out of bounds")
        return gy * self.width + gx

    def in_bounds(self, gx: int, gy: int) -> bool:
        return 0 <= gx < self.width and 0 <= gy < self.height

    def get_cell(self, gx: int, gy: int) -> int:
        if not self.in_bounds(gx, gy):
            return OCCUPIED if self.unknown_is_blocked else UNKNOWN
        return self.cells[self.index(gx, gy)]

    def with_cells(self, updates: Iterable[tuple[int, int, int]]) -> "OccupancyGrid":
        cells = list(self.cells)
        for gx, gy, value in updates:
            if value not in (FREE, OCCUPIED, UNKNOWN):
                raise OccupancyGridError("cell update has invalid value")
            cells[self.index(gx, gy)] = value
        return replace(self, cells=tuple(cells))

    def world_to_grid(self, x: float, y: float) -> tuple[int, int]:
        return (
            int(math.floor((x - self.origin_x) / self.resolution_m)),
            int(math.floor((y - self.origin_y) / self.resolution_m)),
        )

    def grid_to_world(self, gx: int, gy: int) -> Pose2D:
        if not self.in_bounds(gx, gy):
            raise OccupancyGridError("grid coordinate is out of bounds")
        return Pose2D(
            self.origin_x + (gx + 0.5) * self.resolution_m,
            self.origin_y + (gy + 0.5) * self.resolution_m,
            0.0,
        )

    def is_passable_cell(self, gx: int, gy: int) -> bool:
        if not self.in_bounds(gx, gy):
            return False
        value = self.get_cell(gx, gy)
        if value == OCCUPIED:
            return False
        if value == UNKNOWN and self.unknown_is_blocked:
            return False
        return True

    def is_passable_world(self, x: float, y: float) -> bool:
        return self.is_passable_cell(*self.world_to_grid(x, y))

    def clearance_cells(self, gx: int, gy: int, max_radius_cells: int = 20) -> int:
        if not self.is_passable_cell(gx, gy):
            return 0
        return _clearance_map(self, max_radius_cells)[self.index(gx, gy)]

    def inflate(self, radius_m: float) -> "OccupancyGrid":
        if radius_m < 0.0:
            raise OccupancyGridError("inflation radius must not be negative")
        radius_cells = int(math.ceil(radius_m / self.resolution_m))
        if radius_cells == 0:
            return self

        blocked: set[tuple[int, int]] = set()
        for gy in range(self.height):
            for gx in range(self.width):
                value = self.get_cell(gx, gy)
                if value == OCCUPIED or (value == UNKNOWN and self.unknown_is_blocked):
                    for yy in range(gy - radius_cells, gy + radius_cells + 1):
                        for xx in range(gx - radius_cells, gx + radius_cells + 1):
                            if self.in_bounds(xx, yy) and math.hypot(xx - gx, yy - gy) <= radius_cells:
                                blocked.add((xx, yy))

        cells = list(self.cells)
        for gx, gy in blocked:
            cells[self.index(gx, gy)] = OCCUPIED
        return replace(self, cells=tuple(cells))

    def line_is_free(self, a: Pose2D, b: Pose2D, step_m: float | None = None) -> bool:
        """True when the sampled segment stays on passable cells.

        The sample step defaults to 2% of a grid cell (5 cm at 0.25 m cells),
        which is fine enough that an inflated corner cell cannot be skipped
        between samples.
        """
        step = step_m if step_m is not None else self.resolution_m * 0.02
        count = max(1, int(math.ceil(distance(a, b) / max(step, 1e-6))))
        for index in range(count + 1):
            ratio = index / count
            x = a.x + (b.x - a.x) * ratio
            y = a.y + (b.y - a.y) * ratio
            if not self.is_passable_world(x, y):
                return False
        return True

    def trajectory_is_free(self, trajectory: Iterable[TrajectoryPoint]) -> bool:
        return all(
            self.is_passable_world(point.pose.x, point.pose.y)
            for point in trajectory
        )

# Cache of chamfer distance-transform clearance fields. The A* planner asks for
# clearance on every expanded neighbour; recomputing the naive O(r^2) scan was
# the dominant planning cost. The cache is keyed by object identity and holds a
# reference to the grid so ids cannot be recycled while an entry is alive.
_CLEARANCE_CACHE: "dict[int, tuple[OccupancyGrid, int, tuple[int, ...]]]" = {}
_CLEARANCE_CACHE_LIMIT = 32


def _clearance_map(grid: "OccupancyGrid", max_radius_cells: int) -> tuple[int, ...]:
    """Return per-cell clearance in whole cells, capped at max_radius_cells.

    Uses a two-pass chamfer distance transform. Values match the previous
    Euclidean scan closely enough for path cost ranking (ceiling of the
    distance in cells) while staying O(width * height) per grid instead of
    O(width * height * radius^2) per query.
    """
    if max_radius_cells <= 0:
        return (0,) * (grid.width * grid.height)
    cached = _CLEARANCE_CACHE.get(id(grid))
    if cached is not None and cached[0] is grid and cached[1] == max_radius_cells:
        return cached[2]

    width, height = grid.width, grid.height
    diagonal = math.sqrt(2.0)
    infinity = float("inf")
    distance = [0.0] * (width * height)
    for gy in range(height):
        row = gy * width
        for gx in range(width):
            index = row + gx
            distance[index] = (
                infinity if grid.is_passable_cell(gx, gy) else 0.0
            )

    for gy in range(height):
        row = gy * width
        for gx in range(width):
            index = row + gx
            if distance[index] == 0.0:
                continue
            best = distance[index]
            if gx > 0:
                best = min(best, distance[index - 1] + 1.0)
            if gy > 0:
                best = min(best, distance[index - width] + 1.0)
                if gx > 0:
                    best = min(best, distance[index - width - 1] + diagonal)
                if gx + 1 < width:
                    best = min(best, distance[index - width + 1] + diagonal)
            distance[index] = best

    for gy in range(height - 1, -1, -1):
        row = gy * width
        for gx in range(width - 1, -1, -1):
            index = row + gx
            if distance[index] == 0.0:
                continue
            best = distance[index]
            if gx + 1 < width:
                best = min(best, distance[index + 1] + 1.0)
            if gy + 1 < height:
                best = min(best, distance[index + width] + 1.0)
                if gx + 1 < width:
                    best = min(best, distance[index + width + 1] + diagonal)
                if gx > 0:
                    best = min(best, distance[index + width - 1] + diagonal)
            distance[index] = best

    values = tuple(
        0 if not grid.is_passable_cell(gx, gy)
        else min(max_radius_cells, int(math.ceil(min(distance[gy * width + gx], float(max_radius_cells)))))
        for gy in range(height)
        for gx in range(width)
    )
    if len(_CLEARANCE_CACHE) >= _CLEARANCE_CACHE_LIMIT:
        _CLEARANCE_CACHE.clear()
    _CLEARANCE_CACHE[id(grid)] = (grid, max_radius_cells, values)
    return values