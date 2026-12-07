"""Grid A* planner for direct navigation."""

from __future__ import annotations

from dataclasses import dataclass
import heapq
import math

from .geometry import Pose2D
from .obstacle_model import OccupancyGrid


@dataclass(frozen=True)
class PlannerLimits:
    robot_radius_m: float = 0.35
    safety_margin_m: float = 0.10
    clearance_weight: float = 0.20
    max_expanded_nodes: int = 20000

    def validate(self) -> None:
        if self.robot_radius_m < 0.0:
            raise ValueError("robot_radius_m must not be negative")
        if self.safety_margin_m < 0.0:
            raise ValueError("safety_margin_m must not be negative")
        if self.clearance_weight < 0.0:
            raise ValueError("clearance_weight must not be negative")
        if self.max_expanded_nodes <= 0:
            raise ValueError("max_expanded_nodes must be positive")


@dataclass(frozen=True)
class PlannedPath:
    points: tuple[Pose2D, ...]
    cost: float
    expanded_nodes: int
    clearance_min_m: float
    planning_status: str
    failure_reason: str = ""

    @property
    def ok(self) -> bool:
        return self.planning_status == "OK"


# Mirrors the avoidance selector's 1e-3 total-cost tie tolerance.
_TIE_COST_TOLERANCE_M = 1e-3

_NEIGHBORS = (
    (-1, 0, 1.0),
    (1, 0, 1.0),
    (0, -1, 1.0),
    (0, 1, 1.0),
    (-1, -1, math.sqrt(2.0)),
    (-1, 1, math.sqrt(2.0)),
    (1, -1, math.sqrt(2.0)),
    (1, 1, math.sqrt(2.0)),
)


def plan(
    grid: OccupancyGrid,
    start: Pose2D,
    goal: Pose2D,
    constraints: PlannerLimits,
    side_preference: int = 0,
) -> PlannedPath:
    """Plan an A* path, optionally with a deterministic left/right tie-break.

    side_preference is +1 for the robot's left, -1 for its right and 0 to keep
    the original expansion order. It only reorders expansions whose f-score is
    within the tie tolerance, so path cost stays essentially optimal while
    equal-cost left/right channels resolve deterministically.
    """
    constraints.validate()
    inflated = grid.inflate(constraints.robot_radius_m + constraints.safety_margin_m)
    start_cell = inflated.world_to_grid(start.x, start.y)
    goal_cell = inflated.world_to_grid(goal.x, goal.y)

    if not inflated.is_passable_cell(*start_cell):
        return _failed("START_BLOCKED")
    if not inflated.is_passable_cell(*goal_cell):
        return _failed("GOAL_BLOCKED")

    prefer_left = 1 if side_preference > 0 else -1 if side_preference < 0 else 0
    tie_quantum_cells = _TIE_COST_TOLERANCE_M / grid.resolution_m
    open_heap: list[tuple] = []
    counter = 0
    _push(open_heap, 0.0, counter, start_cell, start_cell, goal_cell,
          prefer_left, tie_quantum_cells)
    came_from: dict[tuple[int, int], tuple[int, int]] = {}
    g_score = {start_cell: 0.0}
    expanded = 0

    while open_heap:
        current = _pop(open_heap)
        if current == goal_cell:
            cells = _reconstruct(came_from, current)
            points = tuple(_cell_pose(inflated, cell, start, goal, index, len(cells)) for index, cell in enumerate(cells))
            return PlannedPath(
                points=points,
                cost=g_score[current] * inflated.resolution_m,
                expanded_nodes=expanded,
                clearance_min_m=_min_clearance(inflated, cells),
                planning_status="OK",
            )

        expanded += 1
        if expanded > constraints.max_expanded_nodes:
            return _failed("EXPANSION_LIMIT", expanded)

        for dx, dy, step_cost in _NEIGHBORS:
            nx, ny = current[0] + dx, current[1] + dy
            if not _can_enter(inflated, current, nx, ny):
                continue
            neighbor = (nx, ny)
            clearance = inflated.clearance_cells(nx, ny)
            clearance_penalty = (
                constraints.clearance_weight / max(clearance, 1)
                if constraints.clearance_weight
                else 0.0
            )
            tentative = g_score[current] + step_cost + clearance_penalty
            if tentative >= g_score.get(neighbor, float("inf")):
                continue
            came_from[neighbor] = current
            g_score[neighbor] = tentative
            counter += 1
            f_score = tentative + _heuristic(neighbor, goal_cell)
            _push(open_heap, f_score, counter, neighbor, start_cell, goal_cell,
                  prefer_left, tie_quantum_cells)

    return _failed("NO_PATH", expanded)


def _failed(reason: str, expanded: int = 0) -> PlannedPath:
    return PlannedPath(
        points=(),
        cost=float("inf"),
        expanded_nodes=expanded,
        clearance_min_m=0.0,
        planning_status="FAILED",
        failure_reason=reason,
    )


def _heuristic(a: tuple[int, int], b: tuple[int, int]) -> float:
    return math.hypot(b[0] - a[0], b[1] - a[1])


def _push(
    heap: list[tuple],
    f_score: float,
    counter: int,
    cell: tuple[int, int],
    start_cell: tuple[int, int],
    goal_cell: tuple[int, int],
    prefer_left: int,
    tie_quantum_cells: float,
) -> None:
    if prefer_left == 0:
        heapq.heappush(heap, (f_score, counter, cell))
        return
    # Bucket near-equal f-scores using the documented 1e-3 cost tolerance so
    # mirror-image channels resolve by side instead of expansion order.
    bucket = int(math.floor(f_score / tie_quantum_cells + 1e-9))
    lateral = _left_coordinate(cell, start_cell, goal_cell)
    heapq.heappush(heap, (bucket, -prefer_left * lateral, counter, cell))


def _pop(heap: list[tuple]) -> tuple[int, int]:
    item = heap[0]
    if len(item) == 3:
        _, _, cell = heapq.heappop(heap)
        return cell
    _, _, _, cell = heapq.heappop(heap)
    return cell


def _left_coordinate(
    cell: tuple[int, int],
    start_cell: tuple[int, int],
    goal_cell: tuple[int, int],
) -> float:
    """Signed lateral cell offset of cell from the start->goal direction.

    Positive means the robot's left when its initial heading points at the
    goal (for heading 0 rad this is odom +Y).
    """
    dx = goal_cell[0] - start_cell[0]
    dy = goal_cell[1] - start_cell[1]
    if dx == 0 and dy == 0:
        return 0.0
    return -dy * (cell[0] - start_cell[0]) + dx * (cell[1] - start_cell[1])


def _can_enter(grid: OccupancyGrid, current: tuple[int, int], nx: int, ny: int) -> bool:
    if not grid.is_passable_cell(nx, ny):
        return False
    dx = nx - current[0]
    dy = ny - current[1]
    if abs(dx) == 1 and abs(dy) == 1:
        if not grid.is_passable_cell(current[0] + dx, current[1]):
            return False
        if not grid.is_passable_cell(current[0], current[1] + dy):
            return False
    return True


def _reconstruct(
    came_from: dict[tuple[int, int], tuple[int, int]],
    current: tuple[int, int],
) -> list[tuple[int, int]]:
    cells = [current]
    while current in came_from:
        current = came_from[current]
        cells.append(current)
    cells.reverse()
    return cells


def _cell_pose(
    grid: OccupancyGrid,
    cell: tuple[int, int],
    start: Pose2D,
    goal: Pose2D,
    index: int,
    total: int,
) -> Pose2D:
    if index == 0:
        return start
    if index == total - 1:
        return goal
    return grid.grid_to_world(*cell)


def _min_clearance(grid: OccupancyGrid, cells: list[tuple[int, int]]) -> float:
    if not cells:
        return 0.0
    return min(grid.clearance_cells(gx, gy) for gx, gy in cells) * grid.resolution_m