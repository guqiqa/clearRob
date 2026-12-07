"""Pure Python polygon helpers used by RTK mapping and area editing."""

from __future__ import annotations

import math
from typing import List, Sequence, Tuple

Point2D = Tuple[float, float]


def close_ring(points: Sequence[Point2D]) -> List[Point2D]:
    ring = [(float(x), float(y)) for x, y in points]
    if not ring:
        return []
    if len(ring) == 1:
        return [ring[0], ring[0]]
    if ring[0] != ring[-1]:
        ring.append(ring[0])
    return ring


def dedupe_consecutive(points: Sequence[Point2D], min_spacing: float) -> List[Point2D]:
    out: List[Point2D] = []
    for pt in points:
        p = (float(pt[0]), float(pt[1]))
        if not out or distance(out[-1], p) >= min_spacing:
            out.append(p)
    return out


def distance(a: Point2D, b: Point2D) -> float:
    return math.hypot(float(b[0]) - float(a[0]), float(b[1]) - float(a[1]))


def polygon_area(points: Sequence[Point2D]) -> float:
    pts = list(points)
    if len(pts) < 3:
        return 0.0
    area = 0.0
    for i in range(len(pts)):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % len(pts)]
        area += x1 * y2 - x2 * y1
    return 0.5 * area


def polygon_perimeter(points: Sequence[Point2D]) -> float:
    pts = list(points)
    if len(pts) < 2:
        return 0.0
    total = 0.0
    for i in range(len(pts)):
        total += distance(pts[i], pts[(i + 1) % len(pts)])
    return total


def ensure_ccw(points: Sequence[Point2D]) -> List[Point2D]:
    pts = [(float(x), float(y)) for x, y in points]
    if polygon_area(pts) < 0.0:
        pts.reverse()
    return pts


def point_in_polygon(point: Point2D, polygon: Sequence[Point2D]) -> bool:
    x, y = point
    inside = False
    pts = list(polygon)
    if len(pts) < 3:
        return False
    j = len(pts) - 1
    for i in range(len(pts)):
        xi, yi = pts[i]
        xj, yj = pts[j]
        if ((yi > y) != (yj > y)) and (
            x < (xj - xi) * (y - yi) / ((yj - yi) if abs(yj - yi) > 1e-12 else 1e-12) + xi
        ):
            inside = not inside
        j = i
    return inside


def _rdp(points: Sequence[Point2D], epsilon: float) -> List[Point2D]:
    if len(points) < 3:
        return list(points)
    start = points[0]
    end = points[-1]
    max_dist = -1.0
    index = -1
    for i in range(1, len(points) - 1):
        dist = _point_line_distance(points[i], start, end)
        if dist > max_dist:
            max_dist = dist
            index = i
    if max_dist > epsilon and index > 0:
        left = _rdp(points[: index + 1], epsilon)
        right = _rdp(points[index:], epsilon)
        return left[:-1] + right
    return [start, end]


def _point_line_distance(point: Point2D, a: Point2D, b: Point2D) -> float:
    ax, ay = a
    bx, by = b
    px, py = point
    abx = bx - ax
    aby = by - ay
    if abs(abx) < 1e-12 and abs(aby) < 1e-12:
        return math.hypot(px - ax, py - ay)
    t = ((px - ax) * abx + (py - ay) * aby) / (abx * abx + aby * aby)
    t = max(0.0, min(1.0, t))
    proj_x = ax + t * abx
    proj_y = ay + t * aby
    return math.hypot(px - proj_x, py - proj_y)


def simplify_closed_ring(points: Sequence[Point2D], tolerance: float) -> List[Point2D]:
    ring = close_ring(points)
    if len(ring) <= 4:
        return ring
    open_ring = ring[:-1]
    simplified = _rdp(open_ring + [open_ring[0]], tolerance)
    if simplified and simplified[0] == simplified[-1]:
        simplified = simplified[:-1]
    return close_ring(simplified)
