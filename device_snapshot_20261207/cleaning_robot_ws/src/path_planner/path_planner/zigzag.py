#!/usr/bin/env python3
"""Pure Python boustrophedon (zigzag) coverage path generator."""

from __future__ import annotations

import math

# Default sweep spacing = cleaning head width on the real robot (meters)
DEFAULT_SWEEP_SPACING = 0.6


def _close_ring(points):
    ring = [(float(x), float(y)) for x, y in points]
    if not ring:
        return []
    if ring[0] != ring[-1]:
        ring.append(ring[0])
    return ring


def _bounds(points):
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    return min(xs), min(ys), max(xs), max(ys)


def _polygon_area(points):
    area = 0.0
    for i in range(len(points)):
        x1, y1 = points[i]
        x2, y2 = points[(i + 1) % len(points)]
        area += x1 * y2 - x2 * y1
    return 0.5 * area


def _ensure_ccw(points):
    pts = list(points)
    if _polygon_area(pts) < 0.0:
        pts.reverse()
    return pts


def _horizontal_intersections(points, y):
    xs = []
    ring = _close_ring(points)
    for i in range(len(ring) - 1):
        x1, y1 = ring[i]
        x2, y2 = ring[i + 1]
        if abs(y2 - y1) < 1e-12:
            continue
        lo = min(y1, y2)
        hi = max(y1, y2)
        if not (lo <= y < hi):
            continue
        t = (y - y1) / (y2 - y1)
        xs.append(x1 + t * (x2 - x1))
    xs.sort()
    return xs


def generate_zigzag_path(polygon_coords, robot_x, sweep_spacing=DEFAULT_SWEEP_SPACING,
                         start_from_top=False):
    """Generate boustrophedon waypoints covering a polygon zone."""
    poly = _ensure_ccw(polygon_coords)
    if len(poly) < 3:
        return []

    minx, miny, maxx, maxy = _bounds(poly)
    waypoints = []

    if not start_from_top:
        y = miny + sweep_spacing / 2.0
        step = sweep_spacing
        condition = lambda cur: cur < maxy
    else:
        y = maxy - sweep_spacing / 2.0
        step = -sweep_spacing
        condition = lambda cur: cur > miny

    left_to_right = abs(robot_x - minx) <= abs(robot_x - maxx)

    while condition(y):
        xs = _horizontal_intersections(poly, y)
        if len(xs) >= 2:
            for i in range(0, len(xs) - 1, 2):
                p_left = (xs[i], y)
                p_right = (xs[i + 1], y)
                if left_to_right:
                    waypoints.extend([p_left, p_right])
                else:
                    waypoints.extend([p_right, p_left])
                left_to_right = not left_to_right
        y += step
    return waypoints


def get_yaw_deg(p_current, p_next):
    """Heading (degrees) from p_current toward p_next."""
    return math.degrees(math.atan2(p_next[1] - p_current[1],
                                   p_next[0] - p_current[0]))


def distance(p1, p2):
    """Euclidean distance between two (x, y) points."""
    return math.hypot(p2[0] - p1[0], p2[1] - p1[1])


def smart_sweep_direction(zone, robot_y):
    """Pick sweep direction (from_top vs from_bottom) by robot's Y."""
    poly = _ensure_ccw(zone)
    if len(poly) < 3:
        return False
    _, miny, _, maxy = _bounds(poly)
    return abs(robot_y - maxy) < abs(robot_y - miny)


__all__ = [
    "DEFAULT_SWEEP_SPACING",
    "generate_zigzag_path",
    "get_yaw_deg",
    "distance",
    "smart_sweep_direction",
]
