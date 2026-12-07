"""JSON and ROS message helpers for RTK area maps."""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import List, Sequence

from geometry_msgs.msg import Point32, Polygon
from std_msgs.msg import Header
from cleaning_robot_interfaces.msg import TaskArea

from .coords import LocalProjection
from .geometry import close_ring, polygon_area, polygon_perimeter


Point2D = tuple[float, float]


@dataclass
class AreaPolygon:
    area_id: str
    local_xy: List[Point2D]
    wgs84: List[tuple[float, float]]
    area_m2: float
    perimeter_m: float
    cleaning_passes: int = 1
    overlap_ratio: float = 0.1


def _polygon_to_msg(points: Sequence[Point2D]) -> Polygon:
    poly = Polygon()
    poly.points = [Point32(x=float(x), y=float(y), z=0.0) for x, y in points]
    return poly


def build_task_area_msg(
    area_id: str,
    boundary_xy: Sequence[Point2D],
    frame_id: str = "map",
    cleaning_passes: int = 1,
    overlap_ratio: float = 0.1,
) -> TaskArea:
    msg = TaskArea()
    msg.header = Header()
    msg.header.frame_id = frame_id
    msg.area_id = area_id
    msg.boundary = _polygon_to_msg(boundary_xy)
    msg.cleaning_passes = int(max(1, cleaning_passes))
    msg.overlap_ratio = float(max(0.0, overlap_ratio))
    return msg


def _ring_to_local_and_wgs84(
    projection: LocalProjection,
    ring_xy: Sequence[Point2D],
) -> tuple[List[List[float]], List[List[float]]]:
    ring = close_ring(ring_xy)
    if len(ring) > 1 and ring[0] == ring[-1]:
        ring = ring[:-1]
    local_xy = [[float(x), float(y)] for x, y in ring]
    wgs84 = []
    for x, y in ring:
        geo = projection.inverse(x, y)
        wgs84.append([float(geo.lat), float(geo.lon)])
    return local_xy, wgs84


def _subarea_dict(
    projection: LocalProjection,
    area_id: str,
    ring_xy: Sequence[Point2D],
    cleaning_passes: int = 1,
    overlap_ratio: float = 0.1,
) -> dict:
    local_xy, wgs84 = _ring_to_local_and_wgs84(projection, ring_xy)
    area = abs(polygon_area(ring_xy))
    perim = polygon_perimeter(ring_xy)
    return {
        "area_id": area_id,
        "local_xy": local_xy,
        "wgs84": wgs84,
        "area_m2": round(area, 3),
        "perimeter_m": round(perim, 3),
        "cleaning_passes": int(max(1, cleaning_passes)),
        "overlap_ratio": float(max(0.0, overlap_ratio)),
    }


def build_area_map_dict(
    map_id: str,
    projection: LocalProjection,
    boundary_xy: Sequence[Point2D],
    no_go_polygons: Sequence[Sequence[Point2D]] | None = None,
    sub_areas: Sequence[tuple[str, Sequence[Point2D], int, float]] | None = None,
    quality_gate: int = 4,
    mean_hdop: float | None = None,
    notes: str = "",
) -> dict:
    boundary = close_ring(boundary_xy)
    if len(boundary) > 1 and boundary[0] == boundary[-1]:
        boundary = boundary[:-1]
    boundary_local, boundary_wgs84 = _ring_to_local_and_wgs84(projection, boundary)
    payload = {
        "schema_version": 1,
        "map_id": map_id,
        "frame": "map",
        "crs": projection.to_dict(),
        "boundary": {
            "local_xy": boundary_local,
            "wgs84": boundary_wgs84,
            "area_m2": round(abs(polygon_area(boundary)), 3),
            "perimeter_m": round(polygon_perimeter(boundary), 3),
            "vertices": len(boundary_local),
            "closed": True,
        },
        "sub_areas": [],
        "no_go": [],
        "meta": {
            "quality_gate": int(quality_gate),
            "mean_hdop": None if mean_hdop is None else float(mean_hdop),
            "notes": notes,
        },
    }
    if no_go_polygons:
        for idx, ring in enumerate(no_go_polygons):
            payload["no_go"].append(
                _subarea_dict(projection, f"ng_{idx}", ring)
            )
    if sub_areas:
        for area_id, ring, passes, overlap in sub_areas:
            payload["sub_areas"].append(
                _subarea_dict(projection, area_id, ring, passes, overlap)
            )
    return payload


def save_area_map(path: str | Path, payload: dict) -> Path:
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    return target


def load_area_map(path: str | Path) -> dict:
    return json.loads(Path(path).read_text(encoding="utf-8"))
