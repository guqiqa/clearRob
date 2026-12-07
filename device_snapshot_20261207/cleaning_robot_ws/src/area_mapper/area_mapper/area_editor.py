#!/usr/bin/env python3
"""Offline JSON area editor and simple grid splitter."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import List, Sequence, Tuple

from .geometry import close_ring, point_in_polygon


Point2D = Tuple[float, float]


def _parse_grid(value: str) -> tuple[int, int]:
    if "x" not in value:
        raise argparse.ArgumentTypeError("grid must be ROWSxCOLS")
    rows, cols = value.lower().split("x", 1)
    return int(rows), int(cols)


def _load_boundary(payload: dict) -> List[Point2D]:
    boundary = payload.get("boundary", {})
    local_xy = boundary.get("local_xy", [])
    return [(float(x), float(y)) for x, y in local_xy]


def _split_grid(boundary: Sequence[Point2D], rows: int, cols: int) -> List[dict]:
    ring = close_ring(boundary)
    xs = [p[0] for p in ring[:-1]]
    ys = [p[1] for p in ring[:-1]]
    minx, maxx = min(xs), max(xs)
    miny, maxy = min(ys), max(ys)
    dx = (maxx - minx) / cols
    dy = (maxy - miny) / rows
    sub_areas = []
    idx = 0
    for r in range(rows):
        for c in range(cols):
            x0 = minx + c * dx
            y0 = miny + r * dy
            x1 = x0 + dx
            y1 = y0 + dy
            center = ((x0 + x1) * 0.5, (y0 + y1) * 0.5)
            if point_in_polygon(center, boundary):
                sub_areas.append({
                    "area_id": f"sub_{idx}",
                    "local_xy": [[x0, y0], [x1, y0], [x1, y1], [x0, y1]],
                    "area_m2": round(abs((x1 - x0) * (y1 - y0)), 3),
                    "cleaning_passes": 1,
                    "overlap_ratio": 0.1,
                })
                idx += 1
    return sub_areas


def main() -> None:
    parser = argparse.ArgumentParser(description="RTK area JSON editor")
    parser.add_argument("input", help="input area JSON")
    parser.add_argument("--grid", type=_parse_grid, help="split into ROWSxCOLS cells")
    parser.add_argument("--out", help="output JSON file")
    parser.add_argument("--notes", default="", help="notes to write into meta.notes")
    args = parser.parse_args()

    path = Path(args.input)
    payload = json.loads(path.read_text(encoding="utf-8"))
    boundary = _load_boundary(payload)
    if not boundary:
        raise SystemExit("boundary is empty")

    if args.grid:
        rows, cols = args.grid
        payload["sub_areas"] = _split_grid(boundary, rows, cols)

    if args.notes:
        payload.setdefault("meta", {})["notes"] = args.notes

    if args.out:
        Path(args.out).write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    else:
        print(json.dumps(payload, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
