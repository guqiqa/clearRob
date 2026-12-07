"""BMD1 StereoNet depth to base_link obstacle points and odom OccupancyGrid.

This module is ROS-free (numpy only). It is the offline bridge between real
BMD1 depth snapshots and the existing local-replanning navigation stack:

    BMD1 snapshot (mono16 millimetres, /dev/shm)
      -> camera model + base_link extrinsics projection
      -> obstacle points in base_link (invalid depth discarded)
      -> odom-frame OccupancyGrid using a fresh odom pose

Safety rules:

* depth values are millimetres; values outside the configured metric range
  (and zero / saturated values) never create obstacles;
* a grid is only produced when a valid odom pose is supplied; without it the
  converter returns NO_ODOM instead of reusing a stale origin (no TF drift);
* the camera extrinsic is a required static configuration; invalid values are
  rejected instead of silently falling back to identity.

The projection maths mirrors the previously validated StereoNet helper
(D:/AIview/tools/depth_obstacle_core.py) so offline replays behave like the
on-device depth node.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import struct

import numpy as np

from .geometry import Pose2D
from .obstacle_model import FREE, OCCUPIED, OccupancyGrid


BMD1_HEADER = struct.Struct("<4sIIIQQ")
BMD1_MAGIC = b"BMD1"


@dataclass(frozen=True)
class CameraModel:
    """StereoNet right rectified camera intrinsics (validated on device)."""

    fx: float = 441.2432247
    fy: float = 206.2812076
    cx: float = 326.2711536
    cy: float = 165.3467712

    def validate(self) -> None:
        if not all(math.isfinite(v) for v in (self.fx, self.fy, self.cx, self.cy)):
            raise ValueError("camera intrinsics must be finite")
        if self.fx <= 0.0 or self.fy <= 0.0:
            raise ValueError("camera focal lengths must be positive")


@dataclass(frozen=True)
class CameraExtrinsics:
    """stereonet_rectified_right -> base_link transform (x fwd, y left, z up)."""

    x: float = 0.35
    y: float = -0.06
    z: float = 0.30
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0

    def validate(self) -> None:
        if not all(
            math.isfinite(v)
            for v in (self.x, self.y, self.z, self.roll, self.pitch, self.yaw)
        ):
            raise ValueError("camera extrinsics must be finite")


def extrinsics_from_tf_static(
    transform: dict,
    base_frame: str = "base_link",
    camera_frame: str = "stereonet_rectified_right",
) -> CameraExtrinsics:
    """Convert the recorded optical-frame TF into depth-grid extrinsics.

    The depth grid first converts ROS optical coordinates (x right, y down,
    z forward) into a base-aligned camera frame (x forward, y left, z up),
    then applies only the physical mount rotation.  Static TF contains both
    that fixed REP-103 optical rotation and the mount pitch, so remove the
    fixed rotation before extracting roll/pitch/yaw.
    """
    if not isinstance(transform, dict):
        raise ValueError("static TF must be an object")
    parent = transform.get("parent")
    child = transform.get("child")
    translation = transform.get("translation")
    rotation = transform.get("rotation")
    if not (isinstance(translation, list) and len(translation) == 3):
        raise ValueError("static TF translation must contain three values")
    if not (isinstance(rotation, list) and len(rotation) == 4):
        raise ValueError("static TF rotation must contain four values")
    t = np.asarray([float(value) for value in translation], dtype=np.float64)
    x, y, z, w = (float(value) for value in rotation)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-9:
        raise ValueError("static TF quaternion is zero")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    matrix = np.array((
        (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),
         2.0 * (x * z + y * w)),
        (2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z),
         2.0 * (y * z - x * w)),
        (2.0 * (x * z - y * w), 2.0 * (y * z + x * w),
         1.0 - 2.0 * (x * x + y * y)),
    ), dtype=np.float64)
    if parent == camera_frame and child == base_frame:
        matrix = matrix.T
        t = -(matrix @ t)
    elif parent != base_frame or child != camera_frame:
        raise ValueError(
            "static TF must connect %s and %s (got %s -> %s)"
            % (base_frame, camera_frame, parent, child))

    # optical -> (forward, left, up), matching project_depth_to_base().
    optical_to_camera = np.array(((0.0, 0.0, 1.0),
                                  (-1.0, 0.0, 0.0),
                                  (0.0, -1.0, 0.0)), dtype=np.float64)
    mount = matrix @ optical_to_camera.T
    pitch = math.asin(max(-1.0, min(1.0, -mount[2, 0])))
    roll = math.atan2(mount[2, 1], mount[2, 2])
    yaw = math.atan2(mount[1, 0], mount[0, 0])
    return CameraExtrinsics(
        x=float(t[0]), y=float(t[1]), z=float(t[2]),
        roll=float(roll), pitch=float(pitch), yaw=float(yaw))


@dataclass(frozen=True)
class DepthGridLimits:
    pixel_stride: int = 4
    min_depth_m: float = 0.30
    max_depth_m: float = 6.50
    min_obstacle_height_m: float = 0.08
    max_obstacle_height_m: float = 0.80
    angle_limit_deg: float = 70.0
    min_valid_ratio: float = 0.05
    resolution_m: float = 0.25
    grid_width: int = 48
    grid_height: int = 48
    # Point cells are already dense (pixel stride 4); the planner adds its own
    # 0.45 m inflation. Extra dilation would overstate real obstacles.
    occupied_dilation_cells: int = 0
    # Conservative local-map rule: when an observed obstacle reaches the edge
    # of the depth field of view, assume it continues outside the view for the
    # local grid. This prevents planning through space the camera never saw.
    close_fov_edge_walls: bool = True
    fov_edge_margin_deg: float = 3.0
    fov_edge_min_bearing_deg: float = 20.0

    def validate(self) -> None:
        if self.pixel_stride < 1:
            raise ValueError("pixel_stride must be positive")
        if not 0.0 < self.min_depth_m < self.max_depth_m:
            raise ValueError("depth range must satisfy 0 < min < max")
        if self.min_obstacle_height_m > self.max_obstacle_height_m:
            raise ValueError("obstacle height range is inverted")
        if not 0.0 < self.angle_limit_deg <= 90.0:
            raise ValueError("angle_limit_deg must be in (0, 90]")
        if not 0.0 <= self.min_valid_ratio <= 1.0:
            raise ValueError("min_valid_ratio must be in [0, 1]")
        if self.resolution_m <= 0.0:
            raise ValueError("resolution_m must be positive")
        if self.grid_width <= 0 or self.grid_height <= 0:
            raise ValueError("grid dimensions must be positive")
        if self.occupied_dilation_cells < 0:
            raise ValueError("occupied_dilation_cells must not be negative")
        if self.fov_edge_margin_deg < 0.0:
            raise ValueError("fov_edge_margin_deg must not be negative")
        if not 0.0 <= self.fov_edge_min_bearing_deg <= 90.0:
            raise ValueError("fov_edge_min_bearing_deg must be in [0, 90]")


@dataclass(frozen=True)
class Bmd1Frame:
    width: int
    height: int
    step: int
    stamp_ns: int
    sequence: int
    age_s: float | None
    depth_mm: np.ndarray


@dataclass(frozen=True)
class DepthPoints:
    points: np.ndarray
    sampled_pixels: int
    valid_pixels: int
    valid_ratio: float
    rejected_pixels: int = 0


@dataclass(frozen=True)
class DepthGridResult:
    ok: bool
    grid: OccupancyGrid | None
    points: np.ndarray
    occupancy: np.ndarray | None
    occupied_cells: int = 0
    free_cells: int = 0
    unknown_cells: int = 0
    points_in_grid: int = 0
    points_outside_grid: int = 0
    valid_pixels: int = 0
    valid_ratio: float = 0.0
    failure_reason: str = ""


@dataclass(frozen=True)
class DepthGuardClassification:
    state: str
    nearest_obstacle_m: float | None
    corridor_points: int
    clustered_points: int


@dataclass(frozen=True)
class TemporalGridConfig:
    """Short-lived hit/miss evidence for a rolling obstacle grid.

    This follows the same separation used by mature costmaps: sensor hits are
    accumulated briefly, misses decay them, and the planner consumes the
    filtered obstacle layer rather than a raw single frame.
    """

    hit_increment: int = 1
    miss_decrement: int = 1
    occupied_threshold: int = 2
    max_score: int = 3

    def validate(self) -> None:
        if self.hit_increment < 1 or self.miss_decrement < 1:
            raise ValueError("temporal hit/miss increments must be positive")
        if self.occupied_threshold < 1:
            raise ValueError("temporal occupied threshold must be positive")
        if self.max_score < self.occupied_threshold:
            raise ValueError("temporal max score must reach occupied threshold")


class TemporalOccupancyFilter:
    """Fuse rolling grids by world-cell hit/miss evidence."""

    def __init__(self, config: TemporalGridConfig = TemporalGridConfig()):
        config.validate()
        self.config = config
        self._scores: dict[tuple[int, int], int] = {}

    @staticmethod
    def _world_key(grid: OccupancyGrid, gx: int, gy: int) -> tuple[int, int]:
        resolution = grid.resolution_m
        x = grid.origin_x + (gx + 0.5) * resolution
        y = grid.origin_y + (gy + 0.5) * resolution
        return (int(math.floor(x / resolution)), int(math.floor(y / resolution)))

    def update(self, grid: OccupancyGrid) -> OccupancyGrid:
        occupied = {
            self._world_key(grid, index % grid.width, index // grid.width)
            for index, value in enumerate(grid.cells)
            if value == OCCUPIED
        }
        x_min = int(math.floor(grid.origin_x / grid.resolution_m)) - 1
        y_min = int(math.floor(grid.origin_y / grid.resolution_m)) - 1
        x_max = x_min + grid.width + 2
        y_max = y_min + grid.height + 2
        next_scores: dict[tuple[int, int], int] = {}
        for key, score in self._scores.items():
            if not (x_min <= key[0] <= x_max and y_min <= key[1] <= y_max):
                continue
            value = (
                min(self.config.max_score, score + self.config.hit_increment)
                if key in occupied
                else score - self.config.miss_decrement
            )
            if value > 0:
                next_scores[key] = value
        for key in occupied - self._scores.keys():
            next_scores[key] = min(self.config.max_score, self.config.hit_increment)
        self._scores = next_scores

        cells = [FREE] * (grid.width * grid.height)
        for key, score in self._scores.items():
            if score < self.config.occupied_threshold:
                continue
            x = (key[0] + 0.5) * grid.resolution_m
            y = (key[1] + 0.5) * grid.resolution_m
            gx, gy = grid.world_to_grid(x, y)
            if grid.in_bounds(gx, gy):
                cells[grid.index(gx, gy)] = OCCUPIED
        return OccupancyGrid(
            grid.resolution_m, grid.width, grid.height,
            grid.origin_x, grid.origin_y, tuple(cells),
            unknown_is_blocked=grid.unknown_is_blocked,
            timestamp_s=grid.timestamp_s,
            valid_duration_s=grid.valid_duration_s,
            obstacle_layer="temporal_depth",
            is_dynamic=True,
        )


def load_stereonet_projection_config(
    path: str | Path, *, allow_provisional: bool = False,
) -> tuple[CameraModel, CameraExtrinsics, dict]:
    """Load the traced StereoNet metadata used by the live depth bridge."""
    document = json.loads(Path(path).read_text(encoding="utf-8"))
    intrinsics = document.get("intrinsics")
    extrinsics_block = document.get("extrinsics")
    if not isinstance(intrinsics, dict) or not isinstance(extrinsics_block, dict):
        raise ValueError("StereoNet metadata is missing intrinsics/extrinsics")
    mount = extrinsics_block.get("mount")
    if not isinstance(mount, dict):
        raise ValueError("StereoNet metadata is missing extrinsics.mount")
    provisional = bool(extrinsics_block.get("provisional", True))
    if provisional and not allow_provisional:
        raise ValueError("provisional StereoNet metadata requires explicit opt-in")
    camera = CameraModel(**{name: float(intrinsics[name])
                            for name in ("fx", "fy", "cx", "cy")})
    extrinsics = CameraExtrinsics(**{name: float(mount[name])
                                     for name in ("x", "y", "z", "roll", "pitch", "yaw")})
    camera.validate()
    extrinsics.validate()
    provenance = {
        "provisional": provisional,
        "calibration_sha256": str(document.get("source_calibration_sha256", "")),
        "frame_id": str(document.get("frame_id", "")),
        "schema": str(document.get("schema", "")),
    }
    if provenance["frame_id"] != "stereonet_rectified_right":
        raise ValueError("unexpected StereoNet metadata frame_id")
    if len(provenance["calibration_sha256"]) != 64:
        raise ValueError("StereoNet metadata calibration SHA-256 is missing")
    return camera, extrinsics, provenance


def classify_depth_guard(
    points: np.ndarray,
    *,
    corridor_half_width_m: float = 0.50,
    blocked_distance_m: float = 0.70,
    slow_distance_m: float = 1.30,
    cluster_resolution_m: float = 0.10,
    min_cluster_points: int = 3,
) -> DepthGuardClassification:
    """Classify a forward safety corridor from filtered base_link points.

    A small spatial cluster is required so one isolated depth pixel cannot
    create a moving command. False positives remain conservative (slow/stop).
    """
    values = np.asarray(points, dtype=np.float32)
    if values.ndim != 2 or values.shape[1] != 3:
        raise ValueError("points must have shape Nx3")
    if corridor_half_width_m <= 0.0 or cluster_resolution_m <= 0.0:
        raise ValueError("corridor and cluster resolutions must be positive")
    if not 0.0 < blocked_distance_m < slow_distance_m:
        raise ValueError("depth guard distances must satisfy 0 < blocked < slow")
    if min_cluster_points < 1:
        raise ValueError("min_cluster_points must be positive")
    if not len(values):
        return DepthGuardClassification("CLEAR", None, 0, 0)
    finite = np.isfinite(values).all(axis=1)
    corridor = values[
        finite & (values[:, 0] > 0.0)
        & (np.abs(values[:, 1]) <= corridor_half_width_m)
    ]
    if not len(corridor):
        return DepthGuardClassification("CLEAR", None, 0, 0)
    cells = np.floor(corridor[:, :2] / cluster_resolution_m).astype(np.int64)
    _, inverse, counts = np.unique(cells, axis=0, return_inverse=True, return_counts=True)
    accepted = counts[inverse] >= min_cluster_points
    clustered = corridor[accepted]
    if not len(clustered):
        return DepthGuardClassification("CLEAR", None, int(len(corridor)), 0)
    nearest = float(np.min(clustered[:, 0]))
    state = ("BLOCKED" if nearest <= blocked_distance_m else
             "SLOW" if nearest <= slow_distance_m else "CLEAR")
    return DepthGuardClassification(
        state, nearest, int(len(corridor)), int(len(clustered)))


def read_bmd1_snapshot(
    path: str | Path,
    *,
    max_age_s: float | None = None,
    now_ns: int | None = None,
) -> Bmd1Frame:
    """Read one atomically published BMD1 snapshot.

    max_age_s is only enforced for live capture; offline replay passes None so
    recorded frames remain valid regardless of wall-clock age.
    """
    data = Path(path).read_bytes()
    if len(data) < BMD1_HEADER.size:
        raise ValueError("BMD1 snapshot is shorter than its header")
    magic, width, height, step, stamp_ns, sequence = BMD1_HEADER.unpack_from(data)
    if magic != BMD1_MAGIC:
        raise ValueError("invalid BMD1 magic")
    if width == 0 or height == 0 or step != width * 2:
        raise ValueError("invalid BMD1 dimensions or step")
    expected = BMD1_HEADER.size + step * height
    if len(data) != expected:
        raise ValueError("BMD1 payload size does not match its header")
    age_s = None
    if max_age_s is not None:
        reference_ns = time_ns() if now_ns is None else int(now_ns)
        age_s = (reference_ns - int(stamp_ns)) / 1e9
        if age_s < -0.1 or age_s > float(max_age_s):
            raise TimeoutError(f"BMD1 snapshot is stale: {age_s:.3f}s")
        age_s = max(0.0, float(age_s))
    depth = np.frombuffer(data, dtype="<u2", offset=BMD1_HEADER.size).reshape(
        height, width
    )
    return Bmd1Frame(
        width=int(width),
        height=int(height),
        step=int(step),
        stamp_ns=int(stamp_ns),
        sequence=int(sequence),
        age_s=age_s,
        depth_mm=depth.copy(),
    )


def time_ns() -> int:
    import time

    return time.time_ns()


def encode_bmd1(depth_mm: np.ndarray, sequence: int = 0, stamp_ns: int | None = None) -> bytes:
    """Encode a depth matrix as BMD1 (used by tests and offline fixtures)."""
    array = np.asarray(depth_mm)
    if array.dtype != np.uint16:
        array = array.astype("<u2")
    height, width = array.shape
    payload = array.astype("<u2", copy=False).tobytes()
    header = BMD1_HEADER.pack(
        BMD1_MAGIC, int(width), int(height), int(width) * 2,
        int(time_ns() if stamp_ns is None else stamp_ns), int(sequence),
    )
    return header + payload


def write_bmd1(path: str | Path, depth_mm: np.ndarray, sequence: int = 0,
               stamp_ns: int | None = None) -> Path:
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_bytes(encode_bmd1(depth_mm, sequence, stamp_ns))
    return target


def _rotation_matrix(extrinsics: CameraExtrinsics) -> np.ndarray:
    cr, sr = math.cos(extrinsics.roll), math.sin(extrinsics.roll)
    cp, sp = math.cos(extrinsics.pitch), math.sin(extrinsics.pitch)
    cy, sy = math.cos(extrinsics.yaw), math.sin(extrinsics.yaw)
    rx = np.array(((1, 0, 0), (0, cr, -sr), (0, sr, cr)), dtype=np.float32)
    ry = np.array(((cp, 0, sp), (0, 1, 0), (-sp, 0, cp)), dtype=np.float32)
    rz = np.array(((cy, -sy, 0), (sy, cy, 0), (0, 0, 1)), dtype=np.float32)
    return rz @ ry @ rx


def project_depth_to_base(
    depth_mm: np.ndarray,
    camera: CameraModel = CameraModel(),
    extrinsics: CameraExtrinsics = CameraExtrinsics(),
    limits: DepthGridLimits = DepthGridLimits(),
) -> DepthPoints:
    """Project millimetre depth into base_link obstacle points."""
    camera.validate()
    extrinsics.validate()
    limits.validate()
    if depth_mm.ndim != 2:
        raise ValueError("depth must be a 2D array")
    sampled = depth_mm[:: limits.pixel_stride, :: limits.pixel_stride]
    total = int(sampled.size)
    if total == 0:
        return DepthPoints(np.empty((0, 3), dtype=np.float32), 0, 0, 0.0, 0)
    metres = sampled.astype(np.float32) * 0.001
    valid = (metres >= limits.min_depth_m) & (metres <= limits.max_depth_m)
    valid_pixels = int(np.count_nonzero(valid))
    valid_ratio = valid_pixels / total
    if valid_pixels == 0:
        return DepthPoints(np.empty((0, 3), dtype=np.float32), total, 0, 0.0, total)
    rows, cols = np.nonzero(valid)
    u = cols.astype(np.float32) * limits.pixel_stride
    v = rows.astype(np.float32) * limits.pixel_stride
    depth = metres[valid]
    optical_x = (u - camera.cx) * depth / camera.fx
    optical_y = (v - camera.cy) * depth / camera.fy
    # Camera frame is forward/left/up; the depth image uses the ROS optical
    # convention (x right, y down, z forward).
    camera_points = np.column_stack((depth, -optical_x, -optical_y)).astype(np.float32)
    points = camera_points @ _rotation_matrix(extrinsics).T
    points += np.array((extrinsics.x, extrinsics.y, extrinsics.z), dtype=np.float32)
    planar = np.hypot(points[:, 0], points[:, 1])
    angle = np.arctan2(points[:, 1], points[:, 0])
    keep = (
        (points[:, 0] > 0.0)
        & (np.abs(angle) <= math.radians(limits.angle_limit_deg))
        & (points[:, 2] >= limits.min_obstacle_height_m)
        & (points[:, 2] <= limits.max_obstacle_height_m)
        & (planar >= limits.min_depth_m)
        & (planar <= limits.max_depth_m + abs(extrinsics.x))
    )
    filtered = points[keep]
    return DepthPoints(
        points=filtered,
        sampled_pixels=total,
        valid_pixels=valid_pixels,
        valid_ratio=valid_ratio,
        rejected_pixels=total - int(len(filtered)),
    )


def points_to_occupancy_grid(
    points: np.ndarray,
    pose: Pose2D,
    limits: DepthGridLimits = DepthGridLimits(),
) -> tuple[OccupancyGrid, np.ndarray, int, int, int, int]:
    """Place base_link obstacle points into a local odom-frame grid.

    The grid is a rolling local window centred on the robot pose. Observed
    obstacle points become OCCUPIED cells (dilated once); all other in-window
    cells are FREE, matching the synthetic replay map semantics used by the
    already validated local-avoidance stack. Cells outside the window are
    out-of-bounds and therefore blocked by the planner.

    Invalid depth never reaches this function (projection filters it) and a
    grid is only built for a finite odom pose, so a missing transform cannot
    shift the map.

    Returns (grid, occupancy, occupied_cells, free_cells, unknown_cells,
    points_in_grid).
    """
    limits.validate()
    if not all(math.isfinite(v) for v in (pose.x, pose.y, pose.yaw)):
        raise ValueError("odom pose must be finite")
    width, height = limits.grid_width, limits.grid_height
    resolution = limits.resolution_m
    origin_x = pose.x - width * resolution / 2.0
    origin_y = pose.y - height * resolution / 2.0
    occupancy = np.zeros((height, width), dtype=np.int8)
    points_in_grid = 0
    if len(points):
        cos_yaw, sin_yaw = math.cos(pose.yaw), math.sin(pose.yaw)
        odom_x = points[:, 0] * cos_yaw - points[:, 1] * sin_yaw + pose.x
        odom_y = points[:, 0] * sin_yaw + points[:, 1] * cos_yaw + pose.y
        gx = np.floor((odom_x - origin_x) / resolution).astype(np.int64)
        gy = np.floor((odom_y - origin_y) / resolution).astype(np.int64)
        inside = (gx >= 0) & (gx < width) & (gy >= 0) & (gy < height)
        points_in_grid = int(np.count_nonzero(inside))
        occupancy[gy[inside], gx[inside]] = OCCUPIED

    if limits.close_fov_edge_walls and len(points):
        _close_fov_edge_walls(points, pose, occupancy, limits)

    if limits.occupied_dilation_cells > 0:
        occupied = occupancy == OCCUPIED
        if np.any(occupied):
            dilated = occupied.copy()
            radius = limits.occupied_dilation_cells
            for ddx in range(-radius, radius + 1):
                for ddy in range(-radius, radius + 1):
                    if ddx == 0 and ddy == 0:
                        continue
                    shifted = np.zeros_like(occupied)
                    x_from, x_to, y_from, y_to = _shift_bounds(width, height, ddx, ddy)
                    shifted[y_from:y_to, x_from:x_to] = occupied[
                        y_from - ddy:y_to - ddy, x_from - ddx:x_to - ddx
                    ]
                    dilated |= shifted
            occupancy[dilated] = OCCUPIED

    occupied_cells = int(np.count_nonzero(occupancy == OCCUPIED))
    free_cells = int(width * height - occupied_cells)
    unknown_cells = 0
    cells = tuple(int(value) for value in occupancy.reshape(-1))
    grid = OccupancyGrid(
        resolution, width, height, origin_x, origin_y, cells,
        unknown_is_blocked=True,
    )
    return grid, occupancy, occupied_cells, free_cells, unknown_cells, points_in_grid


def _close_fov_edge_walls(
    points: np.ndarray,
    pose: Pose2D,
    occupancy: np.ndarray,
    limits: DepthGridLimits,
) -> None:
    """Extend obstacles touching the depth FOV edge to the local grid border.

    Only points whose bearing is within fov_edge_margin_deg of the maximum
    observed bearing and beyond fov_edge_min_bearing_deg are treated as a wall
    continuing outside the camera view. The extension goes laterally outward
    from that edge cell to the grid boundary.
    """
    bearings = np.arctan2(points[:, 1], points[:, 0])
    absolute = np.abs(bearings)
    max_bearing = float(absolute.max()) if len(absolute) else 0.0
    minimum = math.radians(limits.fov_edge_min_bearing_deg)
    if max_bearing <= minimum:
        return
    threshold = max(minimum, max_bearing - math.radians(limits.fov_edge_margin_deg))
    edge = absolute >= threshold
    if not np.any(edge):
        return
    width, height = limits.grid_width, limits.grid_height
    resolution = limits.resolution_m
    origin_x = pose.x - width * resolution / 2.0
    origin_y = pose.y - height * resolution / 2.0
    cos_yaw, sin_yaw = math.cos(pose.yaw), math.sin(pose.yaw)
    # Robot-left lateral unit vector in odom.
    lateral_x, lateral_y = -sin_yaw, cos_yaw
    edge_points = points[edge]
    edge_bearings = bearings[edge]
    edge_odom_x = edge_points[:, 0] * cos_yaw - edge_points[:, 1] * sin_yaw + pose.x
    edge_odom_y = edge_points[:, 0] * sin_yaw + edge_points[:, 1] * cos_yaw + pose.y
    seen: set[tuple[int, int]] = set()
    for sx, sy, bearing in zip(edge_odom_x, edge_odom_y, edge_bearings):
        sign = 1.0 if bearing >= 0.0 else -1.0
        steps = int(math.ceil(max(width, height) * resolution / resolution)) + 2
        for step in range(steps):
            x = sx + sign * lateral_x * resolution * step
            y = sy + sign * lateral_y * resolution * step
            gx = int(math.floor((x - origin_x) / resolution))
            gy = int(math.floor((y - origin_y) / resolution))
            if gx < 0 or gx >= width or gy < 0 or gy >= height:
                break
            cell = (gx, gy)
            if cell in seen:
                continue
            seen.add(cell)
            occupancy[gy, gx] = OCCUPIED


def _shift_bounds(width: int, height: int, dx: int, dy: int):
    x_from = max(0, dx)
    x_to = min(width, width + dx) if dx < 0 else width
    y_from = max(0, dy)
    y_to = min(height, height + dy) if dy < 0 else height
    return x_from, x_to, y_from, y_to


def depth_frame_to_grid(
    depth_mm: np.ndarray,
    pose: Pose2D | None,
    camera: CameraModel = CameraModel(),
    extrinsics: CameraExtrinsics = CameraExtrinsics(),
    limits: DepthGridLimits = DepthGridLimits(),
) -> DepthGridResult:
    """Full conversion used by the offline replay node and the unit tests."""
    if pose is None:
        return DepthGridResult(
            ok=False, grid=None,
            points=np.empty((0, 3), dtype=np.float32), occupancy=None,
            failure_reason="NO_ODOM",
        )
    projected = project_depth_to_base(depth_mm, camera, extrinsics, limits)
    if projected.valid_ratio < limits.min_valid_ratio:
        return DepthGridResult(
            ok=False, grid=None, points=projected.points, occupancy=None,
            valid_pixels=projected.valid_pixels,
            valid_ratio=projected.valid_ratio,
            failure_reason="DEPTH_INVALID",
        )
    (
        grid, occupancy, occupied_cells, free_cells, unknown_cells, points_in_grid,
    ) = points_to_occupancy_grid(projected.points, pose, limits)
    return DepthGridResult(
        ok=True,
        grid=grid,
        points=projected.points,
        occupancy=occupancy,
        occupied_cells=occupied_cells,
        free_cells=free_cells,
        unknown_cells=unknown_cells,
        points_in_grid=points_in_grid,
        points_outside_grid=int(len(projected.points) - points_in_grid),
        valid_pixels=projected.valid_pixels,
        valid_ratio=projected.valid_ratio,
    )


def write_mono16_png(depth_mm: np.ndarray, path: str | Path) -> Path:
    from PIL import Image

    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(np.asarray(depth_mm, dtype=np.uint16)).save(target)
    return target


def grid_to_dict(grid: OccupancyGrid, result: DepthGridResult) -> dict:
    return {
        "frame": "odom",
        "resolution_m": grid.resolution_m,
        "width": grid.width,
        "height": grid.height,
        "origin_x": grid.origin_x,
        "origin_y": grid.origin_y,
        "occupied_cells": result.occupied_cells,
        "free_cells": result.free_cells,
        "unknown_cells": result.unknown_cells,
        "points_in_grid": result.points_in_grid,
        "points_outside_grid": result.points_outside_grid,
        "valid_pixels": result.valid_pixels,
        "valid_ratio": round(result.valid_ratio, 4),
        "cells": list(grid.cells),
    }


def main(args=None) -> int:
    parser = argparse.ArgumentParser(
        description="Convert one BMD1 depth snapshot to base_link points and an odom grid",
    )
    parser.add_argument("--depth-file", type=Path, required=True)
    parser.add_argument("--output-grid", type=Path)
    parser.add_argument("--mono16-out", type=Path)
    parser.add_argument("--pose", type=float, nargs=3, metavar=("X", "Y", "YAW"),
                        default=(0.0, 0.0, 0.0))
    parser.add_argument("--pixel-stride", type=int, default=4)
    parser.add_argument("--min-depth-m", type=float, default=0.30)
    parser.add_argument("--max-depth-m", type=float, default=6.50)
    parser.add_argument("--resolution-m", type=float, default=0.25)
    parser.add_argument("--grid-width", type=int, default=48)
    parser.add_argument("--grid-height", type=int, default=48)
    parser.add_argument("--camera-fx", type=float, default=CameraModel.fx)
    parser.add_argument("--camera-fy", type=float, default=CameraModel.fy)
    parser.add_argument("--camera-cx", type=float, default=CameraModel.cx)
    parser.add_argument("--camera-cy", type=float, default=CameraModel.cy)
    parser.add_argument("--camera-x", type=float, default=CameraExtrinsics.x)
    parser.add_argument("--camera-y", type=float, default=CameraExtrinsics.y)
    parser.add_argument("--camera-z", type=float, default=CameraExtrinsics.z)
    parser.add_argument("--camera-roll", type=float, default=0.0)
    parser.add_argument("--camera-pitch", type=float, default=0.0)
    parser.add_argument("--camera-yaw", type=float, default=0.0)
    parsed = parser.parse_args(args=args)

    frame = read_bmd1_snapshot(parsed.depth_file)
    camera = CameraModel(parsed.camera_fx, parsed.camera_fy,
                         parsed.camera_cx, parsed.camera_cy)
    extrinsics = CameraExtrinsics(
        parsed.camera_x, parsed.camera_y, parsed.camera_z,
        parsed.camera_roll, parsed.camera_pitch, parsed.camera_yaw,
    )
    limits = DepthGridLimits(
        pixel_stride=parsed.pixel_stride,
        min_depth_m=parsed.min_depth_m,
        max_depth_m=parsed.max_depth_m,
        resolution_m=parsed.resolution_m,
        grid_width=parsed.grid_width,
        grid_height=parsed.grid_height,
    )
    pose = Pose2D(*parsed.pose)
    result = depth_frame_to_grid(frame.depth_mm, pose, camera, extrinsics, limits)
    print(f"frame {frame.width}x{frame.height} seq={frame.sequence} "
          f"stamp_ns={frame.stamp_ns}")
    print(f"valid_pixels={result.valid_pixels} valid_ratio={result.valid_ratio:.4f} "
          f"points={len(result.points)} occupied_cells={result.occupied_cells} "
          f"free_cells={result.free_cells} unknown_cells={result.unknown_cells} "
          f"points_in_grid={result.points_in_grid} ok={result.ok} "
          f"reason={result.failure_reason}")
    if parsed.mono16_out:
        write_mono16_png(frame.depth_mm, parsed.mono16_out)
        print(f"mono16 saved to {parsed.mono16_out}")
    if parsed.output_grid and result.grid is not None:
        import json

        parsed.output_grid.parent.mkdir(parents=True, exist_ok=True)
        parsed.output_grid.write_text(
            json.dumps(grid_to_dict(result.grid, result), indent=2),
            encoding="utf-8",
        )
        print(f"grid saved to {parsed.output_grid}")
    return 0 if result.ok else 2


if __name__ == "__main__":
    raise SystemExit(main())
