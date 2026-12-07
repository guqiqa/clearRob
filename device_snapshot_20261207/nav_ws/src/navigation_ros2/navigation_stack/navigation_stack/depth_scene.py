"""Offline BMD1 capture format and deterministic depth-scene fixture.

This module is ROS-free (numpy only). It defines:

* the replay timeline shared by the real-depth avoidance replay;
* a simple axis-aligned box ray-caster that renders realistic mono16 depth
  images for an offline BMD1 capture fixture;
* the capture directory format (meta.json + frames/*.bin + per-frame odom and
  TF metadata) consumed by the offline replay and produced by the on-device
  capture tool.

The fixture is only a way to exercise the exact real-depth format, projection
and odom handling offline. A device capture uses the same directory format.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
import time

import numpy as np

from .depth_grid import (
    BMD1_HEADER,
    BMD1_MAGIC,
    CameraExtrinsics,
    CameraModel,
    encode_bmd1,
)


CAPTURE_FORMAT = "bmd1_capture_v1"

PHASE_CLEAR = "CLEAR"
PHASE_CENTRAL_OBSTACLE = "CENTRAL_OBSTACLE"
PHASE_LEFT_CLOSED = "LEFT_CLOSED"
PHASE_BOTH_CLOSED = "BOTH_CLOSED"
PHASE_RIGHT_REOPENED = "RIGHT_REOPENED"

REPLAY_PHASES = (
    (0.0, 3.0, PHASE_CLEAR),
    (3.0, 8.0, PHASE_CENTRAL_OBSTACLE),
    (8.0, 12.0, PHASE_LEFT_CLOSED),
    (12.0, 15.0, PHASE_BOTH_CLOSED),
    (15.0, float("inf"), PHASE_RIGHT_REOPENED),
)


def phase_for_elapsed(elapsed_s: float) -> str:
    if elapsed_s < 0.0:
        raise ValueError("elapsed_s must not be negative")
    for start_s, end_s, phase in REPLAY_PHASES:
        if start_s <= elapsed_s < end_s:
            return phase
    return PHASE_RIGHT_REOPENED


def phase_window(phase: str) -> tuple[float, float]:
    for start_s, end_s, name in REPLAY_PHASES:
        if name == phase:
            return start_s, end_s
    raise ValueError(f"unknown phase: {phase}")


@dataclass(frozen=True)
class AxisAlignedBox:
    """Obstacle box in base_link coordinates (x forward, y left, z up)."""

    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_min: float
    z_max: float

    def validate(self) -> None:
        if not self.x_min < self.x_max or not self.y_min < self.y_max:
            raise ValueError("box x/y ranges must be increasing")
        if not self.z_min < self.z_max:
            raise ValueError("box z range must be increasing")


# Corridor geometry matching the already validated synthetic avoidance replay,
# encoded as physical boxes so the same scenario can be rendered through the
# real BMD1 camera model.
UPPER_WALL = AxisAlignedBox(-2.0, 7.0, 2.00, 2.25, 0.0, 1.20)
LOWER_WALL = AxisAlignedBox(-2.0, 7.0, -2.25, -2.00, 0.0, 1.20)
FAR_WALL = AxisAlignedBox(6.40, 6.60, -2.50, 2.50, 0.0, 2.00)
FLOOR = AxisAlignedBox(-2.0, 6.60, -2.50, 2.50, -0.20, -0.05)
CEILING = AxisAlignedBox(-2.0, 6.60, -2.50, 2.50, 1.20, 1.40)
CENTRAL_BOX = AxisAlignedBox(2.50, 3.50, -0.25, 0.25, 0.0, 0.80)
LEFT_CLOSURE_BOX = AxisAlignedBox(2.00, 4.00, 0.75, 2.00, 0.0, 1.00)
RIGHT_CLOSURE_BOX = AxisAlignedBox(2.00, 4.00, -2.00, -0.75, 0.0, 1.00)


def fixture_boxes(phase: str) -> tuple[AxisAlignedBox, ...]:
    """Return the deterministic obstacle boxes for one replay phase."""
    boxes = [UPPER_WALL, LOWER_WALL, FAR_WALL, FLOOR, CEILING]
    if phase in (PHASE_CENTRAL_OBSTACLE, PHASE_LEFT_CLOSED,
                 PHASE_BOTH_CLOSED, PHASE_RIGHT_REOPENED):
        boxes.append(CENTRAL_BOX)
    if phase in (PHASE_LEFT_CLOSED, PHASE_BOTH_CLOSED, PHASE_RIGHT_REOPENED):
        boxes.append(LEFT_CLOSURE_BOX)
    if phase == PHASE_BOTH_CLOSED:
        boxes.append(RIGHT_CLOSURE_BOX)
    return tuple(boxes)


def _rotation(extrinsics: CameraExtrinsics) -> np.ndarray:
    cr, sr = math.cos(extrinsics.roll), math.sin(extrinsics.roll)
    cp, sp = math.cos(extrinsics.pitch), math.sin(extrinsics.pitch)
    cy, sy = math.cos(extrinsics.yaw), math.sin(extrinsics.yaw)
    rx = np.array(((1, 0, 0), (0, cr, -sr), (0, sr, cr)), dtype=np.float64)
    ry = np.array(((cp, 0, sp), (0, 1, 0), (-sp, 0, cp)), dtype=np.float64)
    rz = np.array(((cy, -sy, 0), (sy, cy, 0), (0, 0, 1)), dtype=np.float64)
    return rz @ ry @ rx


def render_depth_mm(
    boxes: tuple[AxisAlignedBox, ...] | list[AxisAlignedBox],
    camera: CameraModel = CameraModel(),
    extrinsics: CameraExtrinsics = CameraExtrinsics(),
    width: int = 640,
    height: int = 352,
    noise_mm: float = 12.0,
    invalid_stride: int = 97,
    seed: int = 20261111,
) -> np.ndarray:
    """Ray-cast boxes into a BMD1-compatible mono16 depth image.

    A far background wall supplies valid background pixels so the observed
    free space is realistic; invalid pixels are sprinkled in so the
    "invalid depth never becomes an obstacle" path is exercised.
    """
    camera.validate()
    extrinsics.validate()
    if width <= 0 or height <= 0:
        raise ValueError("image dimensions must be positive")
    u = np.arange(width, dtype=np.float64)
    v = np.arange(height, dtype=np.float64)
    uu, vv = np.meshgrid(u, v)
    # Ray parameter t is exactly the optical depth z: d_cam has z component 1.
    direction_camera = np.stack((
        np.ones_like(uu),
        -(uu - camera.cx) / camera.fx,
        -(vv - camera.cy) / camera.fy,
    ), axis=-1)
    rotation = _rotation(extrinsics)
    direction_base = direction_camera @ rotation.T
    origin = np.array((extrinsics.x, extrinsics.y, extrinsics.z), dtype=np.float64)
    best = np.full((height, width), np.inf, dtype=np.float64)
    for box in boxes:
        box.validate()
        lower = np.array((box.x_min, box.y_min, box.z_min), dtype=np.float64)
        upper = np.array((box.x_max, box.y_max, box.z_max), dtype=np.float64)
        t_enter = np.full((height, width), -np.inf, dtype=np.float64)
        t_exit = np.full((height, width), np.inf, dtype=np.float64)
        for axis in range(3):
            d = direction_base[..., axis]
            o = origin[axis]
            parallel = np.abs(d) < 1e-12
            safe_d = np.where(parallel, 1.0, d)
            t1 = (lower[axis] - o) / safe_d
            t2 = (upper[axis] - o) / safe_d
            axis_enter = np.minimum(t1, t2)
            axis_exit = np.maximum(t1, t2)
            inside = (o >= lower[axis]) & (o <= upper[axis])
            axis_enter = np.where(parallel, np.where(inside, -np.inf, np.inf), axis_enter)
            axis_exit = np.where(parallel, np.where(inside, np.inf, -np.inf), axis_exit)
            t_enter = np.maximum(t_enter, axis_enter)
            t_exit = np.minimum(t_exit, axis_exit)
        hit = (t_exit >= t_enter) & (t_enter > 1e-6)
        hit_t = np.where(hit, t_enter, np.inf)
        best = np.minimum(best, hit_t)
    valid = np.isfinite(best)
    depth = np.zeros((height, width), dtype=np.float64)
    depth[valid] = best[valid] * 1000.0
    if noise_mm > 0.0 and np.any(valid):
        rng = np.random.default_rng(seed)
        depth[valid] += rng.normal(0.0, noise_mm, size=int(np.count_nonzero(valid)))
        depth[valid] = np.clip(depth[valid], 0.0, 65535.0)
    if invalid_stride > 1:
        depth[::invalid_stride, ::invalid_stride] = 0.0
    return depth.astype("<u2")


def capture_frame_entry(
    relative_file: str,
    capture_s: float,
    sequence: int,
    stamp_ns: int,
    odom_pose: tuple[float, float, float] | None = (0.0, 0.0, 0.0),
    odom_stamp_ns: int | None = None,
    camera_frame: str = "stereonet_rectified_right",
    base_frame: str = "base_link",
    odom_frame: str = "odom",
) -> dict:
    entry = {
        "file": relative_file,
        "capture_s": round(float(capture_s), 4),
        "sequence": int(sequence),
        "stamp_ns": int(stamp_ns),
        "odom": {"available": odom_pose is not None},
        "tf_static": {"available": odom_pose is not None},
    }
    if odom_pose is not None:
        entry["odom"].update({
            "frame_id": odom_frame,
            "child_frame_id": base_frame,
            "stamp_ns": int(stamp_ns if odom_stamp_ns is None else odom_stamp_ns),
            "x": round(float(odom_pose[0]), 6),
            "y": round(float(odom_pose[1]), 6),
            "yaw": round(float(odom_pose[2]), 6),
        })
        entry["tf_static"].update({
            "parent": base_frame,
            "child": camera_frame,
        })
    return entry


def write_fixture_capture(
    output_dir: str | Path,
    duration_s: float = 21.0,
    frame_rate_hz: float = 10.0,
    width: int = 640,
    height: int = 352,
    camera: CameraModel = CameraModel(),
    extrinsics: CameraExtrinsics = CameraExtrinsics(),
    odom_pose: tuple[float, float, float] = (0.0, 0.0, 0.0),
    noise_mm: float = 12.0,
    invalid_stride: int = 97,
    session_id: str = "synthetic-bmd1-fixture",
    keyframes_only: bool = False,
) -> Path:
    """Write a deterministic BMD1 capture directory for offline replay."""
    if duration_s <= 0.0 or frame_rate_hz <= 0.0:
        raise ValueError("duration and frame rate must be positive")
    output = Path(output_dir)
    frames_dir = output / "frames"
    frames_dir.mkdir(parents=True, exist_ok=True)
    frame_count = int(round(duration_s * frame_rate_hz)) + 1
    period = 1.0 / frame_rate_hz
    if keyframes_only:
        # One frame per replay phase is enough for offline replay; the replay
        # node holds the latest frame until the next phase boundary.
        frame_times = [start_s for start_s, _end_s, _phase in REPLAY_PHASES]
    else:
        frame_times = [index * period for index in range(frame_count)]
    base_stamp_ns = 1794311000000000000
    entries = []
    phase_counts: dict[str, int] = {}
    phase_depth_cache: dict[str, np.ndarray] = {}
    for index, capture_s in enumerate(frame_times):
        phase = phase_for_elapsed(capture_s)
        depth = phase_depth_cache.get(phase)
        if depth is None:
            # One render per phase; frame timestamps/sequences still advance.
            depth = render_depth_mm(
                fixture_boxes(phase), camera, extrinsics, width, height,
                noise_mm=noise_mm, invalid_stride=invalid_stride,
                seed=20261111,
            )
            phase_depth_cache[phase] = depth
        name = f"frame_{index:06d}.bin"
        relative = f"frames/{name}"
        stamp_ns = base_stamp_ns + int(round(capture_s * 1e9))
        (frames_dir / name).write_bytes(
            encode_bmd1(depth, sequence=index + 1, stamp_ns=stamp_ns)
        )
        entries.append(capture_frame_entry(
            relative, capture_s, index + 1, stamp_ns, odom_pose=odom_pose,
            odom_stamp_ns=stamp_ns,
        ))
        phase_counts[phase] = phase_counts.get(phase, 0) + 1
    meta = {
        "format": CAPTURE_FORMAT,
        "source": "synthetic_bmd1_fixture",
        "session_id": session_id,
        "created_unix_s": round(time.time(), 3),
        "duration_s": round(duration_s, 3),
        "frame_rate_hz": frame_rate_hz,
        "width": width,
        "height": height,
        "camera": {
            "fx": camera.fx, "fy": camera.fy, "cx": camera.cx, "cy": camera.cy,
        },
        "extrinsics": {
            "x": extrinsics.x, "y": extrinsics.y, "z": extrinsics.z,
            "roll": extrinsics.roll, "pitch": extrinsics.pitch,
            "yaw": extrinsics.yaw,
        },
        "camera_frame": "stereonet_rectified_right",
        "base_frame": "base_link",
        "odom_frame": "odom",
        "phase_counts": phase_counts,
        "frames": entries,
    }
    (output / "meta.json").write_text(
        json.dumps(meta, indent=2, sort_keys=True) + "\n", encoding="utf-8",
    )
    return output


SCENE_NAMES = ("open", "center_blocked", "left_blocked", "both_blocked")


def scene_boxes(scene: str) -> tuple[AxisAlignedBox, ...]:
    """Return the fixed-obstacle box set for one staged real-depth scene."""
    name = scene.lower()
    if name not in SCENE_NAMES:
        raise ValueError("unknown scene: %r" % scene)
    boxes = [UPPER_WALL, LOWER_WALL, FAR_WALL, FLOOR, CEILING]
    if name in ("center_blocked", "left_blocked", "both_blocked"):
        boxes.append(CENTRAL_BOX)
    if name in ("left_blocked", "both_blocked"):
        boxes.append(LEFT_CLOSURE_BOX)
    if name == "both_blocked":
        boxes.append(RIGHT_CLOSURE_BOX)
    return tuple(boxes)


def write_scene_capture(
    output_dir: str | Path,
    scene: str,
    *,
    width: int = 640,
    height: int = 352,
    frame_rate_hz: float = 10.0,
    duration_s: float = 0.4,
    camera: CameraModel = CameraModel(),
    extrinsics: CameraExtrinsics = CameraExtrinsics(),
    odom_pose: tuple[float, float, float] = (0.0, 0.0, 0.0),
    noise_mm: float = 12.0,
    invalid_stride: int = 0,
    session_id: str = "",
) -> Path:
    """Write one fixed-scene BMD1 capture directory (device-compatible format)."""
    if duration_s <= 0.0 or frame_rate_hz <= 0.0:
        raise ValueError("duration and frame rate must be positive")
    output = Path(output_dir)
    frames_dir = output / "frames"
    frames_dir.mkdir(parents=True, exist_ok=True)
    frame_count = int(round(duration_s * frame_rate_hz)) + 1
    period = 1.0 / frame_rate_hz
    base_stamp_ns = 1794311000000000000
    depth = render_depth_mm(
        scene_boxes(scene), camera, extrinsics, width, height,
        noise_mm=noise_mm, invalid_stride=invalid_stride, seed=20261112,
    )
    entries = []
    for index in range(frame_count):
        capture_s = index * period
        name = "frame_%06d.bin" % index
        stamp_ns = base_stamp_ns + int(round(capture_s * 1e9))
        (frames_dir / name).write_bytes(
            encode_bmd1(depth, sequence=index + 1, stamp_ns=stamp_ns))
        entries.append(capture_frame_entry(
            "frames/" + name, capture_s, index + 1, stamp_ns,
            odom_pose=odom_pose, odom_stamp_ns=stamp_ns,
        ))
    meta = {
        "format": CAPTURE_FORMAT,
        "source": "synthetic_bmd1_scene",
        "scene_name": scene.lower(),
        "session_id": session_id or ("synthetic-scene-" + scene.lower()),
        "created_unix_s": round(time.time(), 3),
        "duration_s": round(duration_s, 3),
        "frame_rate_hz": frame_rate_hz,
        "width": width,
        "height": height,
        "camera": {
            "fx": camera.fx, "fy": camera.fy, "cx": camera.cx, "cy": camera.cy,
        },
        "extrinsics": {
            "x": extrinsics.x, "y": extrinsics.y, "z": extrinsics.z,
            "roll": extrinsics.roll, "pitch": extrinsics.pitch,
            "yaw": extrinsics.yaw,
        },
        "camera_info": {
            "width": width, "height": height,
            "k": [camera.fx, 0.0, camera.cx, 0.0, camera.fy, camera.cy,
                  0.0, 0.0, 1.0],
            "distortion_model": "plumb_bob",
        },
        "tf_static_available": True,
        "tf_static": {
            "parent": "base_link",
            "child": "stereonet_rectified_right",
            "translation": [extrinsics.x, extrinsics.y, extrinsics.z],
            "rotation": [0.0, 0.0, 0.0, 1.0],
        },
        "camera_frame": "stereonet_rectified_right",
        "base_frame": "base_link",
        "odom_frame": "odom",
        "frames": entries,
    }
    (output / "meta.json").write_text(
        json.dumps(meta, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return output


def write_scene_capture_set(
    output_root: str | Path,
    scenes: tuple[str, ...] = SCENE_NAMES,
    **kwargs,
) -> Path:
    output = Path(output_root)
    for scene in scenes:
        write_scene_capture(output / scene, scene, **kwargs)
    return output


def bmd1_payload_size(width: int, height: int) -> int:
    return BMD1_HEADER.size + int(width) * int(height) * 2


def main(args=None) -> int:
    import argparse

    parser = argparse.ArgumentParser(
        description="Generate a deterministic BMD1 offline replay fixture",
    )
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--duration-s", type=float, default=21.0)
    parser.add_argument("--frame-rate-hz", type=float, default=10.0)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=352)
    parser.add_argument("--keyframes-only", action="store_true")
    parsed = parser.parse_args(args=args)
    output = write_fixture_capture(
        parsed.output_dir, parsed.duration_s, parsed.frame_rate_hz,
        parsed.width, parsed.height, keyframes_only=parsed.keyframes_only,
    )
    print(f"synthetic BMD1 capture written to {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())