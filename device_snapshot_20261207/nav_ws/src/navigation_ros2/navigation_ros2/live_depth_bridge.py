"""Live BMD1 StereoNet bridge for the explicitly opted-in prototype canary."""

from __future__ import annotations

import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from std_msgs.msg import String

from navigation_stack.depth_grid import (
    DepthGridLimits,
    TemporalGridConfig,
    TemporalOccupancyFilter,
    classify_depth_guard,
    depth_frame_to_grid,
    load_stereonet_projection_config,
    read_bmd1_snapshot,
)
from navigation_stack.geometry import Pose2D


class LiveDepthBridge(Node):
    def __init__(self):
        super().__init__("stereonet_live_depth_bridge")
        self.declare_parameter("depth_file", "/dev/shm/bestmow_stereonet_depth.bin")
        self.declare_parameter("metadata_file", "")
        self.declare_parameter("allow_provisional", False)
        self.declare_parameter("publish_rate_hz", 10.0)
        self.declare_parameter("publish_depth_state", False)
        self.declare_parameter("max_frame_age_s", 0.50)
        self.declare_parameter("max_odom_age_s", 0.25)
        self.declare_parameter("corridor_half_width_m", 0.50)
        self.declare_parameter("blocked_distance_m", 0.70)
        self.declare_parameter("slow_distance_m", 1.30)
        self.declare_parameter("min_cluster_points", 3)
        self.declare_parameter("cluster_resolution_m", 0.10)
        self.declare_parameter("temporal_hit_increment", 1)
        self.declare_parameter("temporal_miss_decrement", 1)
        self.declare_parameter("temporal_occupied_threshold", 2)
        self.declare_parameter("temporal_max_score", 3)
        self.declare_parameter("close_fov_edge_walls", True)

        metadata_file = str(self.get_parameter("metadata_file").value)
        if not metadata_file:
            raise RuntimeError("metadata_file is required")
        allow_provisional = bool(self.get_parameter("allow_provisional").value)
        self.camera, self.extrinsics, self.provenance = load_stereonet_projection_config(
            metadata_file, allow_provisional=allow_provisional)
        self.depth_file = Path(str(self.get_parameter("depth_file").value))
        self.limits = DepthGridLimits(
            close_fov_edge_walls=bool(
                self.get_parameter("close_fov_edge_walls").value))
        self.temporal_filter = TemporalOccupancyFilter(TemporalGridConfig(
            hit_increment=int(self.get_parameter("temporal_hit_increment").value),
            miss_decrement=int(self.get_parameter("temporal_miss_decrement").value),
            occupied_threshold=int(
                self.get_parameter("temporal_occupied_threshold").value),
            max_score=int(self.get_parameter("temporal_max_score").value),
        ))
        self.pose = None
        self.odom_received_at = None
        self.last_sequence = None
        self.last_state = None
        self.grid_pub = self.create_publisher(
            OccupancyGrid, "/navigation/occupancy_grid", 10)
        self.publish_depth_state = bool(
            self.get_parameter("publish_depth_state").value)
        self.state_pub = (
            self.create_publisher(String, "/depth_obstacle/state", 10)
            if self.publish_depth_state else None)
        self.status_pub = self.create_publisher(
            String, "/bestmow/stereonet/live_bridge_status", 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 20)
        rate = max(1.0, float(self.get_parameter("publish_rate_hz").value))
        self.timer = self.create_timer(1.0 / rate, self.tick)
        self.get_logger().warn(
            "live StereoNet bridge started; provisional=%s; no motion interfaces"
            % self.provenance["provisional"])

    @staticmethod
    def yaw(message):
        q = message.pose.pose.orientation
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def on_odom(self, message):
        if message.header.frame_id and message.header.frame_id != "odom":
            return
        p = message.pose.pose.position
        values = (float(p.x), float(p.y), float(self.yaw(message)))
        if all(math.isfinite(value) for value in values):
            self.pose = Pose2D(*values)
            self.odom_received_at = time.monotonic()

    def publish_fault(self, reason):
        if self.state_pub is not None:
            state = String()
            state.data = "FAULT"
            self.state_pub.publish(state)
        self.publish_status("FAULT", reason, None, None, None)

    def publish_status(self, state, reason, frame, result, classification):
        payload = {
            "state": state,
            "reason": reason,
            "provisional": self.provenance["provisional"],
            "calibration_sha256": self.provenance["calibration_sha256"],
            "sequence": None if frame is None else frame.sequence,
            "frame_age_s": None if frame is None else frame.age_s,
            "valid_ratio": None if result is None else round(result.valid_ratio, 6),
            "obstacle_points": None if result is None else int(len(result.points)),
            "nearest_corridor_obstacle_m": (
                None if classification is None else classification.nearest_obstacle_m),
            "close_fov_edge_walls": self.limits.close_fov_edge_walls,
        }
        message = String()
        message.data = json.dumps(payload, sort_keys=True, separators=(",", ":"))
        self.status_pub.publish(message)

    def publish_grid(self, grid):
        message = OccupancyGrid()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "odom"
        message.info.map_load_time = message.header.stamp
        message.info.resolution = float(grid.resolution_m)
        message.info.width = int(grid.width)
        message.info.height = int(grid.height)
        message.info.origin.position.x = float(grid.origin_x)
        message.info.origin.position.y = float(grid.origin_y)
        message.info.origin.orientation.w = 1.0
        message.data = [100 if int(value) > 0 else 0 for value in grid.cells]
        self.grid_pub.publish(message)

    def tick(self):
        if self.odom_received_at is None or (
            time.monotonic() - self.odom_received_at
            > float(self.get_parameter("max_odom_age_s").value)
        ):
            self.publish_fault("ODOM_STALE")
            return
        try:
            frame = read_bmd1_snapshot(
                self.depth_file,
                max_age_s=float(self.get_parameter("max_frame_age_s").value),
            )
        except (OSError, ValueError, TimeoutError) as exc:
            self.publish_fault("BMD1_INVALID:%s" % exc)
            return
        if frame.sequence == self.last_sequence:
            return
        self.last_sequence = frame.sequence
        result = depth_frame_to_grid(
            frame.depth_mm, self.pose, self.camera, self.extrinsics, self.limits)
        if not result.ok or result.grid is None:
            self.publish_fault(result.failure_reason or "DEPTH_GRID_FAILED")
            return
        classification = classify_depth_guard(
            result.points,
            corridor_half_width_m=float(
                self.get_parameter("corridor_half_width_m").value),
            blocked_distance_m=float(
                self.get_parameter("blocked_distance_m").value),
            slow_distance_m=float(self.get_parameter("slow_distance_m").value),
            cluster_resolution_m=float(
                self.get_parameter("cluster_resolution_m").value),
            min_cluster_points=int(self.get_parameter("min_cluster_points").value),
        )
        filtered_grid = self.temporal_filter.update(result.grid)
        self.publish_grid(filtered_grid)
        if self.state_pub is not None:
            state = String()
            state.data = classification.state
            self.state_pub.publish(state)
        self.publish_status(classification.state, "OK", frame, result, classification)
        if classification.state != self.last_state:
            self.get_logger().warn(
                "depth guard state=%s nearest=%s"
                % (classification.state, classification.nearest_obstacle_m))
            self.last_state = classification.state


def main(args=None):
    rclpy.init(args=args)
    node = LiveDepthBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
