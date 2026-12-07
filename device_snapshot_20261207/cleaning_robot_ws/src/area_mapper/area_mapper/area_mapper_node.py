#!/usr/bin/env python3
"""ROS2 node for RTK area collection and export."""

from __future__ import annotations

from datetime import datetime
import json
import math
from pathlib import Path
from typing import Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster

from cleaning_robot_common.config import (
    FRAME_BASE_LINK,
    FRAME_GPS_LINK,
    FRAME_MAP,
    TOPIC_AREA_CMD,
    TOPIC_AREA_STATUS,
    TOPIC_AREA_TASK,
    TOPIC_AREA_TASK_LOCAL,
    TOPIC_FIX,
    TOPIC_GPS_STATUS,
    TOPIC_ODOM,
    TOPIC_RTK_POSE,
)
from cleaning_robot_common.kinematics import quat_to_yaw, yaw_to_quaternion
from cleaning_robot_interfaces.msg import TaskArea

from .coords import LocalProjection
from .map_io import build_area_map_dict, build_task_area_msg, save_area_map
from .tracker import AreaTracker


STATUS_STATE_DIR = Path("/tmp/rtk_web")


class AreaMapperNode(Node):
    def __init__(self) -> None:
        super().__init__("area_mapper")

        self.declare_parameter("cmd_topic", TOPIC_AREA_CMD)
        self.declare_parameter("status_topic", TOPIC_AREA_STATUS)
        self.declare_parameter("task_area_topic", TOPIC_AREA_TASK)
        self.declare_parameter("task_area_local_topic", TOPIC_AREA_TASK_LOCAL)
        self.declare_parameter("fix_topic", TOPIC_FIX)
        self.declare_parameter("odom_topic", TOPIC_ODOM)
        self.declare_parameter("gps_status_topic", TOPIC_GPS_STATUS)
        self.declare_parameter("rtk_pose_topic", TOPIC_RTK_POSE)
        self.declare_parameter("frame_id", FRAME_MAP)
        self.declare_parameter("output_dir", "/root/cleaning_robot_ws/maps")
        self.declare_parameter("latest_map_path", "/root/cleaning_robot_ws/maps/latest_task_area.json")
        self.declare_parameter("trajectory_log_path", "/root/cleaning_robot_ws/maps/rtk_trajectory.jsonl")
        self.declare_parameter("log_trajectory", True)
        self.declare_parameter("log_trajectory_when_idle", False)
        self.declare_parameter("map_prefix", "rtk_area")
        self.declare_parameter("datum", "WGS84")
        self.declare_parameter("central_meridian_deg", 120.0)
        self.declare_parameter("scale_factor", 1.0)
        self.declare_parameter("origin_lat", 0.0)
        self.declare_parameter("origin_lon", 0.0)
        self.declare_parameter("origin_alt", 0.0)
        self.declare_parameter("quality_gate", 4)
        self.declare_parameter("max_covariance", 1.0)
        self.declare_parameter("min_vertex_spacing_m", 0.05)
        self.declare_parameter("loop_close_radius_m", 0.25)
        self.declare_parameter("simplify_tolerance_m", 0.10)
        self.declare_parameter("min_boundary_points", 4)
        self.declare_parameter("apply_lever_arm", True)
        self.declare_parameter("lever_arm_x_m", 0.0)
        self.declare_parameter("lever_arm_y_m", 0.0)
        self.declare_parameter("lever_arm_z_m", 0.0)
        self.declare_parameter("default_cleaning_passes", 1)
        self.declare_parameter("default_overlap_ratio", 0.1)
        self.declare_parameter("notes", "")

        self._cmd_topic = self.get_parameter("cmd_topic").value
        self._status_topic = self.get_parameter("status_topic").value
        self._task_area_topic = self.get_parameter("task_area_topic").value
        self._task_area_local_topic = self.get_parameter("task_area_local_topic").value
        self._fix_topic = self.get_parameter("fix_topic").value
        self._odom_topic = self.get_parameter("odom_topic").value
        self._gps_status_topic = self.get_parameter("gps_status_topic").value
        self._rtk_pose_topic = self.get_parameter("rtk_pose_topic").value
        self._frame_id = self.get_parameter("frame_id").value
        self._output_dir = Path(self.get_parameter("output_dir").value)
        self._latest_map_path = Path(self.get_parameter("latest_map_path").value)
        self._trajectory_log_path = Path(self.get_parameter("trajectory_log_path").value)
        self._log_trajectory = bool(self.get_parameter("log_trajectory").value)
        self._log_trajectory_when_idle = bool(self.get_parameter("log_trajectory_when_idle").value)
        self._map_prefix = self.get_parameter("map_prefix").value
        self._apply_lever_arm = bool(self.get_parameter("apply_lever_arm").value)
        self._lever_arm_x = float(self.get_parameter("lever_arm_x_m").value)
        self._lever_arm_y = float(self.get_parameter("lever_arm_y_m").value)
        self._lever_arm_z = float(self.get_parameter("lever_arm_z_m").value)
        self._default_passes = int(self.get_parameter("default_cleaning_passes").value)
        self._default_overlap = float(self.get_parameter("default_overlap_ratio").value)
        self._notes = self.get_parameter("notes").value

        origin_lat = self.get_parameter("origin_lat").value
        origin_lon = self.get_parameter("origin_lon").value
        origin_alt = self.get_parameter("origin_alt").value
        self._projection = LocalProjection(
            datum=self.get_parameter("datum").value,
            central_meridian_deg=self.get_parameter("central_meridian_deg").value,
            scale_factor=self.get_parameter("scale_factor").value,
            origin_lat=origin_lat if origin_lat or origin_lon else None,
            origin_lon=origin_lon if origin_lat or origin_lon else None,
            origin_alt=origin_alt,
        )

        self._tracker = AreaTracker(
            quality_gate=self.get_parameter("quality_gate").value,
            max_covariance=self.get_parameter("max_covariance").value,
            min_vertex_spacing_m=self.get_parameter("min_vertex_spacing_m").value,
            loop_close_radius_m=self.get_parameter("loop_close_radius_m").value,
            simplify_tolerance_m=self.get_parameter("simplify_tolerance_m").value,
            min_boundary_points=self.get_parameter("min_boundary_points").value,
        )

        self._last_fix: Optional[NavSatFix] = None
        self._last_odom_yaw: Optional[float] = None
        self._last_odom_xy: Optional[tuple[float, float]] = None
        self._last_hdop: Optional[float] = None
        self._map_file: Optional[Path] = None
        self._task_area_msg: Optional[TaskArea] = None

        self._status_pub = self.create_publisher(String, self._status_topic, 10)
        self._task_area_pub = self.create_publisher(TaskArea, self._task_area_topic, 10)
        self._task_area_local_pub = self.create_publisher(TaskArea, self._task_area_local_topic, 10)
        self._rtk_pose_pub = self.create_publisher(PoseStamped, self._rtk_pose_topic, 10)
        self._fix_sub = self.create_subscription(NavSatFix, self._fix_topic, self._cb_fix, 10)
        self._odom_sub = self.create_subscription(Odometry, self._odom_topic, self._cb_odom, 10)
        self._gps_status_sub = self.create_subscription(String, self._gps_status_topic, self._cb_gps_status, 10)
        self._cmd_sub = self.create_subscription(String, self._cmd_topic, self._cb_cmd, 10)
        self._tf_broadcaster = StaticTransformBroadcaster(self)

        self._publish_static_tf()
        self._publish_status("idle")
        self.get_logger().info("area_mapper ready")

    def _publish_static_tf(self) -> None:
        if not self._apply_lever_arm:
            return
        tf_msg = TransformStamped()
        tf_msg.header.stamp = self.get_clock().now().to_msg()
        tf_msg.header.frame_id = FRAME_BASE_LINK
        tf_msg.child_frame_id = FRAME_GPS_LINK
        tf_msg.transform.translation.x = float(self._lever_arm_x)
        tf_msg.transform.translation.y = float(self._lever_arm_y)
        tf_msg.transform.translation.z = float(self._lever_arm_z)
        tf_msg.transform.rotation.w = 1.0
        self._tf_broadcaster.sendTransform(tf_msg)

    def _publish_status(self, state: str, extra: Optional[dict] = None) -> None:
        payload = {
            "state": state,
            "boundary_points": len(self._tracker.boundary),
            "no_go_count": len(self._tracker.no_go),
            "has_origin": self._projection.has_origin,
            "map_file": str(self._map_file) if self._map_file else "",
            "last_hdop": self._last_hdop,
        }
        if extra:
            payload.update(extra)
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        try:
            STATUS_STATE_DIR.mkdir(parents=True, exist_ok=True)
            (STATUS_STATE_DIR / "area_mapper_status.json").write_text(msg.data, encoding="utf-8")
        except Exception:
            pass
        self._status_pub.publish(msg)

    def _ensure_origin(self) -> None:
        if self._projection.has_origin or self._last_fix is None:
            return
        self._projection.set_origin(
            self._last_fix.latitude,
            self._last_fix.longitude,
            self._last_fix.altitude,
        )

    def _cb_odom(self, msg: Odometry) -> None:
        self._last_odom_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self._last_odom_yaw = quat_to_yaw(msg.pose.pose.orientation)

    def _cb_gps_status(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        hdop = payload.get("hdop")
        if isinstance(hdop, (int, float)):
            self._last_hdop = float(hdop)

    def _apply_lever_arm_correction(self, x: float, y: float) -> tuple[float, float]:
        if not self._apply_lever_arm or self._last_odom_yaw is None:
            return x, y
        cy = math.cos(self._last_odom_yaw)
        sy = math.sin(self._last_odom_yaw)
        dx = cy * self._lever_arm_x - sy * self._lever_arm_y
        dy = sy * self._lever_arm_x + cy * self._lever_arm_y
        return x - dx, y - dy

    def _publish_rtk_pose(
        self,
        x: float,
        y: float,
        stamp,
        latitude: float,
        longitude: float,
        altitude: float,
        quality: int,
        covariance: float,
    ) -> None:
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = self._frame_id
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0
        if self._last_odom_yaw is not None:
            pose.pose.orientation = yaw_to_quaternion(self._last_odom_yaw)
        else:
            pose.pose.orientation.w = 1.0
        self._rtk_pose_pub.publish(pose)

        should_log = self._log_trajectory and (
            self._tracker.current_mode is not None or self._log_trajectory_when_idle
        )
        if not should_log:
            return

        self._trajectory_log_path.parent.mkdir(parents=True, exist_ok=True)
        record = {
            "stamp_sec": float(stamp.sec) + float(stamp.nanosec) * 1e-9,
            "latitude": float(latitude),
            "longitude": float(longitude),
            "altitude": float(altitude),
            "x": float(x),
            "y": float(y),
            "quality": int(quality),
            "covariance": float(covariance),
            "hdop": self._last_hdop,
        }
        with self._trajectory_log_path.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(record, ensure_ascii=False, separators=(",", ":")) + "\n")

    def _cb_fix(self, msg: NavSatFix) -> None:
        self._last_fix = msg
        quality = int(msg.status.status)
        cov = float(msg.position_covariance[0]) if len(msg.position_covariance) > 0 else 99.99
        if quality <= 0:
            self._publish_status("waiting_fix", {"quality": quality})
            return
        if quality != self._tracker.quality_gate:
            self._publish_status(
                "waiting_fixed",
                {"quality": quality, "required_quality": self._tracker.quality_gate},
            )
            return

        self._ensure_origin()
        if not self._projection.has_origin:
            self._publish_status("waiting_origin")
            return

        local = self._projection.forward(msg.latitude, msg.longitude, msg.altitude)
        x, y = self._apply_lever_arm_correction(local.x, local.y)
        self._publish_rtk_pose(
            x,
            y,
            msg.header.stamp,
            msg.latitude,
            msg.longitude,
            msg.altitude,
            quality,
            cov,
        )
        result = self._tracker.feed_local_point(x, y, quality, cov)

        if self._tracker.current_mode and result.accepted:
            self._publish_status(
                self._tracker.current_mode,
                {
                    "quality": quality,
                    "covariance": cov,
                    "accepted": True,
                    "closed": result.closed,
                },
            )

    def _publish_task_area(self, area_id: str = "rtk_area") -> None:
        if not self._tracker.has_boundary():
            return
        boundary = self._tracker.boundary_points()
        area_msg = build_task_area_msg(
            area_id=area_id,
            boundary_xy=boundary,
            frame_id=self._frame_id,
            cleaning_passes=self._default_passes,
            overlap_ratio=self._default_overlap,
        )
        self._task_area_pub.publish(area_msg)
        self._task_area_local_pub.publish(area_msg)
        self._task_area_msg = area_msg

    def _save_map(self) -> Optional[Path]:
        if not self._tracker.has_boundary():
            self._publish_status("no_boundary")
            return None
        if not self._projection.has_origin:
            self._publish_status("waiting_origin")
            return None
        map_id = f"{self._map_prefix}_{datetime.now().strftime('%Y%m%dT%H%M%S')}"
        payload = build_area_map_dict(
            map_id=map_id,
            projection=self._projection,
            boundary_xy=self._tracker.boundary_points(),
            no_go_polygons=self._tracker.no_go_polygons(),
            quality_gate=self._tracker.quality_gate,
            mean_hdop=self._last_hdop,
            notes=self._notes,
        )
        target = save_area_map(self._output_dir / f"{map_id}.json", payload)
        save_area_map(self._latest_map_path, payload)
        self._map_file = target
        self._publish_task_area(area_id=map_id)
        self._publish_status("saved", {"map_file": str(target)})
        return target

    def _cb_cmd(self, msg: String) -> None:
        cmd = msg.data.strip().upper()
        if cmd == "START_BOUNDARY":
            self._tracker.start_boundary()
            self._ensure_origin()
            self._publish_status("recording_boundary")
        elif cmd == "START_NOGO":
            self._tracker.start_no_go()
            self._ensure_origin()
            self._publish_status("recording_nogo")
        elif cmd == "STOP_RECORD":
            result = self._tracker.stop_record()
            self._publish_status("idle", {"result": result.reason})
        elif cmd == "SAVE":
            target = self._save_map()
            if target:
                self.get_logger().info(f"area saved to {target}")
        elif cmd == "DISCARD":
            self._tracker.discard_current()
            self._publish_status("idle", {"discarded": True})
        elif cmd == "RESET":
            self._tracker.reset()
            self._map_file = None
            self._task_area_msg = None
            self._publish_status("idle", {"reset": True})
        elif cmd == "STATUS":
            self._publish_status("idle")
        else:
            self.get_logger().warn(f"unknown area_mapper command: {cmd}")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AreaMapperNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
