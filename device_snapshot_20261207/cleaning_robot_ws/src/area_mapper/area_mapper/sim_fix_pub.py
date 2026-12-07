#!/usr/bin/env python3
"""Simple simulated /fix, /gps/status, and /odom publisher for indoor testing."""

from __future__ import annotations

import json
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import String

from cleaning_robot_common.config import (
    FRAME_BASE_LINK,
    FRAME_GPS_LINK,
    FRAME_ODOM,
    TOPIC_FIX,
    TOPIC_GPS_STATUS,
    TOPIC_ODOM,
)
from cleaning_robot_common.kinematics import yaw_to_quaternion


class SimFixPub(Node):
    def __init__(self) -> None:
        super().__init__("sim_fix_pub")
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("lat", 31.2662)
        self.declare_parameter("lon", 120.7281)
        self.declare_parameter("alt", 20.0)
        self.declare_parameter("span_m", 12.0)
        self.declare_parameter("quality", 4)
        self.declare_parameter("publish_gps_status", True)
        self.declare_parameter("frame_id", FRAME_GPS_LINK)
        self.declare_parameter("odom_frame", FRAME_ODOM)
        self.declare_parameter("base_frame", FRAME_BASE_LINK)

        self._rate = float(self.get_parameter("rate_hz").value)
        self._lat = float(self.get_parameter("lat").value)
        self._lon = float(self.get_parameter("lon").value)
        self._alt = float(self.get_parameter("alt").value)
        self._span = float(self.get_parameter("span_m").value)
        self._quality = int(self.get_parameter("quality").value)
        self._publish_gps_status = bool(self.get_parameter("publish_gps_status").value)
        self._frame_id = self.get_parameter("frame_id").value
        self._odom_frame = self.get_parameter("odom_frame").value
        self._base_frame = self.get_parameter("base_frame").value

        self._pub_fix = self.create_publisher(NavSatFix, TOPIC_FIX, 10)
        self._pub_odom = self.create_publisher(Odometry, TOPIC_ODOM, 10)
        self._pub_status = (
            self.create_publisher(String, TOPIC_GPS_STATUS, 10)
            if self._publish_gps_status
            else None
        )
        self._tick = 0
        self._timer = self.create_timer(1.0 / max(self._rate, 1.0), self._cb_tick)

    def _cb_tick(self) -> None:
        phase = (self._tick % 200) / 200.0
        x = (phase * 4.0 - 2.0) * self._span * 0.5
        y = math.sin(phase * math.tau) * self._span * 0.25
        yaw = math.atan2(y, x if abs(x) > 1e-6 else 1.0)
        lat = self._lat + y / 111111.0
        lon = self._lon + x / (111111.0 * max(math.cos(math.radians(self._lat)), 1e-6))

        fix = NavSatFix()
        fix.header.stamp = self.get_clock().now().to_msg()
        fix.header.frame_id = self._frame_id
        fix.latitude = lat
        fix.longitude = lon
        fix.altitude = self._alt
        fix.status.status = self._quality
        fix.status.service = NavSatStatus.SERVICE_GPS
        fix.position_covariance[0] = 0.01 if self._quality >= 4 else 1.0
        fix.position_covariance[4] = fix.position_covariance[0]
        fix.position_covariance[8] = fix.position_covariance[0] * 4.0
        self._pub_fix.publish(fix)

        if self._pub_status is not None:
            status_msg = String()
            status_msg.data = json.dumps(
                {
                    "quality": self._quality,
                    "satellites": 12 if self._quality > 0 else 0,
                    "hdop": 0.6 if self._quality >= 4 else 99.99,
                    "fix_type": "rtk_fixed" if self._quality == 4 else "invalid",
                    "valid": self._quality > 0,
                    "latitude": round(lat, 10),
                    "longitude": round(lon, 10),
                    "altitude": round(self._alt, 3),
                },
                ensure_ascii=False,
                separators=(",", ":"),
            )
            self._pub_status.publish(status_msg)

        odom = Odometry()
        odom.header.stamp = fix.header.stamp
        odom.header.frame_id = self._odom_frame
        odom.child_frame_id = self._base_frame
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation = yaw_to_quaternion(yaw)
        self._pub_odom.publish(odom)
        self._tick += 1


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimFixPub()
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
