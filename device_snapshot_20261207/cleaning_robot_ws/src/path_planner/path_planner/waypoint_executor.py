#!/usr/bin/env python3
"""
path_planner/waypoint_executor.py — Waypoint follower that drives the real
chassis through /chassis/intent (NO Nav2).

Reads /odom for position + yaw and issues intent commands (rotate-in-place to
align heading, then drive forward).
"""

import json
import math
import threading
import time
from typing import Callable, Optional, Tuple

from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

from cleaning_robot_common.config import TOPIC_CHASSIS_INTENT, TOPIC_ODOM
from cleaning_robot_common.kinematics import quat_to_yaw


class WaypointExecutor:
    """Drives the chassis through a list of (x, y) waypoints via intent.

    Not a ROS node itself — it takes a Node for pub/sub and a topic name for
    the intent publisher, so path_planner_node can embed it.
    """

    def __init__(
        self,
        node: Node,
        intent_topic: str = TOPIC_CHASSIS_INTENT,
        odom_topic: str = TOPIC_ODOM,
        align_deg: float = 5.0,
        drive_throttle: float = 0.4,
        rotate_steering: float = 0.8,
        arrival_tol_m: float = 0.15,
        max_wait_s: float = 60.0,
        pause_check: Optional[Callable[[], Tuple[bool, str]]] = None,
    ) -> None:
        self._node = node
        self._intent_pub = node.create_publisher(String, intent_topic, 10)
        self._odom: Optional[Odometry] = None
        self._odom_sub = node.create_subscription(Odometry, odom_topic, self._cb_odom, 10)

        self._align_deg = align_deg
        self._drive_throttle = drive_throttle
        self._rotate_steering = rotate_steering
        self._arrival_tol_m = arrival_tol_m
        self._max_wait_s = max_wait_s
        self._pause_check = pause_check

        self._stop_event = threading.Event()
        self._pause_reason = ""

    def _cb_odom(self, msg: Odometry) -> None:
        self._odom = msg

    def _publish_intent(self, throttle: float, steering: float) -> None:
        payload = json.dumps({
            "throttle": float(throttle),
            "steering": float(steering),
            "gear": "MID",
            "mower": 0,
            "estop": 0,
        })
        msg = String()
        msg.data = payload
        self._intent_pub.publish(msg)

    def _pose(self):
        """Return (x, y, yaw_rad) from latest odom, or None."""
        if self._odom is None:
            return None
        pose = self._odom.pose.pose
        return (pose.position.x, pose.position.y, quat_to_yaw(pose.orientation))

    def _wait_pose(self, timeout: Optional[float] = None):
        """Block until odom pose is available."""
        deadline = time.time() + (timeout or 10.0)
        while time.time() < deadline:
            pose = self._pose()
            if pose is not None:
                return pose
            time.sleep(0.02)
        return None

    def _wait_if_paused(self) -> bool:
        """Pause motion while external health checks say wait."""
        if self._pause_check is None:
            return True
        while not self._stop_event.is_set():
            paused, reason = self._pause_check()
            if not paused:
                if self._pause_reason:
                    self._node.get_logger().info("[executor] resume")
                    self._pause_reason = ""
                return True
            if reason and reason != self._pause_reason:
                self._pause_reason = reason
                self._node.get_logger().warn(f"[executor] pause: {reason}")
            self._publish_intent(0.0, 0.0)
            time.sleep(0.2)
        self._publish_intent(0.0, 0.0)
        return False

    def stop(self) -> None:
        self._stop_event.set()
        self._publish_intent(0.0, 0.0)

    def reset(self) -> None:
        self._stop_event = threading.Event()

    def execute(self, waypoints) -> bool:
        """Follow a list of [(x, y), ...] waypoints. Returns True if all reached."""
        pose = self._wait_pose()
        if pose is None:
            self._node.get_logger().error("waypoint_executor: no /odom — aborting")
            return False

        for idx, (tx, ty) in enumerate(waypoints):
            if not self._wait_if_paused():
                return False
            if self._stop_event.is_set():
                self._publish_intent(0.0, 0.0)
                return False

            self._node.get_logger().info(
                f"[executor] waypoint {idx + 1}/{len(waypoints)}: ({tx:.2f}, {ty:.2f})"
            )

            if not self._align_to(tx, ty):
                self._node.get_logger().warn(f"[executor] waypoint {idx + 1}: align failed")
                return False

            if not self._drive_to(tx, ty):
                self._node.get_logger().warn(f"[executor] waypoint {idx + 1}: drive failed")
                return False

        self._publish_intent(0.0, 0.0)
        self._node.get_logger().info("[executor] all waypoints reached")
        return True

    def _align_to(self, tx: float, ty: float) -> bool:
        """Rotate in place until the robot faces (tx, ty). Returns True if aligned."""
        pose = self._wait_pose()
        if pose is None:
            return False
        start = time.time()

        while time.time() - start < self._max_wait_s and not self._stop_event.is_set():
            if not self._wait_if_paused():
                return False
            pose = self._wait_pose(timeout=0.5)
            if pose is None:
                return False
            x, y, yaw = pose
            target_yaw = math.atan2(ty - y, tx - x)
            err = (target_yaw - yaw + math.pi) % (2.0 * math.pi) - math.pi
            err_deg = math.degrees(err)

            if abs(err_deg) <= self._align_deg:
                self._publish_intent(0.0, 0.0)
                return True

            steering = self._rotate_steering if err > 0 else -self._rotate_steering
            self._publish_intent(0.0, steering)
            time.sleep(0.1)

        self._publish_intent(0.0, 0.0)
        return False

    def _drive_to(self, tx: float, ty: float) -> bool:
        """Drive forward toward (tx, ty) until within arrival_tol_m. Returns True."""
        pose = self._wait_pose()
        if pose is None:
            return False
        start = time.time()

        while time.time() - start < self._max_wait_s and not self._stop_event.is_set():
            if not self._wait_if_paused():
                return False
            pose = self._wait_pose(timeout=0.5)
            if pose is None:
                return False
            x, y, yaw = pose
            dist = math.hypot(tx - x, ty - y)
            if dist <= self._arrival_tol_m:
                self._publish_intent(0.0, 0.0)
                return True

            target_yaw = math.atan2(ty - y, tx - x)
            err = (target_yaw - yaw + math.pi) % (2.0 * math.pi) - math.pi
            steer = 0.0
            if abs(err) > math.radians(self._align_deg):
                steer = 0.3 * (1.0 if err > 0 else -1.0)

            self._publish_intent(self._drive_throttle, steer)
            time.sleep(0.1)

        self._publish_intent(0.0, 0.0)
        return False
