"""One-shot, attended prototype canary goal with guaranteed mode teardown."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool

from navigation_interfaces.msg import ChassisState, NavigationStatus, SafeMotionCommand


ACKNOWLEDGEMENT = "PROTOTYPE MOTION READY"


class PrototypeCanaryRunner(Node):
    def __init__(self, distance_m: float):
        super().__init__("prototype_canary_runner")
        self.distance_m = distance_m
        self.odom = None
        self.chassis = None
        self.depth_state = None
        self.depth_received_at = None
        self.runnable_depth_samples = 0
        self.navigation_status = None
        self.safe_command = None
        self.max_linear_mps = 0.0
        self.max_angular_radps = 0.0
        self.status_history = []
        self.goal_pub = self.create_publisher(PoseStamped, "/navigation/goal", 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 20)
        self.create_subscription(ChassisState, "/chassis/state", self.on_chassis, 20)
        self.create_subscription(String, "/depth_obstacle/state", self.on_depth, 20)
        self.create_subscription(
            NavigationStatus, "/navigation/status", self.on_status, 20)
        self.create_subscription(
            SafeMotionCommand, "/safety/safe_motion_command", self.on_safe, 20)
        self.safety_mode = self.create_client(SetBool, "/control/set_autonomous_mode")
        self.chassis_mode = self.create_client(SetBool, "/chassis/set_autonomous_mode")

    def on_odom(self, message):
        self.odom = message

    def on_chassis(self, message):
        self.chassis = message
        self.max_linear_mps = max(self.max_linear_mps, abs(float(message.linear_velocity)))
        self.max_angular_radps = max(
            self.max_angular_radps, abs(float(message.angular_velocity)))

    def on_depth(self, message):
        self.depth_state = str(message.data).upper()
        self.depth_received_at = time.monotonic()
        if self.depth_state in {"CLEAR", "SLOW"}:
            self.runnable_depth_samples += 1
        else:
            self.runnable_depth_samples = 0

    def on_status(self, message):
        self.navigation_status = message
        row = (str(message.state), str(message.execution_mode), str(message.reason))
        if not self.status_history or self.status_history[-1] != row:
            self.status_history.append(row)

    def on_safe(self, message):
        self.safe_command = message

    @staticmethod
    def yaw(message):
        q = message.pose.pose.orientation
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def spin_until(self, predicate, timeout_s):
        deadline = time.monotonic() + timeout_s
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return True
        return False

    def call_mode(self, client, value, timeout_s=5.0):
        if not client.wait_for_service(timeout_sec=timeout_s):
            return False, "service unavailable"
        request = SetBool.Request()
        request.data = value
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout_s)
        if not future.done() or future.result() is None:
            return False, "service timeout"
        response = future.result()
        return bool(response.success), str(response.message)

    def preflight(self):
        needed = {
            "/navigation/occupancy_grid": 1,
            "/depth_obstacle/state": 1,
            "/navigation/motion_request": 1,
            "/safety/safe_motion_command": 1,
            "/cmd_vel": 0,
        }
        publisher_discovery_ready = self.spin_until(
            lambda: all(
                self.count_publishers(name) == expected
                for name, expected in needed.items()),
            8.0,
        )
        counts = {name: self.count_publishers(name) for name in needed}
        checks = {name: counts[name] == expected for name, expected in needed.items()}
        data_ready = self.spin_until(
            lambda: self.odom is not None and self.chassis is not None
            and self.depth_received_at is not None and self.safe_command is not None
            and self.runnable_depth_samples >= 5,
            10.0,
        )
        depth_fresh = (
            self.depth_received_at is not None
            and time.monotonic() - self.depth_received_at <= 0.5)
        checks.update({
            "publisher_discovery_ready": publisher_discovery_ready,
            "data_ready": data_ready,
            "depth_fresh": depth_fresh,
            "depth_state_runnable": self.depth_state in {"CLEAR", "SLOW"},
            "depth_state_stable_5_samples": self.runnable_depth_samples >= 5,
            "chassis_initially_manual": (
                self.chassis is not None
                and str(self.chassis.control_mode).upper() == "MANUAL"),
            "chassis_feedback_valid": (
                self.chassis is not None and bool(self.chassis.feedback_valid)
                and bool(self.chassis.can_healthy)),
            "navigation_goal_single_subscriber": (
                self.count_subscribers("/navigation/goal") == 1),
        })
        return counts, checks

    def publish_goal(self):
        yaw = self.yaw(self.odom)
        origin = self.odom.pose.pose.position
        goal = PoseStamped()
        goal.header.frame_id = "odom"
        goal.pose.position.x = float(origin.x) + self.distance_m * math.cos(yaw)
        goal.pose.position.y = float(origin.y) + self.distance_m * math.sin(yaw)
        goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.orientation.w = math.cos(yaw / 2.0)
        goal.header.stamp = self.get_clock().now().to_msg()
        self.goal_pub.publish(goal)
        return goal

    def disable_modes(self):
        safety = self.call_mode(self.safety_mode, False)
        chassis = self.call_mode(self.chassis_mode, False)
        stopped = self.spin_until(
            lambda: self.chassis is not None
            and str(self.chassis.control_mode).upper() == "MANUAL"
            and abs(float(self.chassis.linear_velocity)) <= 0.01
            and abs(float(self.chassis.angular_velocity)) <= 0.01,
            3.0,
        )
        return {"safety": safety, "chassis": chassis, "stopped": stopped}


def execute(args):
    if args.ack != ACKNOWLEDGEMENT:
        raise RuntimeError("exact --ack 'PROTOTYPE MOTION READY' is required")
    rclpy.init()
    node = PrototypeCanaryRunner(args.distance_m)
    report = {
        "schema": "prototype_depth_canary_run_v1",
        "phase": args.phase,
        "distance_m": args.distance_m,
        "timeout_s": args.timeout_s,
        "started_unix_s": time.time(),
        "value": False,
    }
    try:
        counts, checks = node.preflight()
        report["publisher_counts"] = counts
        report["preflight_checks"] = checks
        if not all(checks.values()):
            report["reason"] = "PREFLIGHT_FAILED"
            return report
        chassis_enabled = node.call_mode(node.chassis_mode, True)
        report["chassis_enable"] = chassis_enabled
        if not chassis_enabled[0]:
            report["reason"] = "CHASSIS_ENABLE_FAILED"
            return report
        if not node.spin_until(
            lambda: node.chassis is not None
            and str(node.chassis.control_mode).upper() == "AUTONOMOUS", 3.0):
            report["reason"] = "CHASSIS_MODE_NOT_AUTONOMOUS"
            return report
        safety_enabled = node.call_mode(node.safety_mode, True)
        report["safety_enable"] = safety_enabled
        if not safety_enabled[0]:
            report["reason"] = "SAFETY_ENABLE_FAILED"
            return report
        start = node.odom.pose.pose.position
        goal = node.publish_goal()
        report["start"] = {"x": float(start.x), "y": float(start.y)}
        report["goal"] = {
            "x": float(goal.pose.position.x), "y": float(goal.pose.position.y)}
        deadline = time.monotonic() + args.timeout_s
        last_graph_check = 0.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            status = node.navigation_status
            safe = node.safe_command
            now = time.monotonic()
            if now - last_graph_check >= 1.0:
                last_graph_check = now
                runtime_graph_ok = (
                    node.count_publishers("/navigation/motion_request") == 1
                    and node.count_publishers("/safety/safe_motion_command") == 1
                    and node.count_publishers("/cmd_vel") == 0
                    and node.count_subscribers("/navigation/goal") == 1
                )
                if not runtime_graph_ok:
                    report["reason"] = "RUNTIME_GRAPH_CHANGED"
                    break
            if (
                node.chassis is not None
                and str(node.chassis.control_mode).upper() != "AUTONOMOUS"
            ):
                report["reason"] = "CHASSIS_MODE_EXITED"
                break
            if safe is not None and str(safe.reason) in {
                "DEPTH_STATE_STALE", "DEPTH_FAULT", "DEPTH_BLOCKED",
                "EMERGENCY_STOP", "CHASSIS_FEEDBACK_OR_CAN_INVALID",
            }:
                report["reason"] = str(safe.reason)
                break
            if status is not None and bool(status.goal_reached):
                report["reason"] = "GOAL_REACHED"
                report["value"] = True
                break
            if status is not None and str(status.state).upper() in {
                "ABORT", "FAILED", "TIMEOUT", "ABORTED"}:
                report["reason"] = str(status.reason) or str(status.state)
                break
        else:
            report["reason"] = "RUN_TIMEOUT"
    finally:
        report["teardown"] = node.disable_modes()
        report["max_linear_mps"] = node.max_linear_mps
        report["max_angular_radps"] = node.max_angular_radps
        report["status_history"] = node.status_history
        report["finished_unix_s"] = time.time()
        if not report["teardown"]["stopped"]:
            report["value"] = False
            report["reason"] = "STOP_NOT_CONFIRMED"
        elif node.max_linear_mps > args.max_feedback_linear_mps:
            report["value"] = False
            report["reason"] = "FEEDBACK_SPEED_LIMIT_EXCEEDED"
        node.destroy_node()
        rclpy.shutdown()
    return report


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--phase", choices=("straight", "avoid"), required=True)
    parser.add_argument("--distance-m", type=float, default=0.50)
    parser.add_argument("--timeout-s", type=float, default=25.0)
    parser.add_argument("--max-feedback-linear-mps", type=float, default=0.055)
    parser.add_argument("--ack", required=True)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()
    if not 0.20 <= args.distance_m <= 5.00:
        raise SystemExit("distance must be in [0.20, 5.00] m")
    result = execute(args)
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(
        json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(json.dumps(result, sort_keys=True))
    raise SystemExit(0 if result["value"] else 2)


if __name__ == "__main__":
    main()
