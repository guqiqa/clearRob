"""ROS2 safety node. Hardware commands remain isolated in chassis_adapter."""

import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from navigation_interfaces.msg import ChassisState, MotionRequest, SafeMotionCommand

from .core import Chassis, Request, apply_depth_guard, validate_request


class SafetySupervisor(Node):
    def __init__(self):
        super().__init__("safety_supervisor")
        self.declare_parameter("motion_request_ttl_s", 0.20)
        self.declare_parameter("max_linear_x_mps", 0.50)
        self.declare_parameter("max_angular_z_radps", 1.00)
        self.declare_parameter("command_publish_rate_hz", 20.0)
        self.declare_parameter("hardware_enabled", False)
        self.declare_parameter("depth_guard_required", True)
        self.declare_parameter("depth_state_timeout_s", 0.50)
        self.declare_parameter("depth_slow_max_linear_mps", 0.06)
        if bool(self.get_parameter("hardware_enabled").value):
            raise RuntimeError("hardware_enabled=true is prohibited in this framework version")
        self.auto_enabled = False
        self.estop = False
        self.chassis = Chassis()
        self.last_chassis_at = None
        self.request = None
        self.sequence = 0
        self.last_request_sequence = 0
        self.last_decision_signature = None
        self.depth_state = None
        self.last_depth_state_at = None
        self.safe_pub = self.create_publisher(SafeMotionCommand, "/safety/safe_motion_command", 10)
        self.twist_pub = self.create_publisher(Twist, "/chassis/cmd_vel_dry_run", 10)
        self.status_pub = self.create_publisher(String, "/safety/status", 10)
        self.create_subscription(MotionRequest, "/navigation/motion_request", self.on_request, 10)
        self.create_subscription(ChassisState, "/chassis/state", self.on_chassis, 10)
        self.create_subscription(Bool, "/safety/emergency_stop", self.on_estop, 10)
        self.create_subscription(String, "/depth_obstacle/state", self.on_depth_state, 10)
        self.create_service(SetBool, "/control/set_autonomous_mode", self.on_mode)
        rate = max(1.0, float(self.get_parameter("command_publish_rate_hz").value))
        self.timer = self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info("Safety supervisor ready; hardware_enabled=false; Twist output=/chassis/cmd_vel_dry_run")

    def on_request(self, msg):
        now = time.monotonic()
        if int(msg.sequence) <= self.last_request_sequence:
            self.request = Request(int(msg.sequence), now, 0.0, 0.0, 0.0,
                                   "ABORT", True, "NON_MONOTONIC_REQUEST_SEQUENCE")
            return
        self.last_request_sequence = int(msg.sequence)
        self.request = Request(msg.sequence, now, float(msg.ttl_s),
                               float(msg.linear_x), float(msg.angular_z), msg.state,
                               msg.stop_required, msg.reason)

    def on_chassis(self, msg):
        self.chassis = Chassis(msg.control_mode, msg.motion_allowed, msg.emergency_stop,
                               msg.can_healthy, msg.feedback_valid, msg.fault_reason)
        self.last_chassis_at = time.monotonic()

    def on_estop(self, msg):
        self.estop = bool(msg.data)

    def on_depth_state(self, msg):
        self.depth_state = str(msg.data).upper()
        self.last_depth_state_at = time.monotonic()

    def on_mode(self, request, response):
        self.auto_enabled = bool(request.data)
        if not self.auto_enabled:
            self.request = None
        response.success = True
        response.message = "autonomous mode enabled" if self.auto_enabled else "autonomous mode disabled; stop requested"
        return response

    def tick(self):
        req = self.request or Request(0, 0.0, 0.0, 0.0, 0.0, "STOPPED", True, "NO_REQUEST")
        now = time.monotonic()
        chassis = self.chassis
        if self.last_chassis_at is None or now - self.last_chassis_at > 0.25:
            chassis = Chassis(chassis.control_mode, False, chassis.emergency_stop,
                              False, False, "CHASSIS_STATE_HEARTBEAT_LOST")
        decision = validate_request(
            req, chassis, now, self.auto_enabled, self.estop,
            float(self.get_parameter("max_linear_x_mps").value),
            float(self.get_parameter("max_angular_z_radps").value),
        )
        if bool(self.get_parameter("depth_guard_required").value):
            depth_age = (float("inf") if self.last_depth_state_at is None
                         else now - self.last_depth_state_at)
            decision = apply_depth_guard(
                decision, self.depth_state, depth_age,
                float(self.get_parameter("depth_state_timeout_s").value),
                float(self.get_parameter("depth_slow_max_linear_mps").value),
            )
        self.sequence += 1
        safe = SafeMotionCommand()
        safe.header.stamp = self.get_clock().now().to_msg()
        safe.sequence = self.sequence
        safe.linear_x, safe.angular_z = decision.linear_x, decision.angular_z
        safe.enable, safe.stop_required = decision.enabled, decision.stop_required
        safe.emergency_stop, safe.source = decision.emergency_stop, "safety_supervisor"
        safe.reason, safe.ttl_s = decision.reason, 0.10
        self.safe_pub.publish(safe)
        twist = Twist()
        twist.linear.x, twist.angular.z = decision.linear_x, decision.angular_z
        self.twist_pub.publish(twist)
        status = String()
        status.data = f"{'APPROVED' if decision.enabled else 'STOP'}:{decision.reason}"
        self.status_pub.publish(status)
        signature = (decision.enabled, decision.emergency_stop, decision.reason)
        if signature != self.last_decision_signature:
            self.get_logger().info(
                f"motion decision enabled={decision.enabled} estop={decision.emergency_stop} reason={decision.reason}"
            )
            self.last_decision_signature = signature


def main(args=None):
    rclpy.init(args=args)
    node = SafetySupervisor()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
