"""Deterministic differential-drive simulation; never opens CAN or UDP sockets."""

import math
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from navigation_interfaces.msg import ChassisState, SafeMotionCommand


class ChassisAdapter(Node):
    def __init__(self):
        super().__init__("chassis_adapter")
        self.declare_parameter("hardware_enabled", False)
        self.declare_parameter("wheel_radius_m", 0.10)
        self.declare_parameter("track_width_m", 0.60)
        self.declare_parameter("max_linear_x_mps", 0.50)
        self.declare_parameter("max_angular_z_radps", 1.00)
        if bool(self.get_parameter("hardware_enabled").value):
            raise RuntimeError("hardware_enabled=true is prohibited in this framework version")
        self.v = self.w = self.x = self.y = self.yaw = 0.0
        self.last_time = time.monotonic()
        self.last_command = time.monotonic()
        self.command_ttl_s = 0.0
        self.last_safe_sequence = 0
        self.motion_active = False
        self.publisher = self.create_publisher(ChassisState, "/chassis/state", 10)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.create_subscription(SafeMotionCommand, "/safety/safe_motion_command", self.on_command, 10)
        self.tf = TransformBroadcaster(self)
        self.timer = self.create_timer(0.05, self.tick)
        self.get_logger().info("ROS2 navigation framework started")
        self.get_logger().info("hardware_enabled=false can_output=disabled device_control=disabled active_motion_backend=TrajectoryTrackerBackend")

    def on_command(self, msg):
        now = time.monotonic()
        self.last_command = now
        self.command_ttl_s = float(msg.ttl_s)
        if int(msg.sequence) <= self.last_safe_sequence:
            self.v = self.w = 0.0
            self.motion_active = False
            self.get_logger().error("dry-run rejected non-monotonic safe-command sequence")
            return
        self.last_safe_sequence = int(msg.sequence)
        if msg.emergency_stop or msg.stop_required or not msg.enable:
            self.v = self.w = 0.0
            if self.motion_active:
                self.get_logger().warning(f"dry-run motion stopped: {msg.reason}")
            self.motion_active = False
            return
        vmax = float(self.get_parameter("max_linear_x_mps").value)
        if not math.isfinite(msg.ttl_s) or msg.ttl_s <= 0.0:
            self.v = self.w = 0.0
            self.motion_active = False
            self.get_logger().error("dry-run rejected invalid command TTL")
            return
        if abs(msg.linear_x) > vmax or abs(msg.angular_z) > float(self.get_parameter("max_angular_z_radps").value):
            self.v = self.w = 0.0
            self.motion_active = False
            self.get_logger().error("dry-run rejected out-of-range safe command")
            return
        if abs(msg.linear_x) < 1e-9 and abs(msg.angular_z) > 1e-9:
            self.v = self.w = 0.0
            self.motion_active = False
            self.get_logger().error("dry-run rejected zero-radius rotation")
            return
        self.v, self.w = msg.linear_x, msg.angular_z
        if not self.motion_active:
            self.get_logger().info("dry-run motion started; no device output is connected")
        self.motion_active = True

    def tick(self):
        now = time.monotonic()
        dt = min(0.1, max(0.0, now - self.last_time))
        self.last_time = now
        if now - self.last_command > min(self.command_ttl_s, 0.25):
            self.v = self.w = 0.0
            if self.motion_active:
                self.get_logger().warning("dry-run command TTL expired; simulated motion stopped")
                self.motion_active = False
        self.yaw = math.atan2(math.sin(self.yaw + self.w * dt), math.cos(self.yaw + self.w * dt))
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        stamp = self.get_clock().now().to_msg()
        state = ChassisState()
        state.header.stamp, state.header.frame_id = stamp, "base_link"
        state.control_mode, state.motion_allowed = "AUTONOMOUS", True
        state.can_healthy = state.feedback_valid = True
        state.linear_velocity, state.angular_velocity = self.v, self.w
        radius = float(self.get_parameter("wheel_radius_m").value)
        track = float(self.get_parameter("track_width_m").value)
        left = (self.v - self.w * track / 2) / radius * 60 / (2 * math.pi)
        right = (self.v + self.w * track / 2) / radius * 60 / (2 * math.pi)
        state.wheel_rpm = [left, left, right, right]
        state.safety_state = "SIMULATED_RUNNING" if abs(self.v) + abs(self.w) > 0 else "SIMULATED_STOPPED"
        state.command_age_s = now - self.last_command
        self.publisher.publish(state)
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, "odom", "base_link"
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = self.v, self.w
        self.odom_pub.publish(odom)
        transform = TransformStamped()
        transform.header, transform.child_frame_id = odom.header, "base_link"
        transform.transform.translation.x, transform.transform.translation.y = self.x, self.y
        transform.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = ChassisAdapter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
