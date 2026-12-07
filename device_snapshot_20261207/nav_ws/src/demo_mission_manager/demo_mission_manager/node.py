"""ROS 2 wrapper for the fixed demo missions (M1/M2/M3)."""

from __future__ import annotations

import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

from navigation_interfaces.msg import ChassisState, NavigationStatus

from demo_mission_manager.mission import (
    MissionConfig,
    MissionExecutor,
    Pose,
    STATE_ABORTED,
    STATE_CHASSIS_FAULT,
    STATE_ESTOP,
    STATE_IDLE,
    STATE_LOCALIZATION_FAULT,
    STATE_RUNNING,
    STATE_TIMEOUT,
)


class DemoMissionManager(Node):
    """Sequences fixed goals through navigation_node and reports task state."""

    def __init__(self):
        super().__init__("demo_mission_manager")
        self.declare_parameter("task", "FORWARD")
        self.declare_parameter("distance_m", 1.0)
        self.declare_parameter("side_m", 2.0)
        self.declare_parameter("corner_radius_m", 0.8)
        self.declare_parameter("waypoint_step_m", 0.4)
        self.declare_parameter("goal_timeout_s", 90.0)
        self.declare_parameter("mission_timeout_s", 900.0)
        self.declare_parameter("odom_timeout_s", 1.5)
        self.declare_parameter("chassis_timeout_s", 1.5)
        self.declare_parameter("auto_enable_autonomous_mode", False)
        self.declare_parameter("disable_after_finish", True)
        self.declare_parameter("status_rate_hz", 2.0)

        cfg = MissionConfig(
            task=str(self.get_parameter("task").value).upper(),
            distance_m=float(self.get_parameter("distance_m").value),
            side_m=float(self.get_parameter("side_m").value),
            corner_radius_m=float(self.get_parameter("corner_radius_m").value),
            waypoint_step_m=float(self.get_parameter("waypoint_step_m").value),
            goal_timeout_s=float(self.get_parameter("goal_timeout_s").value),
            mission_timeout_s=float(self.get_parameter("mission_timeout_s").value),
        )
        self.mission = MissionExecutor(cfg)
        self.odom_timeout = float(self.get_parameter("odom_timeout_s").value)
        self.chassis_timeout = float(self.get_parameter("chassis_timeout_s").value)
        self.auto_enable = bool(self.get_parameter("auto_enable_autonomous_mode").value)
        self.disable_after_finish = bool(self.get_parameter("disable_after_finish").value)
        status_rate = max(0.5, float(self.get_parameter("status_rate_hz").value))

        self.pose = None
        self.pose_time = 0.0
        self.feedback_valid = False
        self.feedback_time = 0.0
        self.estop = False
        self.safety_status = ""
        self.last_status_text = ""
        self._last_status_publish = 0.0
        self._autonomous_enable_pending = False

        self.goal_pub = self.create_publisher(PoseStamped, "/navigation/goal", 10)
        self.reverse_goal_pub = self.create_publisher(PoseStamped, "/navigation/goal_reverse", 10)
        self.arc_goal_pub = self.create_publisher(PoseStamped, "/navigation/goal_arc", 10)
        self.straight_goal_pub = self.create_publisher(PoseStamped, "/navigation/goal_straight", 10)
        self.status_pub = self.create_publisher(String, "/demo_mission/status", 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(NavigationStatus, "/navigation/status", self.on_nav_status, 10)
        self.create_subscription(ChassisState, "/chassis/state", self.on_chassis, 10)
        self.create_subscription(Bool, "/safety/emergency_stop", self.on_estop, 10)
        self.create_subscription(String, "/safety/status", self.on_safety_status, 10)
        self.create_service(Trigger, "/demo_mission/start", self.on_start)
        self.create_service(Trigger, "/demo_mission/stop", self.on_stop)
        self.mode_client = self.create_client(SetBool, "/control/set_autonomous_mode")
        self.create_timer(1.0 / status_rate, self.tick)
        self.get_logger().info("demo_mission_manager ready task=%s" % cfg.task)

    # ------------------------------------------------------------- callbacks
    def on_odom(self, msg):
        if msg.header.frame_id and msg.header.frame_id != "odom":
            self.pose = None
            return
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = Pose(p.x, p.y, yaw)
        self.pose_time = time.monotonic()

    def on_chassis(self, msg):
        self.feedback_valid = bool(msg.feedback_valid)
        self.feedback_time = time.monotonic()

    def on_estop(self, msg):
        self.estop = bool(msg.data)

    def on_safety_status(self, msg):
        self.safety_status = msg.data

    def on_nav_status(self, msg):
        if self.mission.state != STATE_RUNNING:
            return
        old_state = self.mission.state
        goal = self.mission.on_navigation_status(
            time.monotonic(), msg.state, msg.reason, bool(msg.goal_reached),
            msg.request_id, bool(msg.stop_required))
        if goal is not None:
            self.send_goal(goal)
        elif old_state == STATE_RUNNING and self.mission.state != STATE_RUNNING:
            self.stop_motion(self.mission.reason or self.mission.state.lower())
            self.publish_status(force=True)

    def on_start(self, request, response):
        if self.mission.state == STATE_RUNNING:
            response.success = False
            response.message = "mission already running"
            return response
        now = time.monotonic()
        if str(self.get_parameter("task").value).upper() == "STOP":
            self.mission.stop("explicit_stop_task")
            self.stop_motion(self.mission.reason)
            self.publish_status(force=True)
            response.success = True
            response.message = self.mission.summary(now)
            return response
        if self.pose is None or now - self.pose_time > self.odom_timeout:
            response.success = False
            response.message = "no fresh /odom available"
            return response
        if not self.feedback_valid or now - self.feedback_time > self.chassis_timeout:
            response.success = False
            response.message = "no valid /chassis/state feedback"
            return response
        if self.estop:
            response.success = False
            response.message = "emergency stop is active"
            return response

        if self.auto_enable and not self.mode_client.service_is_ready():
            response.success = False
            response.message = "/control/set_autonomous_mode not available"
            return response
        goal = self.mission.start(self.pose, now)
        if self.auto_enable and goal is not None:
            self._autonomous_enable_pending = True
            request = SetBool.Request()
            request.data = True
            future = self.mode_client.call_async(request)
            future.add_done_callback(lambda result: self.on_autonomous_enable_done(result, goal))
        elif goal is not None:
            self.send_goal(goal)
        self.publish_status(force=True)
        response.success = True
        response.message = (
            "mission accepted; waiting for autonomous-mode confirmation"
            if self._autonomous_enable_pending else self.mission.summary(now)
        )
        return response

    def on_stop(self, request, response):
        self.mission.stop("operator_stop")
        self.stop_motion("operator_stop")
        self.publish_status(force=True)
        response.success = True
        response.message = self.mission.summary(time.monotonic())
        return response

    # -------------------------------------------------------------- dispatch
    def send_goal(self, goal):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "odom"
        msg.pose.position.x = float(goal.pose.x)
        msg.pose.position.y = float(goal.pose.y)
        msg.pose.orientation.z = math.sin(0.5 * goal.pose.yaw)
        msg.pose.orientation.w = math.cos(0.5 * goal.pose.yaw)
        if goal.kind == "reverse":
            self.reverse_goal_pub.publish(msg)
        elif goal.kind == "arc":
            self.arc_goal_pub.publish(msg)
        elif goal.kind == "straight":
            self.straight_goal_pub.publish(msg)
        else:
            self.goal_pub.publish(msg)
        self.get_logger().info("goal %d/%d kind=%s x=%.2f y=%.2f yaw=%.1fdeg" % (
            self.mission.index + 1, len(self.mission.goals), goal.kind,
            goal.pose.x, goal.pose.y, math.degrees(goal.pose.yaw)))

    def set_autonomous_mode(self, enabled):
        if not self.mode_client.service_is_ready():
            self.get_logger().warn("/control/set_autonomous_mode not available")
            return False
        request = SetBool.Request()
        request.data = bool(enabled)
        self.mode_client.call_async(request)
        return True

    def on_autonomous_enable_done(self, future, goal):
        self._autonomous_enable_pending = False
        try:
            result = future.result()
            enabled = result is not None and bool(result.success)
            failure = result.message if result is not None else "empty service response"
        except Exception as exc:
            enabled = False
            failure = str(exc)
        if self.mission.state != STATE_RUNNING:
            return
        now = time.monotonic()
        if not enabled:
            self.mission.on_fault(STATE_ABORTED, "autonomous_mode_enable_failed:%s" % failure)
            self.stop_motion(self.mission.reason)
        elif self.estop:
            self.mission.on_fault(STATE_ESTOP, "emergency_stop_during_start")
            self.stop_motion(self.mission.reason)
        elif self.pose is None or now - self.pose_time > self.odom_timeout:
            self.mission.on_fault(STATE_LOCALIZATION_FAULT, "odom_stale_during_start")
            self.stop_motion(self.mission.reason)
        elif not self.feedback_valid or now - self.feedback_time > self.chassis_timeout:
            self.mission.on_fault(STATE_CHASSIS_FAULT, "chassis_feedback_stale_during_start")
            self.stop_motion(self.mission.reason)
        else:
            self.send_goal(goal)
        self.publish_status(force=True)

    def stop_motion(self, reason):
        self._autonomous_enable_pending = False
        # Fail-safe stop: disabling the safety layer forces the chassis output to zero.
        if self.disable_after_finish:
            self.set_autonomous_mode(False)
        self.get_logger().warn("mission stopped: %s" % reason)

    # ------------------------------------------------------------------ tick
    def tick(self):
        now = time.monotonic()
        if self.mission.state == STATE_RUNNING:
            if self.estop:
                self.mission.on_fault(STATE_ESTOP, "emergency_stop")
                self.stop_motion("emergency_stop")
            elif self.pose is None or now - self.pose_time > self.odom_timeout:
                self.mission.on_fault(STATE_LOCALIZATION_FAULT, "odom_timeout")
                self.stop_motion("localization_fault")
            elif not self.feedback_valid or now - self.feedback_time > self.chassis_timeout:
                self.mission.on_fault(STATE_CHASSIS_FAULT, "chassis_feedback_lost")
                self.stop_motion("chassis_fault")
            elif "AUTONOMOUS_MODE_DISABLED" in self.safety_status and now - self.mission.started_s > 1.0:
                self.mission.on_fault(STATE_ABORTED, "autonomous_mode_disabled")
                self.stop_motion("autonomous_mode_disabled")
                self.get_logger().error("safety layer reports AUTONOMOUS_MODE_DISABLED")
            else:
                timeout = self.mission.tick(now)
                if timeout is not None:
                    self.stop_motion(timeout)
        self.publish_status()

    def publish_status(self, force=False):
        now = time.monotonic()
        text = self.mission.summary(now)
        if not force and text == self.last_status_text and now - self._last_status_publish < 0.5:
            return
        self.last_status_text = text
        self._last_status_publish = now
        self.status_pub.publish(String(data=text))
        if self.mission.state not in (STATE_RUNNING, STATE_IDLE):
            self.get_logger().info("mission status: " + text)


def main(args=None):
    rclpy.init(args=args)
    node = DemoMissionManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            node.set_autonomous_mode(False)
        except Exception:
            # SIGTERM may already have shut the rclpy context down
            pass
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
