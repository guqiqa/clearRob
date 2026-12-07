"""ROS2 boundary node. Motion planning stays in the bundled ROS-free library."""

import itertools
import math
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid as OccupancyGridMsg, Odometry
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from navigation_interfaces.msg import ChassisState, MotionRequest, NavigationStatus

from navigation_stack.direct_navigator import DirectNavigationRequest, DirectNavigator, NavigationPlan
from navigation_stack.geometry import Pose2D, distance as pose_distance, wrap_angle
from navigation_stack.straight_motion import (
    build_arc_trajectory,
    build_straight_to_point,
    build_straight_trajectory,
)
from navigation_stack.grid_planner import PlannerLimits
from navigation_stack.local_avoidance import (
    REASON_NO_SAFE_DETOUR,
    SIDE_NONE,
    STATUS_REPLANNED,
    STATUS_WAIT,
    LocalReplanner,
    ReplanSettings,
    path_side,
    wait_navigation_plan,
)
from navigation_stack.obstacle_model import FREE, OCCUPIED, UNKNOWN, OccupancyGrid
from navigation_stack.profiles import load_config
from navigation_stack.tracker import TrajectoryTracker


class NavigationNode(Node):
    def __init__(self):
        super().__init__("navigation_node")
        self.declare_parameter("profile", "SWEEPING")
        self.declare_parameter("request_ttl_s", 0.20)
        self.declare_parameter("grid_max_age_s", 2.0)
        self.declare_parameter("odom_max_age_s", 0.50)
        self.declare_parameter("post_plan_input_timeout_s", 2.0)
        self.declare_parameter("grid_width", 80)
        self.declare_parameter("grid_height", 80)
        self.declare_parameter("grid_resolution_m", 0.25)
        self.declare_parameter("grid_origin_x", -10.0)
        self.declare_parameter("grid_origin_y", -10.0)
        # Local replanning: only when the remaining trajectory is blocked.
        self.declare_parameter("local_replan_enabled", True)
        self.declare_parameter("replan_cooldown_s", 0.50)
        self.declare_parameter("replan_grid_max_age_s", 2.0)
        self.declare_parameter("replan_failure_confirmations", 1)
        self.declare_parameter("allow_reverse", False)
        # Clearance weight for the grid planner; real-depth maps need a higher
        # weight so smoothed turns keep away from observed obstacle cells.
        self.declare_parameter("planner_clearance_weight", 0.20)
        config_path = Path(get_package_share_directory("navigation_ros2")) / "config" / "operation_profiles.yaml"
        self.navigator = DirectNavigator(load_config(config_path))
        self.profile_name = str(self.get_parameter("profile").value).upper()
        self.planner_limits = PlannerLimits(
            clearance_weight=float(self.get_parameter("planner_clearance_weight").value),
        )
        self.local_replanner = LocalReplanner(
            self.navigator.config,
            self.profile_name,
            self.planner_limits,
            ReplanSettings(
                enabled=bool(self.get_parameter("local_replan_enabled").value),
                cooldown_s=float(self.get_parameter("replan_cooldown_s").value),
                min_clearance_m=0.30,
                failure_confirmations=int(
                    self.get_parameter("replan_failure_confirmations").value),
            ),
        )
        self.request_pub = self.create_publisher(MotionRequest, "/navigation/motion_request", 10)
        self.status_pub = self.create_publisher(NavigationStatus, "/navigation/status", 10)
        self.create_subscription(PoseStamped, "/navigation/goal", self.on_goal, 10)
        # 直线后退目标（网格规划器只会生成朝前的路径，后退必须显式声明）
        self.create_subscription(PoseStamped, "/navigation/goal_reverse", self.on_reverse_goal, 10)
        # 圆弧转角目标（目标位姿即弧线终点与终点航向）
        self.create_subscription(PoseStamped, "/navigation/goal_arc", self.on_arc_goal, 10)
        # 无网格直线目标（短直边用，避免栅格规划带来的路径畸变）
        self.create_subscription(PoseStamped, "/navigation/goal_straight", self.on_straight_goal, 10)
        self.create_subscription(OccupancyGridMsg, "/navigation/occupancy_grid", self.on_grid, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(ChassisState, "/chassis/state", self.on_chassis, 10)
        self.grid = None
        self.pose = None
        self.tracker = None
        self.plan = None
        self.feedback_valid = False
        self.grid_received_at = None
        self.odom_received_at = None
        self.sequence = itertools.count(1)
        self.request_id = ""
        self.started = None
        self.goal_pose = None
        self.completed = False
        self.waiting_for_clearance = False
        self.last_replan_at = None
        self.last_replan_side = SIDE_NONE
        self.replan_count = 0
        self.awaiting_post_plan_inputs = False
        self.post_plan_odom_baseline = None
        self.post_plan_grid_baseline = None
        self.post_plan_wait_started = None
        self.timer = self.create_timer(0.05, self.tick)
        self.get_logger().info("ROS2 navigation framework started")
        self.get_logger().info("hardware_enabled=false can_output=disabled device_control=disabled active_motion_backend=TrajectoryTrackerBackend")

    def on_chassis(self, msg):
        self.feedback_valid = bool(msg.feedback_valid)

    def on_odom(self, msg):
        if msg.header.frame_id and msg.header.frame_id != "odom":
            self.pose = None
            self.odom_received_at = None
            return
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.pose = Pose2D(p.x, p.y, self.yaw(q))
        self.odom_received_at = self.get_clock().now()

    def on_grid(self, msg):
        if msg.header.frame_id and msg.header.frame_id != "odom":
            self.grid = None
            self.grid_received_at = None
            self.get_logger().error("rejected occupancy grid outside local odom frame")
            return
        orientation = msg.info.origin.orientation
        if (abs(orientation.x) > 1e-6 or abs(orientation.y) > 1e-6
                or abs(orientation.z) > 1e-6 or abs(abs(orientation.w) - 1.0) > 1e-6):
            self.grid = None
            self.grid_received_at = None
            self.get_logger().error("rejected rotated occupancy grid; axis-aligned local grid required")
            return
        width, height = msg.info.width, msg.info.height
        raw = msg.data
        cells = tuple(OCCUPIED if v >= 50 else FREE if v >= 0 else UNKNOWN for v in raw)
        self.grid = OccupancyGrid(
            msg.info.resolution, width, height,
            msg.info.origin.position.x, msg.info.origin.position.y,
            cells, unknown_is_blocked=True,
        )
        self.grid_received_at = self.get_clock().now()
        if self.awaiting_post_plan_inputs:
            return
        self._maybe_replan_after_grid(self.grid_received_at)

    def on_goal(self, msg):
        if msg.header.frame_id and msg.header.frame_id != "odom":
            self.request_id = f"nav-{int(self.get_clock().now().nanoseconds)}"
            self.publish_status("ABORT", "", "GOAL_FRAME_MUST_BE_ODOM", True)
            self.publish_request(0.0, 0.0, "STOP", "ABORT", True, "GOAL_FRAME_MUST_BE_ODOM")
            return
        if self.grid is None:
            self.request_id = f"nav-{int(self.get_clock().now().nanoseconds)}"
            self.publish_status("ABORT", "", "NO_OCCUPANCY_GRID", True)
            self.publish_request(0.0, 0.0, "STOP", "ABORT", True, "NO_OCCUPANCY_GRID")
            return
        now = self.get_clock().now()
        if self.grid_received_at is None or (now - self.grid_received_at).nanoseconds / 1e9 > float(self.get_parameter("grid_max_age_s").value):
            self.request_id = f"nav-{int(now.nanoseconds)}"
            self.publish_status("ABORT", "", "OCCUPANCY_GRID_STALE", True)
            self.publish_request(0.0, 0.0, "STOP", "ABORT", True, "OCCUPANCY_GRID_STALE")
            return
        odom_age = float("inf") if self.odom_received_at is None else (now - self.odom_received_at).nanoseconds / 1e9
        if self.pose is None or not self.feedback_valid or odom_age > float(self.get_parameter("odom_max_age_s").value):
            self.request_id = f"nav-{int(self.get_clock().now().nanoseconds)}"
            self.publish_status("ABORT", "", "NO_VALID_LOCALIZATION", True)
            self.publish_request(0.0, 0.0, "STOP", "ABORT", True, "NO_VALID_LOCALIZATION")
            return
        start = self.pose
        goal = Pose2D(msg.pose.position.x, msg.pose.position.y, self.yaw(msg.pose.orientation))
        profile = self.profile_name
        request = DirectNavigationRequest(
            start_pose=start,
            goal_pose=goal,
            occupancy_grid=self.grid,
            operation_mode=profile,
            allow_reverse=bool(self.get_parameter("allow_reverse").value),
            planner_limits=self.planner_limits,
        )
        plan_odom_baseline = self.odom_received_at
        plan_grid_baseline = self.grid_received_at
        self.plan = self.navigator.navigate(request)
        self.request_id = f"nav-{int(self.get_clock().now().nanoseconds)}"
        self.goal_pose = goal
        self.completed = False
        self.waiting_for_clearance = False
        self.replan_count = 0
        self.last_replan_side = SIDE_NONE
        self.started = None
        self._begin_post_plan_wait(
            plan_odom_baseline, plan_grid_baseline, self.get_clock().now())
        self.last_replan_at = self.post_plan_wait_started
        self.tracker = None
        if self.plan.ok and self.plan.trajectory:
            self.tracker = TrajectoryTracker(
                list(self.plan.trajectory),
                self.navigator.config.profiles[profile].tracker_limits,
            )
            side = path_side(
                list(self.plan.planner_path.points),
                start,
                goal,
            ) if self.plan.planner_path is not None else SIDE_NONE
            cost_m = (
                self.plan.planner_path.cost
                if self.plan.planner_path is not None
                else float("inf")
            )
            self.local_replanner.activate(
                goal, self.plan.trajectory, self.last_replan_at.nanoseconds / 1e9,
                side=side, cost_m=cost_m,
            )
            self.last_replan_side = side
            self.publish_status(self.plan.status, self.plan.execution_mode,
                                self.plan.failure_reason, False)
        elif self._replan_recoverable(self.plan):
            # Keep the goal and wait for the next grid instead of aborting.
            self.local_replanner.activate(
                goal, (), self.last_replan_at.nanoseconds / 1e9, side=SIDE_NONE,
            )
            self._enter_wait_for_clearance(self.last_replan_at)
        else:
            self.local_replanner.deactivate()
            self._clear_post_plan_wait()
            self.publish_status(self.plan.status, self.plan.execution_mode,
                                self.plan.failure_reason, True)

    # ------------------------------------------------------ local replanning
    @staticmethod
    def _seconds(now):
        return now.nanoseconds / 1e9

    def _replan_recoverable(self, plan):
        if not bool(self.get_parameter("local_replan_enabled").value):
            return False
        if plan.execution_mode == "WAIT_FOR_CLEARANCE":
            return True
        if plan.ok:
            return False
        reason = plan.failure_reason or ""
        return reason.startswith((
            "NO_PATH", "START_BLOCKED", "GOAL_BLOCKED",
            "SMOOTHING_FAILED", "EXPANSION_LIMIT",
        ))

    def _maybe_replan_after_grid(self, now):
        """Replan only when the remaining trajectory is blocked by the new grid."""
        if not bool(self.get_parameter("local_replan_enabled").value):
            return
        if self.local_replanner.goal_pose is None or self.pose is None:
            return
        if self.completed:
            return
        if self.grid_received_at is None:
            return
        max_age = float(self.get_parameter("replan_grid_max_age_s").value)
        if max_age <= 0.0:
            max_age = float(self.get_parameter("grid_max_age_s").value)
        if (now - self.grid_received_at).nanoseconds / 1e9 > max_age:
            return
        from_index = self.tracker.nearest_index if self.tracker is not None else 0
        replan_odom_baseline = self.odom_received_at
        replan_grid_baseline = self.grid_received_at
        try:
            outcome = self.local_replanner.replan_if_needed(
                self.pose, self.grid, self._seconds(now), from_index=from_index,
            )
        except Exception as exc:  # never let replanning kill the base loop
            self.get_logger().error(f"local replanning failed: {exc}")
            return
        if not outcome.changed:
            return
        if outcome.status == STATUS_REPLANNED:
            plan_finished = self.get_clock().now()
            self._apply_replanned_plan(outcome, plan_finished)
            self.started = None
            self._begin_post_plan_wait(
                replan_odom_baseline, replan_grid_baseline, plan_finished)
        elif outcome.status == STATUS_WAIT:
            self._apply_wait_outcome(now)

    def _apply_replanned_plan(self, outcome, now):
        reason = outcome.reason or "LOCAL_REPLAN"
        self.plan = outcome.plan
        self.tracker = TrajectoryTracker(
            list(outcome.trajectory),
            self.navigator.config.profiles[self.profile_name].tracker_limits,
        )
        self.started = now
        self.completed = False
        self.waiting_for_clearance = False
        self.last_replan_at = now
        self.last_replan_side = outcome.side
        self.replan_count += 1
        self.get_logger().info(
            f"local replan #{self.replan_count}: side={outcome.side} "
            f"cost={outcome.cost_m:.3f}m reason={reason}"
        )
        self.publish_status("REPLANNED", "DIRECT_PATH", reason, False)
        self.publish_request(
            0.0, 0.0, "STOP", "WAITING", True,
            "WAITING_FOR_POST_PLAN_INPUTS",
        )

    def _apply_wait_outcome(self, now):
        was_waiting = self.waiting_for_clearance
        self.plan = wait_navigation_plan()
        self.tracker = None
        self.waiting_for_clearance = True
        self.last_replan_at = now
        if not was_waiting:
            self.get_logger().warn(
                "local replanning found no safe detour; state=WAIT_FOR_CLEARANCE "
                "reason=NO_SAFE_DETOUR"
            )
        self.publish_status(
            "WAIT_FOR_CLEARANCE", "WAIT_FOR_CLEARANCE",
            REASON_NO_SAFE_DETOUR, True,
        )
        self.publish_request(
            0.0, 0.0, "STOP", "WAIT_FOR_CLEARANCE", True,
            REASON_NO_SAFE_DETOUR,
        )

    def _enter_wait_for_clearance(self, now):
        self.waiting_for_clearance = False
        self._apply_wait_outcome(now)

    def on_reverse_goal(self, msg):
        """Execute a straight backwards segment from the current pose.

        The goal position must lie behind the robot (body -x, +-30 deg); the
        distance is taken from that goal. Grid planning is bypassed on purpose:
        a straight reverse cannot be expressed as a forward-facing path.
        """
        now = self.get_clock().now()
        if msg.header.frame_id and msg.header.frame_id != "odom":
            self.request_id = f"nav-{int(now.nanoseconds)}"
            self.publish_status("ABORT", "REVERSE", "REVERSE_GOAL_FRAME_MUST_BE_ODOM", True)
            self.publish_request(0.0, 0.0, "STOP", "ABORT", True, "REVERSE_GOAL_FRAME_MUST_BE_ODOM")
            return
        odom_age = float("inf") if self.odom_received_at is None else (now - self.odom_received_at).nanoseconds / 1e9
        if self.pose is None or not self.feedback_valid or odom_age > float(self.get_parameter("odom_max_age_s").value):
            self.request_id = f"nav-{int(now.nanoseconds)}"
            self.publish_status("ABORT", "REVERSE", "NO_VALID_LOCALIZATION", True)
            self.publish_request(0.0, 0.0, "STOP", "ABORT", True, "NO_VALID_LOCALIZATION")
            return
        target = Pose2D(msg.pose.position.x, msg.pose.position.y, self.pose.yaw)
        length = pose_distance(self.pose, target)
        bearing = math.atan2(target.y - self.pose.y, target.x - self.pose.x)
        behind_error = wrap_angle(bearing - (self.pose.yaw + math.pi))
        if length < 0.05 or abs(behind_error) > math.radians(30.0):
            self.request_id = f"nav-{int(now.nanoseconds)}"
            self.publish_status("ABORT", "REVERSE", "REVERSE_GOAL_NOT_BEHIND", True)
            self.publish_request(0.0, 0.0, "STOP", "ABORT", True, "REVERSE_GOAL_NOT_BEHIND")
            return
        profile = str(self.get_parameter("profile").value).upper()
        limits = self.navigator.config.profiles[profile].template_limits
        try:
            trajectory = build_straight_trajectory(self.pose, length, limits, reverse=True)
        except ValueError as exc:
            self.request_id = f"nav-{int(now.nanoseconds)}"
            self.publish_status("ABORT", "REVERSE", f"REVERSE_BUILD_FAILED:{exc}", True)
            self.publish_request(0.0, 0.0, "STOP", "ABORT", True, f"REVERSE_BUILD_FAILED:{exc}")
            return
        self.plan = NavigationPlan(status="OK", execution_mode="REVERSE", trajectory=trajectory)
        self.request_id = f"nav-{int(now.nanoseconds)}"
        self.tracker = TrajectoryTracker(
            list(trajectory), self.navigator.config.profiles[profile].tracker_limits)
        self.started = now
        self._adopt_grid_free_goal()
        self.publish_status("OK", "REVERSE", "", False)

    def on_arc_goal(self, msg):
        """Execute a constant-curvature arc to the target pose (no grid planning).

        Used for forward arc corners: the tracker gets a feed-forward angular
        velocity, so a 90 degree turn no longer becomes a straight-chord
        cross-track failure. Arc radius is derived from chord and heading change.
        """
        now = self.get_clock().now()
        if msg.header.frame_id and msg.header.frame_id != "odom":
            self.request_id = f"nav-{int(now.nanoseconds)}"
            self.publish_status("ABORT", "ARC", "ARC_GOAL_FRAME_MUST_BE_ODOM", True)
            self.publish_request(0.0, 0.0, "STOP", "ABORT", True, "ARC_GOAL_FRAME_MUST_BE_ODOM")
            return
        odom_age = float("inf") if self.odom_received_at is None else (now - self.odom_received_at).nanoseconds / 1e9
        if self.pose is None or not self.feedback_valid or odom_age > float(self.get_parameter("odom_max_age_s").value):
            self.request_id = f"nav-{int(now.nanoseconds)}"
            self.publish_status("ABORT", "ARC", "NO_VALID_LOCALIZATION", True)
            self.publish_request(0.0, 0.0, "STOP", "ABORT", True, "NO_VALID_LOCALIZATION")
            return
        target_yaw = self.yaw(msg.pose.orientation)
        profile = str(self.get_parameter("profile").value).upper()
        limits = self.navigator.config.profiles[profile].template_limits
        try:
            trajectory = build_arc_trajectory(
                self.pose, msg.pose.position.x, msg.pose.position.y, target_yaw, limits)
        except ValueError as exc:
            self.request_id = f"nav-{int(now.nanoseconds)}"
            self.publish_status("ABORT", "ARC", f"ARC_BUILD_FAILED:{exc}", True)
            self.publish_request(0.0, 0.0, "STOP", "ABORT", True, f"ARC_BUILD_FAILED:{exc}")
            return
        self.plan = NavigationPlan(status="OK", execution_mode="ARC", trajectory=trajectory)
        self.request_id = f"nav-{int(now.nanoseconds)}"
        self.tracker = TrajectoryTracker(
            list(trajectory), self.navigator.config.profiles[profile].tracker_limits)
        self.started = now
        self._adopt_grid_free_goal()
        self.publish_status("OK", "ARC", "", False)

    def on_straight_goal(self, msg):
        """Execute a straight forward segment to the given point (grid-free)."""
        now = self.get_clock().now()
        if msg.header.frame_id and msg.header.frame_id != "odom":
            self.request_id = f"nav-{int(now.nanoseconds)}"
            self.publish_status("ABORT", "STRAIGHT", "STRAIGHT_GOAL_FRAME_MUST_BE_ODOM", True)
            self.publish_request(0.0, 0.0, "STOP", "ABORT", True, "STRAIGHT_GOAL_FRAME_MUST_BE_ODOM")
            return
        odom_age = float("inf") if self.odom_received_at is None else (now - self.odom_received_at).nanoseconds / 1e9
        if self.pose is None or not self.feedback_valid or odom_age > float(self.get_parameter("odom_max_age_s").value):
            self.request_id = f"nav-{int(now.nanoseconds)}"
            self.publish_status("ABORT", "STRAIGHT", "NO_VALID_LOCALIZATION", True)
            self.publish_request(0.0, 0.0, "STOP", "ABORT", True, "NO_VALID_LOCALIZATION")
            return
        profile = str(self.get_parameter("profile").value).upper()
        limits = self.navigator.config.profiles[profile].template_limits
        try:
            trajectory = build_straight_to_point(
                self.pose, msg.pose.position.x, msg.pose.position.y, limits)
        except ValueError as exc:
            self.request_id = f"nav-{int(now.nanoseconds)}"
            self.publish_status("ABORT", "STRAIGHT", f"STRAIGHT_BUILD_FAILED:{exc}", True)
            self.publish_request(0.0, 0.0, "STOP", "ABORT", True, f"STRAIGHT_BUILD_FAILED:{exc}")
            return
        self.plan = NavigationPlan(status="OK", execution_mode="STRAIGHT", trajectory=trajectory)
        self.request_id = f"nav-{int(now.nanoseconds)}"
        self.tracker = TrajectoryTracker(
            list(trajectory), self.navigator.config.profiles[profile].tracker_limits)
        self.started = now
        self._adopt_grid_free_goal()
        self.publish_status("OK", "STRAIGHT", "", False)

    def _adopt_grid_free_goal(self):
        # Reverse/arc/straight goals bypass grid planning, so local replanning
        # must not attach to them.
        self.local_replanner.deactivate()
        self.goal_pose = None
        self.completed = False
        self.waiting_for_clearance = False

    @staticmethod
    def _is_newer(received_at, baseline):
        return received_at is not None and (
            baseline is None or received_at.nanoseconds > baseline.nanoseconds
        )

    def _post_plan_inputs_ready(self):
        return (
            self._is_newer(self.odom_received_at, self.post_plan_odom_baseline)
            and self._is_newer(self.grid_received_at, self.post_plan_grid_baseline)
        )

    def _begin_post_plan_wait(self, odom_baseline, grid_baseline, started_at):
        self.awaiting_post_plan_inputs = True
        self.post_plan_odom_baseline = odom_baseline
        self.post_plan_grid_baseline = grid_baseline
        self.post_plan_wait_started = started_at

    def _clear_post_plan_wait(self):
        self.awaiting_post_plan_inputs = False
        self.post_plan_odom_baseline = None
        self.post_plan_grid_baseline = None
        self.post_plan_wait_started = None

    @staticmethod
    def yaw(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def tick(self):
        if self.plan is None:
            return
        now = self.get_clock().now()
        if self.awaiting_post_plan_inputs:
            if self._post_plan_inputs_ready():
                self._clear_post_plan_wait()
                self.started = now
                self.last_replan_at = now
                self.get_logger().info(
                    "post-plan odometry and occupancy grid refreshed; starting trajectory"
                )
            else:
                waited = (
                    (now - self.post_plan_wait_started).nanoseconds / 1e9
                    if self.post_plan_wait_started is not None else float("inf")
                )
                timeout_s = float(
                    self.get_parameter("post_plan_input_timeout_s").value)
                if waited > timeout_s:
                    self.publish_request(
                        0.0, 0.0, "STOP", "ABORT", True,
                        "POST_PLAN_INPUT_REFRESH_TIMEOUT")
                    self.publish_status(
                        "ABORT", self.plan.execution_mode,
                        "POST_PLAN_INPUT_REFRESH_TIMEOUT", True)
                    self.plan = None
                    self.tracker = None
                    self.local_replanner.deactivate()
                    self._clear_post_plan_wait()
                else:
                    self.publish_request(
                        0.0, 0.0, "STOP", "WAITING", True,
                        "WAITING_FOR_POST_PLAN_INPUTS")
                    self.publish_status(
                        "WAITING", self.plan.execution_mode,
                        "WAITING_FOR_POST_PLAN_INPUTS", True)
                return
        odom_age = float("inf") if self.odom_received_at is None else (now - self.odom_received_at).nanoseconds / 1e9
        if not self.feedback_valid or odom_age > float(self.get_parameter("odom_max_age_s").value):
            self.publish_request(0.0, 0.0, "STOP", "ABORT", True, "LOCALIZATION_FEEDBACK_STALE")
            self.publish_status("ABORT", self.plan.execution_mode, "LOCALIZATION_FEEDBACK_STALE", True)
            self.plan = None
            self.tracker = None
            self.local_replanner.deactivate()
            return
        elapsed = (now - self.started).nanoseconds / 1e9 if self.started else 0.0
        if self.tracker is None:
            self.publish_request(0.0, 0.0, "STOP", self.plan.status, True,
                                 self.plan.failure_reason or self.plan.execution_mode)
            return
        pose = self.pose or self.plan.trajectory[0].pose
        cmd, status = self.tracker.update(pose, elapsed)
        stop = status.state in {"COMPLETED", "TIMEOUT", "ABORTED"}
        if status.state == "COMPLETED" and not self.completed:
            self.completed = True
            self.local_replanner.deactivate()
            self.get_logger().info(
                f"navigation goal reached: request_id={self.request_id} "
                f"replans={self.replan_count}"
            )
        self.publish_request(0.0 if stop else cmd.linear_x,
                             0.0 if stop else cmd.angular_z, cmd.phase,
                             status.state, stop, status.reason)
        self.publish_status(status.state, self.plan.execution_mode, status.reason, stop,
                            status.progress, status.state == "COMPLETED")

    def publish_request(self, linear, angular, phase, state, stop, reason):
        msg = MotionRequest()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "odom"
        msg.request_id = self.request_id
        msg.sequence = next(self.sequence)
        msg.ttl_s = float(self.get_parameter("request_ttl_s").value)
        msg.linear_x, msg.angular_z = linear, angular
        msg.phase, msg.state = phase, state
        msg.progress = 0.0
        msg.stop_required, msg.reason = stop, reason
        if self.plan:
            msg.safety_constraints = list(self.plan.safety_constraints)
        self.request_pub.publish(msg)

    def publish_status(self, state, mode, reason, stop, progress=0.0, reached=False):
        msg = NavigationStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state, msg.execution_mode = state, mode
        msg.request_id, msg.progress = self.request_id, progress
        msg.reason, msg.stop_required, msg.goal_reached = reason, stop, reached
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = NavigationNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
