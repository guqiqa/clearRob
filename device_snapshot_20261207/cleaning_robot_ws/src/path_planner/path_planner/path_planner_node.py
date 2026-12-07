#!/usr/bin/env python3
"""
path_planner/path_planner_node.py — Coverage path planner for the real robot.

Integrates the boustrophedon planner with the intent-driven chassis:
  - Listens for planning triggers ("GO" / "GO_ROAD") on `control/trigger_planning`
  - Generates waypoints: zigzag (AUTO_SWEEP) or road JSON (ROAD_SWEEP)
  - Executes them through WaypointExecutor -> /chassis/intent (no Nav2)

Subscribes:
  - control/trigger_planning  (std_msgs/String): "GO" / "GO_ROAD"
  - master/task/area          (cleaning_robot_interfaces/TaskArea)
  - /gps/status               (std_msgs/String)
  - /odom                     (nav_msgs/Odometry)
Publishes:
  - /chassis/intent           (std_msgs/String): motion commands via executor
  - planner/status            (std_msgs/String): "idle" / "planning" / "executing"
"""

import json
import math
import os
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String

try:
    from cleaning_robot_interfaces.msg import TaskArea
except ImportError:  # pragma: no cover - generated at build time
    TaskArea = None

from cleaning_robot_common.config import (
    TOPIC_AREA_TASK,
    TOPIC_CHASSIS_INTENT,
    TOPIC_GPS_STATUS,
    TOPIC_ODOM,
    TOPIC_PLANNER_STATUS,
    TOPIC_TRIGGER_PLANNING,
)

from path_planner.waypoint_executor import WaypointExecutor
from path_planner.zigzag import generate_zigzag_path, smart_sweep_direction


class PathPlannerNode(Node):
    def __init__(self) -> None:
        super().__init__("path_planner")

        # ---- params ----
        self.declare_parameter("zone", [0.0, 0.0, 5.0, 8.0])      # x0,y0,x1,y1 zone
        self.declare_parameter("sweep_spacing", 0.6)              # cleaning width
        self.declare_parameter("road_path", "/root/road_path.json")
        self.declare_parameter("intent_topic", TOPIC_CHASSIS_INTENT)
        self.declare_parameter("odom_topic", TOPIC_ODOM)
        self.declare_parameter("task_area_topic", TOPIC_AREA_TASK)
        self.declare_parameter("task_area_json", "/root/cleaning_robot_ws/maps/latest_task_area.json")
        self.declare_parameter("rtk_status_topic", TOPIC_GPS_STATUS)
        self.declare_parameter("rtk_min_quality", 4)
        self.declare_parameter("rtk_pause_quality", 2)
        self.declare_parameter("rtk_status_timeout_s", 2.0)

        z = self.get_parameter("zone").value
        self._zone = [(z[0], z[1]), (z[2], z[1]), (z[2], z[3]), (z[0], z[3])]
        self._sweep_spacing = float(self.get_parameter("sweep_spacing").value)
        self._road_path = self.get_parameter("road_path").value
        self._task_area_json = self.get_parameter("task_area_json").value
        self._rtk_min_quality = int(self.get_parameter("rtk_min_quality").value)
        self._rtk_pause_quality = int(self.get_parameter("rtk_pause_quality").value)
        self._rtk_status_timeout_s = float(self.get_parameter("rtk_status_timeout_s").value)

        # ---- state ----
        self._active_task = None
        self._planning = False
        self._latest_odom = None
        self._task_area_msg = None
        self._task_area_json_cache = None
        self._rtk_status = {"quality": None, "satellites": None, "hdop": None, "stamp": None}

        # ---- waypoint executor (lazy init — Humble walks Node attrs) ----
        self._executor_cfg = {
            "intent_topic": self.get_parameter("intent_topic").value,
            "odom_topic": self.get_parameter("odom_topic").value,
        }
        self._executor = None

        # ---- pub/sub ----
        self._trigger_sub = self.create_subscription(
            String, TOPIC_TRIGGER_PLANNING, self._cb_trigger, 10
        )
        self._status_pub = self.create_publisher(String, TOPIC_PLANNER_STATUS, 10)
        if TaskArea is not None:
            self._task_area_sub = self.create_subscription(
                TaskArea,
                self.get_parameter("task_area_topic").value,
                self._cb_task_area,
                10,
            )
        self._rtk_status_sub = self.create_subscription(
            String,
            self.get_parameter("rtk_status_topic").value,
            self._cb_rtk_status,
            10,
        )
        self._odom_sub = self.create_subscription(
            Odometry,
            self.get_parameter("odom_topic").value,
            self._cb_odom,
            10,
        )

        self.get_logger().info(
            f"path_planner ready: zone={self._zone} sweep={self._sweep_spacing}m "
            f"road={self._road_path}"
        )

    def _set_status(self, status: str) -> None:
        msg = String()
        msg.data = status
        self._status_pub.publish(msg)

    # ---- trigger ----

    def _cb_trigger(self, msg: String) -> None:
        if self._planning:
            self.get_logger().warn("path_planner: already busy, ignoring trigger")
            return
        if msg.data == "GO":
            self._active_task = "SQUARE"
            self.get_logger().info("received square sweep command (AUTO_SWEEP)")
            self._start_planning()
        elif msg.data == "GO_ROAD":
            self._active_task = "ROAD"
            self.get_logger().info("received road sweep command (ROAD_SWEEP)")
            self._start_planning()
        else:
            self.get_logger().warn(f"path_planner: unknown trigger '{msg.data}'")

    def _start_planning(self) -> None:
        self._planning = True
        self._set_status("planning")
        thread = threading.Thread(target=self._plan_and_execute, daemon=True)
        thread.start()

    # ---- planning ----

    def _plan_and_execute(self) -> None:
        try:
            if self._active_task == "SQUARE":
                waypoints = self._plan_square()
            else:
                waypoints = self._plan_road()
            self._active_task = None

            if not waypoints:
                self.get_logger().error("path_planner: no valid waypoints")
                self._set_status("idle")
                self._planning = False
                return

            self.get_logger().info(
                f"generated {len(waypoints)} waypoints: "
                f"{waypoints[:5]}{'...' if len(waypoints) > 5 else ''}"
            )

            # Lazy-init executor (Humble walks Node attrs; only safe after super().__init__)
            if self._executor is None:
                self._executor = WaypointExecutor(
                    self,
                    intent_topic=self._executor_cfg["intent_topic"],
                    odom_topic=self._executor_cfg["odom_topic"],
                    pause_check=self._rtk_pause_check,
                )

            self._set_status("executing")
            self._executor.reset()
            ok = self._executor.execute(waypoints)
            self.get_logger().info(f"execution finished: {'ok' if ok else 'aborted'}")
        except Exception as exc:
            self.get_logger().error(f"path_planner: {exc}")
        finally:
            self._set_status("idle")
            self._planning = False

    def _cb_odom(self, msg: Odometry) -> None:
        self._latest_odom = msg

    def _cb_task_area(self, msg) -> None:
        self._task_area_msg = msg
        self._task_area_json_cache = None
        self.get_logger().info(
            f"path_planner: received TaskArea {getattr(msg, 'area_id', '')}"
        )

    def _cb_rtk_status(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        self._rtk_status = {
            "quality": payload.get("quality"),
            "satellites": payload.get("satellites"),
            "hdop": payload.get("hdop"),
            "stamp": self.get_clock().now().nanoseconds * 1e-9,
        }

    def _load_task_area_json(self):
        if self._task_area_json_cache is not None:
            return self._task_area_json_cache
        if not self._task_area_json or not os.path.exists(self._task_area_json):
            self._task_area_json_cache = []
            return self._task_area_json_cache
        try:
            with open(self._task_area_json, "r", encoding="utf-8") as stream:
                payload = json.load(stream)
        except Exception as exc:
            self.get_logger().warn(f"path_planner: failed to read area json: {exc}")
            self._task_area_json_cache = []
            return self._task_area_json_cache

        polygons = []
        boundary = payload.get("boundary", {}).get("local_xy", [])
        if boundary:
            polygons.append({
                "area_id": payload.get("map_id", "boundary"),
                "polygon": [(float(x), float(y)) for x, y in boundary],
                "cleaning_passes": int(payload.get("boundary", {}).get("cleaning_passes", 1)),
                "overlap_ratio": float(payload.get("boundary", {}).get("overlap_ratio", 0.1)),
            })
        sub_areas = payload.get("sub_areas", [])
        if sub_areas:
            polygons = []
            for idx, item in enumerate(sub_areas):
                poly = item.get("local_xy", [])
                if len(poly) < 3:
                    continue
                polygons.append({
                    "area_id": item.get("area_id", f"sub_{idx}"),
                    "polygon": [(float(x), float(y)) for x, y in poly],
                    "cleaning_passes": int(item.get("cleaning_passes", 1)),
                    "overlap_ratio": float(item.get("overlap_ratio", 0.1)),
                })
        self._task_area_json_cache = polygons
        return polygons

    def _task_area_polygons(self):
        if self._task_area_msg is not None:
            pts = [(float(p.x), float(p.y)) for p in self._task_area_msg.boundary.points]
            if len(pts) >= 3:
                return [{
                    "area_id": getattr(self._task_area_msg, "area_id", "task_area"),
                    "polygon": pts,
                    "cleaning_passes": int(getattr(self._task_area_msg, "cleaning_passes", 1) or 1),
                    "overlap_ratio": float(getattr(self._task_area_msg, "overlap_ratio", 0.1) or 0.1),
                }]
        json_areas = self._load_task_area_json()
        if json_areas:
            return json_areas
        return [{
            "area_id": "zone",
            "polygon": self._zone,
            "cleaning_passes": 1,
            "overlap_ratio": 0.1,
        }]

    def _rtk_pause_check(self):
        quality = self._rtk_status.get("quality")
        stamp = self._rtk_status.get("stamp")
        if quality is None or stamp is None:
            return True, "RTK status unavailable"
        age = (self.get_clock().now().nanoseconds * 1e-9) - float(stamp)
        if age > self._rtk_status_timeout_s:
            return True, "RTK status timeout"
        if int(quality) != self._rtk_min_quality:
            return True, f"RTK quality {quality} is not fixed"
        return False, ""

    def _robot_pos(self):
        """Best-effort robot (x,y) from latest odom."""
        if self._latest_odom is None:
            return 0.0, 0.0
        pos = self._latest_odom.pose.pose.position
        return pos.x, pos.y

    def _plan_square(self):
        robot_x, robot_y = self._robot_pos()
        polygons = self._task_area_polygons()
        all_waypoints = []
        cursor = (robot_x, robot_y)

        for area in polygons:
            polygon = area["polygon"]
            if len(polygon) < 3:
                continue
            passes = max(1, int(area.get("cleaning_passes", 1)))
            for _ in range(passes):
                from_top = smart_sweep_direction(polygon, cursor[1])
                raw = generate_zigzag_path(
                    polygon,
                    cursor[0],
                    sweep_spacing=self._sweep_spacing,
                    start_from_top=from_top,
                )
                if not raw:
                    continue
                if len(raw) >= 2:
                    start_dist = math.hypot(cursor[0] - raw[0][0], cursor[1] - raw[0][1])
                    end_dist = math.hypot(cursor[0] - raw[-1][0], cursor[1] - raw[-1][1])
                    if end_dist < start_dist:
                        raw.reverse()
                all_waypoints.extend(raw)
                cursor = raw[-1]
            self.get_logger().info(
                f"{area['area_id']}: {len(all_waypoints)} cumulative waypoints (passes={passes})"
            )

        self.get_logger().info(f"zigzag generated {len(all_waypoints)} raw waypoints")
        return all_waypoints

    def _plan_road(self):
        if not os.path.exists(self._road_path):
            self.get_logger().error(f"road path file not found: {self._road_path}")
            return []
        with open(self._road_path, "r", encoding="utf-8") as stream:
            raw = json.load(stream)
        if len(raw) < 2:
            return []

        robot_x, robot_y = self._robot_pos()
        d0 = math.hypot(robot_x - raw[0][0], robot_y - raw[0][1])
        d1 = math.hypot(robot_x - raw[-1][0], robot_y - raw[-1][1])
        if d1 < d0:
            self.get_logger().info("closer to end point, reversing road path")
            raw.reverse()
        else:
            self.get_logger().info("closer to start point, following road path forward")
        return raw


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PathPlannerNode()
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
