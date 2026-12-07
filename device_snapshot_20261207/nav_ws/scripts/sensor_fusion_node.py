#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
感知融合骨架（P6 传感器接口预留）

4 路毫米波雷达（navigation_interfaces/RadarTargetArray）→ 栅格地图
  * 发布 /navigation/occupancy_grid（odom 帧，未知=障碍策略与导航契约一致）
  * 发布 /perception/health（传感器/融合健康）
  * 参数 enabled 默认 false：不启用时不发布，避免与 scenario 冲突
安装位姿默认值可直接被 config/sensors.yaml 覆盖。
"""
import math
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid, Odometry
from navigation_interfaces.msg import RadarTargetArray, PerceptionHealth

RADARS = ['FL', 'RL', 'FR', 'RR']
# 默认安装位姿（base_link 系）：x, y, yaw（弧度），仅占位，实车需标定
DEFAULT_POSES = {
    'FL': (0.30, 0.22, 0.79),
    'RL': (-0.30, 0.22, 2.36),
    'FR': (0.30, -0.22, -0.79),
    'RR': (-0.30, -0.22, -2.36),
}


class SensorFusion(Node):
    def __init__(self):
        super().__init__('sensor_fusion')
        self.enabled = bool(self.declare_parameter('enabled', False).value)
        self.resolution = float(self.declare_parameter('resolution', 0.25).value)
        self.width = int(self.declare_parameter('width', 80).value)
        self.height = int(self.declare_parameter('height', 80).value)
        self.origin_x = float(self.declare_parameter('origin_x', -10.0).value)
        self.origin_y = float(self.declare_parameter('origin_y', -10.0).value)
        self.max_range = float(self.declare_parameter('max_range_m', 8.0).value)
        self.robot_pose = (0.0, 0.0, 0.0)

        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.targets = {}
        for idx, name in enumerate(RADARS):
            topic = '/sensor/radar_%s/targets' % name.lower()
            self.targets[name] = None
            self.create_subscription(RadarTargetArray, topic,
                                     lambda msg, n=name: self.on_radar(n, msg), 10)
        self.grid_pub = self.create_publisher(OccupancyGrid, '/navigation/occupancy_grid', 10)
        self.health_pub = self.create_publisher(PerceptionHealth, '/perception/health', 10)
        self.create_timer(0.2, self.publish)
        self.get_logger().info('sensor_fusion ready enabled=%s' % self.enabled)

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.robot_pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def on_radar(self, name, msg):
        self.targets[name] = msg

    def publish(self):
        if not self.enabled:
            return
        now = self.get_clock().now().to_msg()
        grid = OccupancyGrid()
        grid.header.stamp = now
        grid.header.frame_id = 'odom'
        grid.info.resolution = self.resolution
        grid.info.width = self.width
        grid.info.height = self.height
        grid.info.origin.position.x = self.origin_x
        grid.info.origin.position.y = self.origin_y
        grid.info.origin.orientation.w = 1.0
        data = [-1] * (self.width * self.height)
        active = []
        rx, ry, ryaw = self.robot_pose
        for name in RADARS:
            msg = self.targets[name]
            if msg is None:
                continue
            active.append(name)
            px, py, pyaw = DEFAULT_POSES[name]
            for t in msg.targets:
                r = min(float(t.range_m), self.max_range)
                a = float(t.azimuth_rad)
                bx = px + r * math.cos(a)
                by = py + r * math.sin(a)
                ox = rx + bx * math.cos(ryaw) - by * math.sin(ryaw)
                oy = ry + bx * math.sin(ryaw) + by * math.cos(ryaw)
                col = int((ox - self.origin_x) / self.resolution)
                row = int((oy - self.origin_y) / self.resolution)
                if 0 <= col < self.width and 0 <= row < self.height:
                    data[row * self.width + col] = 100
        grid.data = data
        self.grid_pub.publish(grid)
        health = PerceptionHealth()
        health.header.stamp = now
        health.active_sensors = ['radar_' + n for n in active]
        health.fusion_ok = len(active) == len(RADARS)
        health.grid_age_s = 0.2
        health.detail = 'radars=%d/%d' % (len(active), len(RADARS))
        self.health_pub.publish(health)


def main():
    rclpy.init()
    node = SensorFusion()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
