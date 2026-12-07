#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""P6 测试用：4 路模拟毫米波雷达，发布固定目标。"""
import math
import rclpy
from rclpy.node import Node
from navigation_interfaces.msg import RadarTarget, RadarTargetArray

RADARS = ['fl', 'rl', 'fr', 'rr']


class FakeRadars(Node):
    def __init__(self):
        super().__init__('fake_radars')
        self.pubs = {}
        for i, name in enumerate(RADARS):
            self.pubs[name] = self.create_publisher(RadarTargetArray,
                                                    '/sensor/radar_%s/targets' % name, 10)
        self.create_timer(0.1, self.publish)
        self.get_logger().info('fake_radars ready')

    def publish(self):
        now = self.get_clock().now().to_msg()
        for i, name in enumerate(RADARS):
            msg = RadarTargetArray()
            msg.header.stamp = now
            msg.header.frame_id = 'radar_' + name
            msg.sensor_id = i + 1
            msg.field_of_view_rad = 2.09
            t = RadarTarget()
            t.target_id = 1
            t.range_m = 1.5
            t.azimuth_rad = 0.0
            t.elevation_rad = 0.0
            t.radial_velocity_mps = 0.0
            t.rcs_dbsm = 10.0
            msg.targets = [t]
            self.pubs[name].publish(msg)


def main():
    rclpy.init()
    node = FakeRadars()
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
