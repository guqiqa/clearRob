"""Publishes a bounded synthetic map and goal for offline simulation."""

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node


class ScenarioInput(Node):
    def __init__(self):
        super().__init__("navigation_scenario_input")
        self.map_pub = self.create_publisher(OccupancyGrid, "/navigation/occupancy_grid", 1)
        self.goal_pub = self.create_publisher(PoseStamped, "/navigation/goal", 1)
        self.sent = False
        self.cycles = 0
        self.timer = self.create_timer(1.0, self.publish_scenario)

    def publish_scenario(self):
        stamp = self.get_clock().now().to_msg()
        grid = OccupancyGrid()
        grid.header.stamp, grid.header.frame_id = stamp, "odom"
        grid.info.resolution = 0.25
        grid.info.width, grid.info.height = 80, 80
        grid.info.origin.position.x = grid.info.origin.position.y = -10.0
        grid.info.origin.orientation.w = 1.0
        grid.data = [0] * (grid.info.width * grid.info.height)
        self.map_pub.publish(grid)
        self.cycles += 1
        if not self.sent and self.cycles >= 2:
            goal = PoseStamped()
            goal.header.stamp, goal.header.frame_id = stamp, "odom"
            goal.pose.position.x = 2.0
            goal.pose.position.y = 0.0
            goal.pose.orientation.w = 1.0
            self.goal_pub.publish(goal)
            self.sent = True


def main(args=None):
    rclpy.init(args=args)
    node = ScenarioInput()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
