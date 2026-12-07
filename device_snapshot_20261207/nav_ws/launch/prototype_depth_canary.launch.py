import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("navigation_ros2")
    config = os.path.join(share, "config", "prototype_depth_canary.yaml")
    default_metadata = os.path.join(
        share, "config", "stereonet_metadata_provisional_20261113.json")
    return LaunchDescription([
        DeclareLaunchArgument("metadata_file", default_value=default_metadata),
        DeclareLaunchArgument(
            "depth_file", default_value="/dev/shm/bestmow_stereonet_depth.bin"),
        DeclareLaunchArgument("allow_provisional", default_value="false"),
        Node(
            package="navigation_ros2", executable="stereonet_live_depth_bridge",
            parameters=[config, {
                "metadata_file": LaunchConfiguration("metadata_file"),
                "depth_file": LaunchConfiguration("depth_file"),
                "allow_provisional": LaunchConfiguration("allow_provisional"),
            }], output="screen"),
        Node(
            package="navigation_ros2", executable="navigation_node",
            parameters=[config], output="screen"),
        Node(
            package="safety_supervisor", executable="safety_supervisor_node",
            parameters=[config], output="screen"),
    ])
