#!/usr/bin/env python3
"""
Launch file for the deployed RTK + Area Mapper + Path Planner stack.

Usage:
    ros2 launch cleaning_robot_bringup rtk_stack.launch.py simulate:=true
    ros2 launch cleaning_robot_bringup rtk_stack.launch.py \
        ntrip_params_file:=/root/cleaning_robot_ws/config/ntrip_secure.yaml
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("cleaning_robot_bringup")
    default_params = os.path.join(pkg_share, "config", "phase1_params.yaml")

    sim_arg = DeclareLaunchArgument(
        "simulate",
        default_value="false",
        description="Run rtk_driver in simulation mode (indoor testing)",
    )
    use_planner_arg = DeclareLaunchArgument(
        "use_planner",
        default_value="true",
        description="Launch path_planner_node alongside rtk_driver and area_mapper",
    )
    ntrip_params_arg = DeclareLaunchArgument(
        "ntrip_params_file",
        default_value=default_params,
        description="Optional root-only NTRIP parameter YAML overriding rtk_driver params",
    )

    sim_val = LaunchConfiguration("simulate")
    use_planner_val = LaunchConfiguration("use_planner")
    ntrip_params_val = LaunchConfiguration("ntrip_params_file")

    rtk_sim_node = Node(
        package="rtk_driver",
        executable="rtk_node",
        name="rtk_driver",
        output="screen",
        condition=IfCondition(sim_val),
        parameters=[default_params, {"simulate": True, "ntrip_enable": False}],
    )

    rtk_real_node = Node(
        package="rtk_driver",
        executable="rtk_node",
        name="rtk_driver",
        output="screen",
        condition=UnlessCondition(sim_val),
        parameters=[default_params, ntrip_params_val, {"simulate": False}],
    )

    area_mapper_node = Node(
        package="area_mapper",
        executable="area_mapper_node",
        name="area_mapper",
        output="screen",
        parameters=[default_params],
    )

    path_planner_node = Node(
        package="path_planner",
        executable="path_planner_node",
        name="path_planner",
        output="screen",
        condition=IfCondition(use_planner_val),
        parameters=[default_params],
    )

    return LaunchDescription([
        sim_arg,
        use_planner_arg,
        ntrip_params_arg,
        rtk_sim_node,
        rtk_real_node,
        area_mapper_node,
        path_planner_node,
    ])
