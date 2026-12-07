from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    config = os.path.join(get_package_share_directory("navigation_ros2"), "config", "navigation.yaml")
    with_scenario = LaunchConfiguration("with_scenario")
    return LaunchDescription([
        # 安全约定：真实硬件链路默认不启动 navigation_scenario。
        # 只有显式 with_scenario:=true（轮子离地的台架闭环）才会发布模拟栅格与目标；
        # 落地运行必须保持 false，目标由明确的任务节点人工下发。
        DeclareLaunchArgument(
            "with_scenario",
            default_value="false",
            description="台架调试：启动 navigation_scenario 合成栅格/目标；落地测试必须为 false",
        ),
        # 真实底盘接口由 Python 速度节点提供（wheel_speed_node.py），
        # 这里不启动 chassis_adapter 仿真节点。
        Node(package="navigation_ros2", executable="navigation_node", parameters=[config], output="screen"),
        Node(package="safety_supervisor", executable="safety_supervisor_node", parameters=[config], output="screen"),
        Node(
            package="chassis_adapter",
            executable="navigation_scenario",
            output="screen",
            condition=IfCondition(with_scenario),
        ),
    ])
