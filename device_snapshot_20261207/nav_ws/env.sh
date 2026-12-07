# ROS 2 导航工作区环境（aarch64 设备）
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
NAV_WS=/root/nav_ws
export AMENT_PREFIX_PATH=/root/nav_ws/install/navigation_interfaces:/root/nav_ws/install/navigation_ros2:/root/nav_ws/install/safety_supervisor:/root/nav_ws/install/chassis_adapter:$AMENT_PREFIX_PATH
export LD_LIBRARY_PATH=/root/nav_ws/install/navigation_interfaces/lib:$LD_LIBRARY_PATH
export PYTHONPATH=/root/nav_ws/install/navigation_interfaces/local/lib/python3.10/dist-packages:/root/nav_ws/install/navigation_interfaces/lib/python3.10/site-packages:/root/nav_ws/install/navigation_ros2/lib/python3.10/site-packages:/root/nav_ws/install/safety_supervisor/lib/python3.10/site-packages:/root/nav_ws/install/chassis_adapter/lib/python3.10/site-packages:$PYTHONPATH
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export DEMO_MISSION_MANAGER_SRC=/root/nav_ws/src/demo_mission_manager
