cmake_minimum_required(VERSION 3.8)
project(navigation_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# 核心导航/安全/底盘契约 + 传感器预留契约（雷达/感知健康）
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MotionRequest.msg"
  "msg/SafeMotionCommand.msg"
  "msg/ChassisState.msg"
  "msg/NavigationStatus.msg"
  "msg/RadarTarget.msg"
  "msg/RadarTargetArray.msg"
  "msg/PerceptionHealth.msg"
  DEPENDENCIES std_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
