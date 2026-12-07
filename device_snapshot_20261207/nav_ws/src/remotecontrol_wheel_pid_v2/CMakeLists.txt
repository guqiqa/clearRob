cmake_minimum_required(VERSION 3.8)
project(remotecontrol_wheel_pid_v2 LANGUAGES CXX)

# Reference archive only: deliberately does not build the device controller.
find_package(ament_cmake REQUIRED)
install(FILES
  main.cpp odometry.cpp odometry.h ros2_interface.cpp ros2_interface.h
  README.md SPEED_PROFILES.md
  DESTINATION share/${PROJECT_NAME}/source)
install(DIRECTORY config services runtime
  DESTINATION share/${PROJECT_NAME}/reference
  OPTIONAL)
ament_package()
