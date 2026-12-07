# Navigation Stack Backup

- Source: `D:/AIview/cleaning_robot_ws/src/navigation_stack`
- Backup time: `2026-09-21`
- Scope: ROS-free navigation source, configuration, reports and tests
- Excluded: Python bytecode and `__pycache__` directories
- Current execution backend: `TrajectoryTrackerBackend`
- External chassis speed-controller adapter: reserved only, not selected by default

This directory is a standalone backup of the navigation module. It does not
send CAN frames, publish `/cmd_vel`, or bypass `safety_supervisor`.
