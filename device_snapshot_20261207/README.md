# Device snapshot 2026-12-07

本目录是从设备 root@192.168.137.10 提取的脱敏快照，用于 GitHub 版本留档。

## 本次更新

- v4 底盘源码、config 与脚本（配置哈希未变）
- ros2_bridge 测试/诊断/教学脚本（含 edu）
- nav_ws ROS 2 导航工作区源码与配置
- cleaning_robot_ws 的 area_mapper、RTK 驱动、path_planner、bringup 等源码
- MANIFEST.txt：关键文件 SHA256

## 明确排除

- 实验记录（odometry.csv 等）
- 构建中间产物（build/install/log）
- 设备二进制
- netplan、WiFi PSK、systemd 运行配置等敏感系统文件
- cleaning_robot_ws/config/ntrip_secure.yaml（RTK/NTRIP 凭据）
- cleaning_robot_ws/maps 地图与轨迹数据

## 完整备份

E:\小车备份（持续更新）\20261207_1915_device_snapshot

完整备份仅供本地保存，包含 systemd/netplan、RTK 配置和地图数据，不要上传公开仓库。
