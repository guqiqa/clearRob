# 导航接口矩阵（与 config/interface_register.yaml 同步）

> 唯一契约来源：`config/interface_register.yaml`。本文件只做可读说明，
> 任何接口变更必须先改注册表，再同步本文件并运行
> `python3 scripts/check_ros_interfaces.py --mode <sim|dry_run|bench|hardware>`。

## 1. 通用约定

| 项 | 约定 |
|---|---|
| 命名空间 | `/navigation/*` 任务边界，`/safety/*` 安全边界，`/chassis/*` 底盘边界，`/control/*` 外部操作入口，`/sensor/*`、`/perception/*` 感知边界 |
| 单位 | SI：m、m/s、rad、rad/s；轮速仅用 RPM 出现在 ChassisState.wheel_rpm |
| 坐标系 | `odom` → `base_link`（REP-105）；yaw 逆时针为正；雷达/相机为 base_link 子帧 |
| 方向盘符号 | 物理前进 = 逻辑负转速（底盘/电机协议约定，过渡节点已处理） |
| QoS | 命令类 RELIABLE depth 1~10；状态类 RELIABLE depth 10；传感器目标 BEST_EFFORT depth 10；TF RELIABLE depth 100 |
| 频率 | 里程计/底盘状态/运动请求/安全指令 20 Hz；栅格 5–10 Hz；雷达 10–20 Hz；感知健康 1 Hz |
| 时效 | MotionRequest TTL 0.20 s；SafeMotionCommand TTL 0.10 s；/cmd_vel 300 ms 无指令停车；栅格 2 s（设备上调为 4 s）、odom 0.5 s（设备上调为 1.5 s） |

## 2. 核心话题

| 话题 | 类型 | 唯一拥有者 | 消费者 | 频率/TTL | QoS | 说明 |
|---|---|---|---|---|---|---|
| /cmd_vel | geometry_msgs/Twist | hardware_adapter（过渡链路） | Python 速度节点 / 当前 C++ ROS 速度模式 | 20 Hz | RELIABLE d1 | 过渡控制入口；目前公共话题仍可被其他节点发布，不能视为已封闭的安全出口 |
| /odom | nav_msgs/Odometry | 底盘（chassis_adapter 仿真 / wheel_speed_node 过渡 / C++ 驱动正式） | 导航、安全、rviz | 20 Hz | RELIABLE | frame_id=odom，child=base_link |
| /tf | tf2_msgs/TFMessage | 底盘/robot_state_publisher（预留） | 全体 | 20 Hz | RELIABLE d100 | 当前过渡节点未发布，状态=reserved |
| /chassis/state | navigation_interfaces/ChassisState | 仿真适配器 / Python 过渡节点；C++ 原生发布待验收 | 安全、导航 | 20 Hz | RELIABLE d10 | 模式/急停/CAN/反馈/四轮 RPM；不能将过渡链路观测等同为 C++ 驱动已实现 |
| /chassis/cmd_vel_dry_run | geometry_msgs/Twist | safety_supervisor | 审计 | 20 Hz | RELIABLE d10 | 干跑审计拷贝，不接硬件 |
| /navigation/occupancy_grid | nav_msgs/OccupancyGrid | navigation_scenario（台架）/ sensor_fusion（正式） | 导航 | 5–10 Hz | RELIABLE d1 | odom 帧、轴对齐、未知即障碍 |
| /navigation/goal | geometry_msgs/PoseStamped | 任务端 / navigation_scenario | 导航 | 事件 | RELIABLE d1 | frame_id=odom |
| /navigation/motion_request | navigation_interfaces/MotionRequest | navigation_node | safety_supervisor | 20 Hz，TTL 0.20 s | RELIABLE d10 | 单调 sequence |
| /navigation/status | navigation_interfaces/NavigationStatus | navigation_node | 监控 | 20 Hz | RELIABLE d10 | 状态机/进度/停止原因 |
| /safety/safe_motion_command | navigation_interfaces/SafeMotionCommand | safety_supervisor | hardware_adapter、审计 | 20 Hz，TTL 0.10 s | RELIABLE d10 | 唯一安全出口 |
| /safety/status | std_msgs/String | safety_supervisor | 监控 | 20 Hz | RELIABLE d10 | 最近决策摘要 |
| /safety/emergency_stop | std_msgs/Bool | 操作端 | safety_supervisor | 事件 | RELIABLE d1 | 最高优先级 |

## 2.1 固定演示任务接口（demo_mission_manager）

| 接口 | 类型 | 说明 |
|---|---|---|
| /navigation/goal_reverse | geometry_msgs/PoseStamped | 直线后退目标：位置须在车体后方 ±30°，用直线后退轨迹执行（不经网格规划） |
| /navigation/goal_straight | geometry_msgs/PoseStamped | 无网格直线目标（短直边用）：导航节点直接生成直线轨迹，到点停车 |
| /navigation/goal_arc | geometry_msgs/PoseStamped | 恒定曲率圆弧目标：目标位姿=弧线终点+终点航向，导航节点按弧长生成轨迹（前馈角速度） |
| /demo_mission/status | std_msgs/String | 任务状态：state/task/segment/reason/elapsed |
| /demo_mission/start（服务） | std_srvs/Trigger | 启动一次任务；无有效 /odom 或 /chassis/state 时拒绝并返回原因 |
| /demo_mission/stop（服务） | std_srvs/Trigger | 立即中止任务并关闭自主模式（安全层零速） |

任务状态取值：IDLE / RUNNING / COMPLETED / STOPPED / ESTOP / CHASSIS_FAULT /
LOCALIZATION_FAULT / TIMEOUT / ABORTED。

## 3. 服务

| 服务 | 类型 | 服务端 | 调用方 | 说明 |
|---|---|---|---|---|
| /control/set_autonomous_mode | std_srvs/SetBool | safety_supervisor | 操作/任务端 | 导航安全层使能，默认 false |
| /chassis/set_autonomous_mode | std_srvs/SetBool | C++ 底盘驱动（待实现/验收） | hardware_adapter/运维 | 当前需核对设备旧服务 `/set_autonomous_mode`；正式名与兼容策略尚未冻结 |

## 4. TF 树

```
odom
└── base_link
    ├── radar_fl     (预留, x=0.30, y=0.22, z=0.18, yaw=0.79)
    ├── radar_rl     (预留, x=-0.30, y=0.22, z=0.18, yaw=2.36)
    ├── radar_fr     (预留, x=0.30, y=-0.22, z=0.18, yaw=-0.79)
    ├── radar_rr     (预留, x=-0.30, y=-0.22, z=0.18, yaw=-2.36)
    ├── camera_left  (预留, x=0.35, y=0.06, z=0.30)
    └── camera_right (预留, x=0.35, y=-0.06, z=0.30)
```

安装位姿占位在 `config/sensors.yaml`；静态 TF 由
`launch/sensors_tf.launch.py` 启动（默认关闭，接入真机时启用并按实测标定）。

## 5. 传感器预留接口（P6）

| 话题 | 类型 | 生产者 | 消费者 | 频率 | QoS |
|---|---|---|---|---|---|
| /sensor/radar_fl/targets | RadarTargetArray | radar_fl_driver | sensor_fusion | 10–20 Hz | BEST_EFFORT d10 |
| /sensor/radar_fr/targets | RadarTargetArray | radar_fr_driver | sensor_fusion | 10–20 Hz | BEST_EFFORT d10 |
| /sensor/radar_rl/targets | RadarTargetArray | radar_rl_driver | sensor_fusion | 10–20 Hz | BEST_EFFORT d10 |
| /sensor/radar_rr/targets | RadarTargetArray | radar_rr_driver | sensor_fusion | 10–20 Hz | BEST_EFFORT d10 |
| /perception/health | PerceptionHealth | sensor_fusion | 监控/安全（可选） | 1 Hz | RELIABLE d10 |
| /perception/obstacle_stop | std_msgs/Bool | sensor_fusion | safety_supervisor（预留） | 事件 | RELIABLE d1 |
| /camera/left/image_raw、/camera/right/image_raw、/camera/stereo/depth | sensor_msgs/Image | 相机驱动/双目感知 | sensor_fusion | 15–30 Hz | BEST_EFFORT d5 |

新增传感器接入只需三步：驱动节点按上表发布话题并广播对应 TF →
`config/sensors.yaml` 打开并填位姿 → sensor_fusion 增加订阅并更新栅格/健康。
导航节点、安全节点接口不变。

## 6. 台架过渡链路（bench 模式）

```
navigation_scenario(栅格+目标) ──► navigation_node ──► safety_supervisor
                                                 │
                                                 ▼
                                        /safety/safe_motion_command
                                                 │
                                        hardware_adapter.py ──► /cmd_vel
                                                 │
                                   wheel_speed_node.py（rclpy + can0 直控）
                                                 │
                          /odom + /chassis/state（反馈给导航/安全）
```

说明：设备 `libc6-dev` 的 CRT 启动对象修复后，C++ 底盘程序已能启动、发布 `/odom`
并进入 ROS 速度模式；此前的启动期 dispatch 异常已解决。正式接口仍未闭合：C++ 原生
`/chassis/state`、`/chassis/set_autonomous_mode` 和 `SafeMotionCommand` 消费尚待实现/验收；
当前 Python 过渡链路不能直接等同于正式安全链，且公共 `/cmd_vel` 仍可能被绕过。
