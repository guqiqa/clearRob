# 固定演示任务（M1/M2/M3）使用说明（2026-10-22）

目标：最小闭环“任务下发 -> 自动运动 -> 底盘反馈 -> 任务完成 -> 自动停车”。
暂不做主动避障、清扫、复杂路径规划。

## 1. 组件

| 组件 | 说明 |
|---|---|
| demo_mission_manager | 固定任务执行器：FORWARD / BACKWARD / RECTANGLE_LOOP / STOP |
| navigation_ros2（新增） | 订阅 /navigation/goal_reverse，用直线后退轨迹执行倒车 |
| navigation_stack.straight_motion | 纯 Python 直线前/后轨迹生成（无 ROS 依赖，可离线测试） |
| config/ground_demo.yaml | 地面演示参数：0.10 m/s、0.20 rad/s、容差 0.10 m / 0.15 rad |
| operation_profiles.yaml: GROUND_DEMO | 低速 profile（min_turn_radius 0.35 m，max_speed 0.10 m/s） |

## 2. 启动（安全默认）

```bash
# 1) 启动安全链路（本机补丁默认不启动 wheel_speed_node / CAN；设备部署前先核对版本）
bash /root/ros2_bridge/start_nav_hardware_dry_run.sh
# 2) 启动任务执行器（IDLE，不下发目标）
ros2 run demo_mission_manager demo_mission_manager \
  --ros-args --params-file /root/nav_ws/config/ground_demo.yaml -p task:=FORWARD
```

任务执行器启动后保持 IDLE；只有调用 start 服务才会下发目标。

## 3. 台架低速闭环（轮子离地）

```bash
# 人工确认轮子离地后，才允许打开底盘速度出口
bash /root/ros2_bridge/start_nav_hardware_dry_run.sh --allow-cmd-vel
# 人工开启自主模式一次
ros2 service call /control/set_autonomous_mode std_srvs/srv/SetBool "{data: true}"
# 一次任务命令启动
ros2 service call /demo_mission/start std_srvs/srv/Trigger
# 观察状态（segment 递增，最后 state=COMPLETED）
ros2 topic echo /demo_mission/status
# 中止
ros2 service call /demo_mission/stop std_srvs/srv/Trigger
```

start 服务不会自动开启自主模式（auto_enable_autonomous_mode=false）。
若忘记开启，任务会在 1 s 内以 ABORTED: autonomous_mode_disabled 结束。

## 4. 任务与参数

| 参数 | 含义 |
|---|---|
| task | FORWARD / BACKWARD / RECTANGLE_LOOP / STOP |
| distance_m | 前进/后退距离（默认 1.0 m） |
| side_m / corner_radius_m / waypoint_step_m | 矩形外廓 2 m、圆角 0.8 m、航点步长 0.4 m |
| goal_timeout_s / mission_timeout_s | 单段超时 90 s / 任务超时 900 s |
| auto_enable_autonomous_mode | 默认 false（人工确认后开启） |
| disable_after_finish | 任务结束/中止后自动关闭自主模式（默认 true） |

矩形路线 = 直线 + 有线速度的圆弧转弯，不允许 linear_x=0 且 angular_z!=0 的原位旋转；
矩形为闭环路线，side_m 是外廓尺寸。

## 5. 状态与故障

/demo_mission/status 格式：
state=<STATE>;task=<TASK>;segment=<i>/<n>;reason=<...>;elapsed=<s>

状态：IDLE / RUNNING / COMPLETED / STOPPED / ESTOP / CHASSIS_FAULT /
LOCALIZATION_FAULT / TIMEOUT / ABORTED。

| 状态 | 触发 |
|---|---|
| ESTOP | /safety/emergency_stop 为 true |
| CHASSIS_FAULT | /chassis/state.feedback_valid 丢失 > 1.5 s |
| LOCALIZATION_FAULT | /odom 丢失 > 1.5 s |
| TIMEOUT | 单段或整任务超时 |
| ABORTED | 导航层 ABORT、自主模式被禁用、其他异常 |

最终完成、导航中止、故障、超时或显式 STOP 时默认请求关闭自主模式（安全层零速），并保留原因便于追溯。若启用 `auto_enable_autonomous_mode`，任务目标只会在模式服务返回成功后发送；等待期间不发送运动目标。

## 6. 离线验证

```bash
cd src/demo_mission_manager && python3 -m unittest discover -s tests        # 14 项（本机）
cd src/navigation_ros2/navigation_stack && python3 -m unittest discover -s tests  # 45 项
```

## 7. 验收对照（M1-M3）

- M1：task=FORWARD，distance_m=1.0，容差 0.10 m，速度 0.10 m/s。
- M2：task=BACKWARD，走 /navigation/goal_reverse（负线速度），需连续 5 次。
- M3：task=RECTANGLE_LOOP，圆角矩形；圆角/步长按台架结果调整。
- 急停/故障/超时：执行器映射到 ESTOP / CHASSIS_FAULT / LOCALIZATION_FAULT / TIMEOUT 并自动停车。
- 地面速度上限由 safety_supervisor（0.10 m/s、0.20 rad/s）双重钳制。

## 8. 台架实测结果（2026-10-22，轮子离地）

| 任务 | 参数 | 结果 |
|---|---|---|
| FORWARD | 0.5 m @0.10 m/s | COMPLETED；里程计 +0.5033 m；稳态 0.0999 m/s |
| BACKWARD | 0.5 m @0.10 m/s | COMPLETED；里程计 -0.5014 m；方向正确 |
| RECTANGLE_LOOP | 2.0 m、r=0.6、step=0.4 | COMPLETED 67 s；闭合误差 5.2 cm；最大偏离 6.3 cm；终航向误差 4.2° |

实现调整（相对 §4）：矩形直边与圆角不再走栅格规划，而是由导航节点直接生成轨迹：
- `/navigation/goal_straight`：无网格直线（到点即停）；
- `/navigation/goal_arc`：恒定曲率圆弧（目标位姿=弧线终点+终点航向，带前馈角速度）；
- 这样 90° 转角不会因“直线弦 + 大航向偏差”触发 cross-track 中止。

台架无真实感知时由 `flat_ground_grid.py` 发布全空白局部栅格（只发栅格、不发目标）。
起步瞬间 odom 有短时速度尖峰（驱动器 kick），稳态速度准确。
