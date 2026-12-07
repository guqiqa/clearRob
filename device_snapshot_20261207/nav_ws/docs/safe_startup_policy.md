# 安全启动与停机策略（冻结版，2026-10-22）

> 适用范围：Horizon X5 底盘 + ROS 2 导航台架链路。
> 目标：任何人在任何时刻启动现有脚本，都不会在无人工确认的情况下产生运动目标或速度指令。

## 1. 状态分级

| 级别 | 含义 | 允许的动作 | 当前状态 |
|---|---|---|---|
| dry-run | 只跑导航/安全层，不发速度 | 启动节点、看话题、跑接口检查 | ✅ 默认 |
| bench | 轮子离地的台架闭环 | 需要显式 `--allow-cmd-vel`；用户在场、轮子确认离地 | ✅ 允许 |
| ground | 轮子落地地面运行 | 需完成本文 §5 准入清单且用户明确解除暂停 | ⛔ 禁止 |

## 2. 安全启动规则（设备状态需按部署版本复核）

1. `launch/navigation_hardware_dry_run.launch.py` **默认不启动** `navigation_scenario`，
   因此不会自动发布模拟地图与目标。需要时显式 `with_scenario:=true`，且只允许在 bench 级别使用。
2. 本机检查到的 `scripts/start_nav_hardware_dry_run.sh` 仍会无条件启动
   `wheel_speed_node`，该节点会打开 CAN 并发送初始化/心跳帧。因此本机补丁已改为：默认
   不启动该节点，只有显式 `--allow-cmd-vel` 才启动。**补丁尚未部署到设备**；设备 dry-run
   是否启动过 wheel 节点，以用户报告/本机启动输出为准并需复核脚本哈希。
3. 启动后显式把 `/control/set_autonomous_mode` 置为 `false`，保持手动模式 + 零速；
   脚本**不再**自动使能自主模式。
4. 目标只能由明确的任务节点人工下发；禁止把 `ros2 topic pub ... /navigation/goal`
   放进自动启动脚本或落地流程。
5. bench 级别也必须显式加参数：
   ```bash
   bash /root/ros2_bridge/start_nav_hardware_dry_run.sh --allow-cmd-vel
   ```
   该参数会打印 WARNING；没有它时不启动 CAN 速度节点，也不允许硬件速度出口。

## 3. 安全出口校验（hardware_adapter）

转发到 `/cmd_vel` 前必须同时满足：

- `publish_cmd_vel=true`（默认 false）；
- `SafeMotionCommand.enable=true` 且 `stop_required=false`、`emergency_stop=false`；
- 序号单调递增（重复/回退序号拒收；安全层重启后 0.5 s 重建基线）；
- 消息年龄（单调时钟）≤ min(`command_timeout_s`, `msg.ttl_s`)；
- 不满足时发布零速；节点退出时发布零速。

看门狗一律使用 `time.monotonic()`，系统时间被 NTP 校准或手动调整不会让超时失效。

## 4. 安全停机

```bash
bash /root/ros2_bridge/stop_nav.sh
```

顺序：先调用 `/control/set_autonomous_mode=false`，让安全层周期输出零速并等待 0.5 s；
再停导航/安全/scenario、`hardware_adapter`、`wheel_speed_node`，最后检查残留进程。
本机补丁已移除直接向公共 `/cmd_vel` 发布零速的步骤；补丁尚未部署，执行前核对设备脚本。
**不要再依赖文档里的额外 `pkill` 步骤。**

## 5. 地面运行准入清单（未完成前禁止落地）

- [ ] 底盘驱动直接消费 `SafeMotionCommand`，复核序号/TTL/模式/限速/急停/心跳，
      取消公共 `/cmd_vel` 直接控制入口；
- [ ] `/chassis/state` 由底盘发布（control_mode/motion_allowed/feedback_valid/wheel_rpm）；
- [ ] 独立于 ROS/Python 的实体急停与驱动器失联看门狗，实测：
      杀导航 / 杀安全层 / 杀适配器 / 杀速度节点 / 断网 / CAN 故障 / 反馈丢失 均停车；
- [ ] 真实定位链路（IMU+RTK 室外，视觉/雷达里程计室内），`map -> odom -> base_link` 完整；
- [ ] 毫米波+双目真实障碍 → 近场硬停车信号（先“检测即停车”，绕行后做）；
- [ ] `check_ros_interfaces.py --mode hardware` 全绿；单元测试全绿；
- [ ] 轮子离地复测全部通过；
- [ ] 用户明确解除落地暂停。

## 6. 本轮改动文件

| 文件 | 改动 |
|---|---|
| `launch/navigation_hardware_dry_run.launch.py` | 移除默认 scenario，改为 `with_scenario` 显式开关 |
| `scripts/start_nav_hardware_dry_run.sh` | 默认不启动 CAN 速度节点；`--allow-cmd-vel` 才启动；台架模式额外启动 `flat_ground_grid.py`（全空白栅格、不发目标）；**已部署** |
| `scripts/stop_nav.sh` | 先请求安全层关闭自主模式；不直接发布 `/cmd_vel`；显式停 adapter/速度节点/栅格节点；**已部署** |
| `tools/hardware_adapter.py`（设备 `/root/nav_ws/scripts/`） | 参数生效、序号/TTL/急停校验、单调时钟、退出零速 |
| `tools/wheel_speed_node.py`（设备 `/root/wheel_speed_node.py`） | 真实 dt 里程计、motion_allowed/can_healthy/command_age 真实值、单调时钟 |
| `navigation_stack/tests/test_maneuver_manager.py` | 修正过时断言（U_TURN 0.375 m/s） |

## 7. v4 C++ 安全出口（台架切换说明）

- v4 源码/构建：`/root/chassis_ros2_nav_v4/src` + `/root/chassis_ros2_nav_v4/build`；v3 原样保留。
- 台架启动：`bash /root/ros2_bridge/start_v4_bench.sh`（SBUS 仿真 + v4 + 导航/安全层 + 空白栅格，**不启动** Python 速度节点/适配器）。
- 任务：`bash /root/ros2_bridge/run_mission_bench_v4.sh FORWARD -p distance_m:=0.5`。
- 停止：`bash /root/ros2_bridge/stop_v4_bench.sh`。
- **禁止** v3、Python `wheel_speed_node`、v4 同时占用 CAN。
- v4 未设置 systemd 默认服务；地面测试前不得切换为默认。
