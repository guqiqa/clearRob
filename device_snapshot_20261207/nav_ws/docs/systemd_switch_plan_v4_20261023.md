# v4 底盘 systemd 切换方案（现场确认版，未执行）

更新：2026-10-23 22:08  状态：**已执行并通过（PASS）**，执行记录见 acceptance §2.10 与 `onsite_confirmation_20261023.md`

## 0. 重要背景

- 设备上**不存在** v3 的 systemd 单元（`laifei-wheel-controller.service` 无文件）；
  v3 一直由手动脚本 `start_chassis_ros2.sh` 启动，无开机自启；
- 本次“切换”= 新增两个 v4 单元；回滚 = 移除两个单元 + 回到手动 v3 脚本；
- 备份已完成：`/root/backup_systemd_switch_20261023_2139`（见 `v3_backup_manifest_20261023.txt`）。

## 1. 现场安全确认（执行前必须逐项确认）

- [ ] 1. 现场人员在设备旁；
- [ ] 2. 急停与物理断电可立即执行；
- [ ] 3. 轮子已离地（悬空）；
- [ ] 4. 允许新增并启用 `laifei-sbus-emu.service` + `laifei-chassis-v4.service`；
- [ ] 5. 切换窗口内不运行 v3、`wheel_speed_node`、`hardware_adapter`。

签字/时间：____________________

## 2. 已审查的单元文件（staged，未安装）

仓库路径：`deploy/systemd/`（`laifei-sbus-emu.service`、`laifei-chassis-v4.service`、`gen_config_emu_and_run.sh`）

### laifei-sbus-emu.service

```ini
[Unit]
Description=Laifei SBUS neutral-frame emulator (PTY)
After=network.target

[Service]
Type=simple
User=root
ExecStart=/usr/bin/python3 /root/ros2_bridge/sbus_emu.py
Restart=always
RestartSec=1

[Install]
WantedBy=multi-user.target
```

### laifei-chassis-v4.service

```ini
[Unit]
Description=Laifei chassis v4 (speed mode, SafeMotionCommand safety exit)
After=network-online.target laifei-sbus-emu.service
Wants=network-online.target laifei-sbus-emu.service
BindsTo=laifei-sbus-emu.service

[Service]
Type=simple
User=root
WorkingDirectory=/root/chassis_ros2_nav_v4
Environment=ROS_DOMAIN_ID=0
Environment=RMW_IMPLEMENTATION=rmw_fastrtps_cpp
Environment=FASTDDS_BUILTIN_TRANSPORTS=UDPv4
# fail-fast: SBUS PTY 必须在 5 s 内就绪，否则不启动 v4
ExecStartPre=/bin/bash -c 'set -e; for i in $(seq 1 50); do [ -s /tmp/sbus_emu_path ] && exit 0; sleep 0.1; done; echo "sbus_emu PTY not ready"; exit 1'
# fail-fast: can0 初始化失败（含 bitrate 校验）则禁止启动 v4
ExecStartPre=/bin/bash -c 'set -e; ip link set can0 down; ip link set can0 type can bitrate 500000; ip link set can0 up; ip link set can0 txqueuelen 1000; ip -details link show can0 | grep -q "bitrate 500000"'
ExecStart=/root/chassis_ros2_nav_v4/scripts/gen_config_emu_and_run.sh
# 默认手动模式：不在 ExecStartPost/ExecStop 中使能自主模式或发送运动目标
Restart=on-failure
RestartSec=2
StartLimitIntervalSec=60
StartLimitBurst=3
# 退出/停止：SIGINT 触发控制器停车（零速 + 心跳），超时后强制结束
KillSignal=SIGINT
TimeoutStopSec=5
KillMode=mixed

[Install]
WantedBy=multi-user.target
```

### gen_config_emu_and_run.sh

- 读取 `/tmp/sbus_emu_path`，缺失/无效直接退出 1（不启动 v4）；
- 生成 `config_emu.xml` 后 `exec` v4；
- 不调用任何 autonomous 模式服务，不发运动目标。

## 3. 约束符合性说明

| 约束 | 实现方式 | 备注 |
|---|---|---|
| 默认手动模式 | v4 内部 `autonomous_mode_=false`；unit 无 ExecStartPost 调用 | 需切换后 `/chassis/state.control_mode=MANUAL` 验证 |
| 不自动发送运动目标 | unit 只启动 v4；nav/safety/grid/mission 不包含在 unit 内 | 任务节点仍需人工启动 |
| 不自动开启自主模式 | 无任何 `set_autonomous_mode` 调用 | 与 v3 脚本不同，v4 单元不会自动使能 |
| can0 初始化失败禁止启动 v4 | ExecStartPre `set -e` + bitrate 校验 | 失败时服务退出，systemd 重试 3 次后停止 |
| v4 退出输出零速并停止 CAN | v4 SIGINT → 主循环退出前 `controller.stopAll(true)` + 心跳；`KillSignal=SIGINT` | 切换日验证 `systemctl stop` 后 `/odom`/`/chassis/state` 零速且无进程 |
| sbus_emu 异常时 v4 停车 | `BindsTo=laifei-sbus-emu.service` → sbus 单元停止/失败时 v4 单元被停止 → SIGINT 停车 | **限制**：仅覆盖进程退出/失败；若 sbus_emu 进程活着但不再发帧，v4 当前无 SBUS 看门狗（建议后续加） |
| 保留 v3 备份/手动回滚 | `/root/backup_systemd_switch_20261023_2139` + 手动 `start_chassis_ros2.sh` | 见回滚命令 |

## 4. 执行顺序（已修正 dry-run 位置）

> 原建议顺序“启动 v4 后 dry-run”会导致两个 `laifei_chassis_driver` 同时存在、
> `/chassis/state` 出现两个发布者。**dry-run 必须在 v4 服务停止状态下单独执行**。

```text
1) 现场确认（§1 五项）
2) 安装两个 unit + 辅助脚本（不 enable）
3) systemctl daemon-reload
4) dry-run（v4 服务未启动）：
     /root/chassis_ros2_nav_v4/build/RemoteControl_WheelPID_V2 --dry-run /root/chassis_ros2_nav_v4/src/config.xml
   检查：/chassis/state 唯一发布者、/cmd_vel 0 发布者、模式服务存在、无非零运动；Ctrl-C 退出
5) systemctl enable --now laifei-sbus-emu.service   # 生成 PTY
6) systemctl enable --now laifei-chassis-v4.service
7) 检查 /chassis/state、/odom、/cmd_vel 发布者、CAN 控制者唯一、control_mode=MANUAL
8) 轮子离地 FORWARD 0.5 m
9) 轮子离地 BACKWARD 0.5 m
10) 轮子离地 RECTANGLE 2.0 m
11) 急停、命令超时复测
12) 记录结果与哈希，结束窗口
```

## 5. 切换后验证命令（摘要）

```bash
ros2 node list | grep laifei_chassis_driver
ros2 topic info /cmd_vel          # 期望 Publisher count: 0
ros2 topic echo /chassis/state --once   # control_mode=MANUAL, feedback_valid=true, can_healthy=true
ros2 service list | grep autonomous
pgrep -af "RemoteControl|wheel_speed_node|hardware_adapter"   # 期望只有 v4
ip -details link show can0
systemctl status laifei-sbus-emu.service laifei-chassis-v4.service --no-pager
```

## 6. 回滚方案（目标 < 2 min）

```bash
systemctl disable --now laifei-chassis-v4.service
systemctl disable --now laifei-sbus-emu.service
rm -f /etc/systemd/system/laifei-chassis-v4.service /etc/systemd/system/laifei-sbus-emu.service
systemctl daemon-reload
pgrep -af "RemoteControl|sbus_emu" || echo CLEAN
bash /root/ros2_bridge/stop_v4_bench.sh
bash /root/ros2_bridge/start_chassis_ros2.sh   # v3 手动链路（会打开 can0 并自动使能自主模式）
md5sum /root/chassis_ros2_nav_v3/build/RemoteControl_WheelPID_V2   # 期望 829052eb...
```

## 7. 立即回滚触发条件

- v4 无法发布有效 `/chassis/state`；
- 出现第二个 CAN 控制者；
- 自主模式异常自动开启；
- dry-run 出现非零运动命令；
- `/odom` 符号或方向异常；
- 急停、命令超时或退出停车失败。

## 8. 残留限制（需知悉）

1. **sbus_emu 进程活着但不发帧**时，v4 目前无 SBUS 看门狗，不能自动停车（BindsTo 只覆盖进程停止/失败）；
   如需该场景，建议切换前/后单独加 v4 SBUS 帧超时检测（会改变二进制哈希，需要重新跑接口/稳定性）。
2. 两个新增单元 `Restart=on-failure`，异常时最多重试 3 次；重启后 v4 默认 MANUAL，需人工使能。
3. 本方案不包含 nav/safety/grid/mission 的 systemd 化，它们仍按脚本启动。
