# 导航接入验收记录（2026-10-22）

设备：Horizon X5 / aarch64 / Ubuntu 22.04.5，IP 192.168.137.10，ROS 2 Humble
（设备为精简版 + 官方 arm64 组件树 /opt/ros/humble_official）。
代码基线：V2.zip `releases/20260921_134951_frozen_ros2_app`（不替换底盘版本）。

## 1. 阶段结果

| 阶段 | 内容 | 结果 | 证据 |
|---|---|---|---|
| P0 | 备份 | ✅ | `/root/backup_20261021_nav/`（dpkg 快照、部署 tar、二进制/配置 sha256） |
| P1 | 工具链 + navigation_interfaces（aarch64，7 条消息） | ✅ | `ros2 interface show` 通过；`.so` 为 ELF64 AArch64；含 RadarTarget/RadarTargetArray/PerceptionHealth 预留消息 |
| P2 | Python 导航包部署 + 仿真链路 | ✅ | 4 节点（navigation_node/safety_supervisor/chassis_adapter/navigation_scenario）；`/navigation/status` 输出 OK/RUNNING，安全层 APPROVED |
| P3a | 底盘固定档位改可调速（C++ 源码补丁） | ✅ 进程、ROS 速度模式与 `/odom` 已验证；安全接口仍待接入 | 设备记录：重建 `RemoteControl_WheelPID_V2` 后可运行；`/cmd_vel` ROS 速度模式生效；详见 §2.1 |
| P3b | 速度环保持（轮子离地） | ✅ | 10 RPM：稳态平均误差 0.69–0.92 RPM（最大 1.50）；47.7 RPM（0.5 m/s）：误差 ≤0.08 RPM；差速 v=0.1 m/s、w=0.3 rad/s → 左 3.1 / 右 16.0 RPM |
| P4 | 导航→底盘闭环干跑（轮子离地） | ✅ | 1.5 m 目标：规划 OK → 安全 APPROVED → `/cmd_vel` → CAN → PID → `/odom`，最终 `COMPLETED / goal_reached=true / progress=1.0`，里程计 1.537 m |
| P4b | 安全停车 | ✅ | 急停→`STOP:EMERGENCY_STOP`；模式关闭→`STOP:AUTONOMOUS_MODE_DISABLED`；适配器被杀→轮速节点 `fresh=False` 且目标 0；底盘状态丢失→`CHASSIS_STATE_HEARTBEAT_LOST` |
| P6 | 传感器接口预留 | ✅ | fake_radars→sensor_fusion：fusion_ok=true，4 路 active，栅格 80×80/odom/4 个占用单元；enabled=false 不发布；sensors_tf.launch.py 启动 6 个静态 TF 发布器 |
| P7 | 文档/注册表/验收 | ✅ | 本文件 + `docs/interface_matrix.md` + `config/interface_register.yaml` |

未进行：落地（地面）实验——按用户要求暂停。

## 1.1 接口校验结果（bench 模式，2026-10-22）

`check_ros_interfaces.py --mode bench --rate`：**PASS=12，FAIL=0，WARN=0，SKIP=12**
（SKIP 均为预留传感器/预览接口）。核对项含类型、唯一拥有者、发布者数量、QoS、
`/odom` frame_id/child_frame_id 与频率：/cmd_vel 19.6 Hz、/odom 50.0 Hz、
/chassis/state 49.5 Hz、/navigation/motion_request 20.2 Hz、
/safety/safe_motion_command 20.3 Hz。

## 2. 关键测量

- 轮速环（驱动器速度模式，can0 500 kbit/s）：10 RPM 目标稳态误差 ≤1.5 RPM；47.7 RPM 误差 ≤0.08 RPM。
- 速度节点（Python 过渡）：`/cmd_vel` 0.1 m/s → 每轮 9.55 RPM 目标，实测 8.5–10.1 RPM。
- 导航闭环：1.5 m，终点里程计 1.537 m，状态 COMPLETED。
- 设备时序：导航节点在该设备上偶发 `LOCALIZATION_FEEDBACK_STALE`（执行器排队延迟），
  台架使用 `odom_max_age_s=1.50`、`grid_max_age_s=4.0`（正式硬件链路需复测/优化）。

## 2.1 重要更新：C++ 底盘程序已可运行（2026-10-22）

此前的 `SerializedMessage` / dispatch 异常并非 rclcpp ABI 根因。实际原因是设备
`libc6-dev` 中 8 个 CRT 启动对象的符号表被裁剪（例如 `Scrt1.o` 没有 `_start`），
导致本机编译程序入口链接异常，进而表现为启动期异常。已用官方 `libc6-dev` CRT
对象修复，`dpkg -V libc6-dev` 通过；修复前对象备份于
`/root/backup_20261021_nav/crt_corrupt_20261022.tar.gz`。

修复后验证记录：`min_ref` / `fix_a` 可正常进入 `main()`；重建的
`RemoteControl_WheelPID_V2` 可启动、发布 `/odom` 并进入 ROS 速度模式，日志中
`Cannot dispatch` 计数为 0。故原风险清单中的“C++ 运行受阻”结论已过时，应视为解决。

**可运行不等于已完成正式安全接入。** 当前仍需收口：

1. 由 C++ 底盘直接消费并校验 `SafeMotionCommand`，避免任何节点经公共 `/cmd_vel`
   绕过安全层；目前 `/cmd_vel` 仍是可被任意节点发布的入口。
2. C++ 底盘补齐正式 `/chassis/state` 发布及 `/chassis/set_autonomous_mode` 服务契约；
   现有 `/chassis/state` 观测来自过渡链路时，不能据此认定 C++ 驱动已实现。
3. 使用 `navigation_interfaces` 正式构建底盘程序，完成序号、TTL、模式、限速和停止语义校验。
4. 设备上的 C++ 速度模式和 `/odom` 已有运行验证记录，但本轮未复核设备当前进程、二进制哈希或上述接口状态。

## 2.2 启动/停机安全加固（2026-10-22 18:30）

针对“硬件启动会自动产生运动目标”“dry-run 实际控制真实 CAN”“停止脚本不完整”三项风险，
已按“先冻结安全启动方式、再收紧底盘出口”的顺序完成第一批改造：

1. **安全启动**：`launch/navigation_hardware_dry_run.launch.py` 不再启动
   `navigation_scenario`（改为 `with_scenario:=true` 显式启用，仅用于轮子离地台架）；
   `start_nav_hardware_dry_run.sh` 默认 `publish_cmd_vel=false`（纯干跑，不向 /cmd_vel 发速度），
   不再自动调用 `/control/set_autonomous_mode true`，而是显式置 false（手动 + 零速），
   目标必须由明确的任务节点人工下发。台架闭环需显式加 `--allow-cmd-vel`。
2. **安全出口**：`hardware_adapter.py` 现在真正读取 `publish_cmd_vel`/`command_timeout_s`/
   `publish_rate_hz` 等参数；转发前校验 enable、stop_required、emergency_stop、
   序号单调（安全层重启后 0.5 s 重建基线）、消息年龄 ≤ min(timeout, msg.ttl_s)；
   看门狗全部改为 `time.monotonic()`，退出时发布零速。
3. **安全停机**：`stop_nav.sh` 先发一帧零速，再按依赖顺序停止全部节点，
   并显式停止 `hardware_adapter` 与 `wheel_speed_node`（不再依赖文档里额外的 pkill）。
4. **反馈真实性**：`wheel_speed_node.py` 里程计积分改用真实 tick 周期（不再固定 20 ms），
   `motion_allowed`/`can_healthy`/`command_age_s`/`safety_state` 输出真实判定，
   看门狗同样使用单调时钟。
5. **回归**：导航栈单元测试修正 SWEEPING 速度上限变更后的过时断言
   （U_TURN 0.50×0.75=0.375 m/s），本地 45/45 通过；安全层 6/6 通过。
6. **设备时间**：系统时间已校到 2026-10-22（RTC 已回写；设备无外网仍无 NTP，
   重启后若漂移需再次校准）。
7. **仍缺（下一步）**：`/cmd_vel` 仍是公共话题，任何节点都能发布并绕过安全层；
   正式方案应让 C++ 底盘驱动直接消费 `SafeMotionCommand` 并复核序号/TTL/模式/限速，
   取消公共 /cmd_vel 直接控制入口；该改造需按注册表流程更新接口并跑检查器。

## 3. 已知问题与风险

1. **安全出口尚未封闭**：C++ 底盘尚未直接消费 `SafeMotionCommand`；公共 `/cmd_vel`
   可绕过导航安全层。正式展示前要明确唯一控制入口并在底盘侧再次校验。
2. **底盘原生状态接口未确认**：Python 过渡节点可观测 `/chassis/state`，但 C++ 驱动的
   状态发布和服务名尚未完成接口验收；自动任务启动依赖新鲜 `/odom`、有效底盘反馈和急停状态。
3. **故障保护需实测**：实体急停、遥控接管、驱动器失联看门狗，以及杀导航/安全层/适配器、
   断网、CAN 故障时的停止行为尚未完成系统化实测。
4. **传感器未完成实车标定**：当前阶段允许先不主动避障，但定位仍需确认实际来源、坐标系、
   质量标志和失效停车行为；室内外正式导航暂不视为验收完成。
5. **设备部署一致性待复核**：本机后续安全修正尚未同步设备，需在设备上核对脚本、源码、
   安装包和运行二进制哈希后再执行任何动力测试。

## 3.1 M4 固定演示任务

现场阶段报告记录 `demo_mission_manager` 已部署，支持 `FORWARD`、`BACKWARD`、
`RECTANGLE_LOOP`、`STOP`；设备 dry-run 冒烟和当时的 12 项任务单测通过，未启动电机。
该部署结果本轮未远程复核。本机审查后新增了以下未部署修正：任务正常完成/导航中止后
统一关闭自主模式、等待自主模式服务成功后才发送首个目标、明确 STOP 语义，以及默认
dry-run 不启动会访问 CAN 的速度节点。必须先完成重新测试和部署核对，不能把本机修正
当作设备已具备的行为。

## 4. 部署位置

| 内容 | 设备路径 |
|---|---|
| 接口包（aarch64） | /root/nav_ws/install/navigation_interfaces |
| 导航/安全/底盘适配包 | /root/nav_ws/install/{navigation_ros2,safety_supervisor,chassis_adapter} |
| 环境脚本 | /root/nav_ws/env.sh |
| 接口注册表/检查器 | /root/nav_ws/src/config/interface_register.yaml、/root/nav_ws/scripts/check_ros_interfaces.py |
| 过渡节点/适配器 | /root/wheel_speed_node.py、/root/nav_ws/scripts/hardware_adapter.py |
| 感知骨架/模拟雷达 | /root/nav_ws/scripts/sensor_fusion_node.py、fake_radars.py |
| 底盘 C++ 补丁构建（未启用） | /root/chassis_ros2_nav_v3/build/RemoteControl_WheelPID_V2 |
| 原厂底盘（可回滚） | /root/chassis_ros2_app_20260921/ |
| 备份 | /root/backup_20261021_nav/ |

## 5. 启停与回滚

```bash
# 仅启动安全 dry-run；默认不启动 wheel_speed_node、不访问 CAN、不使能自主模式
bash /root/ros2_bridge/start_nav_hardware_dry_run.sh
ros2 node list
ros2 topic info /cmd_vel
ros2 topic echo --once /safety/status

# 停止（先经安全层撤销自主模式，不直接向 /cmd_vel 发命令）
bash /root/ros2_bridge/stop_nav.sh

# 回滚到原厂底盘（ROS 2 模式）
bash /root/ros2_bridge/start_chassis_ros2.sh
```

## 6. 接口校验

```bash
source /root/nav_ws/env.sh
python3 /root/nav_ws/scripts/check_ros_interfaces.py --mode bench --rate
```

`--allow-cmd-vel`、开启自主模式和 `/demo_mission/start` 均属于动力测试步骤；本记录不作为
启动授权。执行前必须确认轮子离地、现场操作员在场、急停/断电可立即触达，并确认设备已部署
并审查对应版本的启动、停机与底盘安全出口代码。

## 2.3 台架电机验收（2026-10-22 21:20-21:45，轮子离地）

前置：本机修正已部署并与设备哈希核对一致；dry-run 验收通过（默认不启动 CAN 速度节点、
`publish_cmd_vel=false`、`/cmd_vel` 无发布者、自主模式关闭、无 odom 时任务启动被拒绝、
停机无残留进程）。

| 项目 | 结果 | 证据 |
|---|---|---|
| M1 FORWARD 0.5 m @0.10 m/s | ✅ COMPLETED | 里程计 x: 0 → **+0.5033 m**（误差 +3.3 mm），稳态均速 **0.0999 m/s**，到位后速度归零 |
| M2 BACKWARD 0.5 m @0.10 m/s | ✅ COMPLETED | 里程计 x: 0 → **-0.5014 m**（误差 -1.4 mm），方向/里程计符号正确，航向保持 ±0.2° |
| M3 RECTANGLE_LOOP 2.0 m、r=0.6、step=0.4 | ✅ COMPLETED（67 s，12 段） | 一圈闭合误差 **5.2 cm**，最大偏离理论中心线 **6.3 cm**，终航向误差 **4.2°**，包围盒 x∈[-0.599,1.401] y∈[-0.001,2.000]，完成后零速无漂移 |

本轮暴露并修复的问题：
1. 导航节点在 `/navigation/goal_reverse` 回调里调用 `publish_status` 少传 `stop` 参数导致节点崩溃（后退任务超时）；已修复并重新部署。
2. 只靠栅格规划 + 弦逼近无法完成 90° 转角（cross-track 中止）；新增无网格直线/圆弧目标话题
   `/navigation/goal_straight`、`/navigation/goal_arc`：短直边与圆角由导航节点直接生成恒定曲率
   轨迹（带前馈角速度），矩形任务因此通过。
3. 台架无真实感知时，`--allow-cmd-vel` 模式额外启动 `flat_ground_grid.py` 发布全空白局部栅格
   （不发布任何目标），仅用于台架/地面演示规划。

重复性（同参数各 5 次，2026-10-22 22:10-22:20）：FORWARD 5/5 COMPLETED，终点均值 **0.4991 m**、
最大偏差 **4.8 mm**、稳态均值 0.1028 m/s；BACKWARD 5/5 COMPLETED，终点均值 **-0.5008 m**、
最大偏差 **3.9 mm**、稳态均值 0.1027 m/s。10 次全部到位后零速（停车后 3 s 内 |v|max=0）。

起步尖峰 A/B（各 3 次，0.5 m @0.10 m/s）：kick=120（默认）峰值 **0.208-0.251 m/s**、
持续 0.18-0.24 s（出现在起步后 0.18-0.22 s）；kick=0 时峰值降到 **0.108 m/s**，
但一次出现起步迟滞（起步阶段速度偏低）。说明尖峰来自起步 kick，可控。

低速转速稳定性扫描（wheel_speed_node ROS 路径，稳态 rpm 峰峰值）：
0.05 m/s(4.8 rpm) 1.65 rpm；0.08(7.6) 2.08；**0.10(9.5) 2.5-2.7（明显抖动）**；
**0.12(11.5) 0.10**；0.14(13.4) 0.09。结论：约 9.5 rpm 附近驱动器内部速度环处于
临界失稳区（左右轮反相摆动，肉眼/听感即“卡顿”），≥11.5 rpm 后非常平稳。
该现象需控制器侧处理（驱动速度环参数或软件低速补偿），不能用降低导航速度上限掩盖；
台架可先用 ≥0.12 m/s 完成演示链验证，地面 0.05-0.10 m/s 的运行需先解决该低速段。

注意：起步瞬间里程计会出现短时速度尖峰（本次记录 max |v|≈0.31 m/s，来自驱动器起步电流 kick），
稳态速度严格为 0.10 m/s；正式接地前需评估该尖峰或调低 kick 电流。

## 2.4 0.12 m/s 稳定速度区台架验收（2026-10-23 16:00-16:50，轮子离地）

新增独立 profile `GROUND_DEMO_BENCH_STABLE`（0.12 m/s、ω≤0.20 rad/s、圆弧半径 0.6 m、
kick 保持默认），不覆盖地面工况 `GROUND_DEMO`；配套 `config/ground_demo_bench_stable.yaml`
（安全层上限 0.12/0.20）。每组 3 次，全部通过：

| 任务 | 次数 | 结果 | 终点/闭合误差 | 稳态速度 | 起步峰值 | 停车后残余 |
|---|---|---|---|---|---|---|
| FORWARD 0.5 m | 3/3 COMPLETED | ✅ | +0.4 / +1.8 / +3.3 mm | 0.1198–0.1201 m/s | 0.211–0.219（0.22–0.24 s） | 0 |
| BACKWARD 0.5 m | 3/3 COMPLETED | ✅ | +17.1 / +18.1 / +17.4 mm（略停早，容差内） | 0.1190–0.1198 m/s | 0.237–0.262（0.26–0.28 s） | 0 |
| RECTANGLE 2.0 m（r=0.6） | 3/3 COMPLETED | ✅ | 闭合 2.0 / 6.4 / 3.8 cm；终航向误差 7.4 / 10.2 / 9.4° | 平均 0.101–0.102 m/s（含转角减速） | 段起步瞬时 0.30–0.32 | 0 |

矩形稳定通过所需的轨迹层修正（本次完成）：
1. 直边/圆弧轨迹加入**按段长缩放的减速斜坡**（0.15×段长，最小 0.05 m，最大 0.15 m），
   避免短段出现长时间蠕行；
2. 轨迹 phase 不再使用含 `SETTLE`/`BRAKE` 的命名，避免被 tracker 当成模板过渡段而超时；
3. `GROUND_DEMO_BENCH_STABLE` 完成容差放宽到位置 0.12 m / 航向 0.30 rad（约 17°），
   残差由下一段继续修正（安全层禁止 linear=0 原地旋转）；
4. 追踪超时余量 12 s → 25 s，避免“慢但安全”的低速段被误判超时。

仍待处理：
- **起步峰值**仍为 0.21–0.32 m/s（kick 造成，持续约 0.2–0.3 s）；kick 30/60/120 ×3 对照实验
  尚未执行（单位已确认：`current_10mA`，120=1.2 A，kick_ms 窗口内每 20 ms 持续下发）；
- **0.10 m/s（9.5 rpm）稳态抖动**仍未解决，需在 C++ 正式底盘链路（软件电流环）上复测；
- 以上均为轮子离地结果，不代表地面安全验收；地面测试前仍需完成 C++ SafeMotionCommand、
  /chassis/state、急停与断链验收。

## 2.5 C++ 安全出口 v4（SafeMotionCommand）验收（2026-10-23，轮子离地）

独立目录 `/root/chassis_ros2_nav_v4`，v3 二进制/源码/服务全部保留；未设为默认服务。

### 接口与静态检查

- 订阅 `/safety/safe_motion_command`；发布 `/chassis/state`；服务 `/chassis/set_autonomous_mode` + 兼容别名 `/set_autonomous_mode`；
  `ROS_Legacy_CmdVel_Enable=0`（`/cmd_vel` 保留订阅但默认不参与控制）。
- 使用 `navigation_interfaces` 重新构建通过（aarch64）；`--check-config` 通过。
- 无电机 `--dry-run`（不打开 CAN/SBUS/IMU）：节点可启动、`/chassis/state` 1 个发布者、
  `/cmd_vel` 发布者 0、`/chassis/state` 字段真实刷新、模式服务可切换 manual/autonomous。
- 台架链路不启动 Python `wheel_speed_node` 与 `hardware_adapter`，CAN 只有 v4 一个控制者。

### 轮子离地运行（0.12 m/s bench-stable，v4 闭环）

| 任务 | 结果 | 位置/闭合误差 |
|---|---|---|
| FORWARD 0.5 m | ✅ COMPLETED | 0.5148 m（+1.48 cm） |
| BACKWARD 0.5 m | ✅ COMPLETED | -0.4882 m（+1.18 cm） |
| RECTANGLE 2.0 m（r=0.6） | ✅ COMPLETED（67 s） | 闭合 6.4 cm |

### 故障测试（v4 链路）

| 故障 | 结果 | 证据 |
|---|---|---|
| 急停（/safety/emergency_stop=true） | ✅ 零速 + 锁存 | v4 进入 `LATCHED_FAULT`，fault=`SAFE_COMMAND_ESTOP`，目标 0 |
| 关闭安全层自主模式 | ✅ 零速 | 安全层输出 STOP，v4 目标 0；2 s 后 odom 不再变化 |
| 杀死导航节点 | ✅ 零速 | 请求 TTL 到期，安全层转 STOP，v4 目标 0 |
| 杀死安全层 | ✅ 零速 + 锁存 | v4 `SAFE_COMMAND_TIMEOUT`（command_age 超 TTL），目标 0 |
| CAN 断开（can0 down） | ✅ 锁存 CAN_FAULT | v4 `can_receive_error: Network is down`；随后 CAN 写失败进程退出（无法再下发电机指令） |
| 断网（eth0 down 4 s） | ⚠️ **未停车** | 本地节点走 loopback，DDS 不受 eth0 影响；任务继续并 COMPLETED |

**结论**：v4 已具备 SafeMotionCommand 直接消费、进程内二次校验、`/chassis/state` 与故障锁存；
CAN/反馈/超时/急停均能停车。**“外部断网停车”不成立**：所有控制节点同机运行，断 eth0 不影响 loopback 通信；
若要求断网必须停车，需要增加“远程心跳缺失”判据（例如上层/遥控心跳）或独立的底盘侧外部看门狗。

### 仍待完成

- v4 尚未替换 systemd 默认服务（保持 v3 可回滚），地面测试前需用户确认切换窗口。
- v4 链路尚未做 kick 30/60/120 对照（建议固定 120 完成后统一试验）。
- 0.10 m/s（9.5 rpm）低速抖动问题仍未在 v4 链路上复测。
- eth0 链路本身存在周期性 down/up（约每 15 min，dmesg 可见），属现场网络/硬件问题，需排查。

## 2.6 v4 控制参数验证（2026-10-23 19:00-19:40）

### 结论先行

1. **v4 当前配置 `Wheel_Control_Mode=speed`（驱动器速度环）**：台架 F/B/R 全部通过，
   起步峰值 0.129/0.132 m/s（无 >0.15 m/s 的持续段），稳态 0.1197±0.0034（前进）/0.1132±0.0168（后退）。
2. **kick 参数只在 current 模式生效**：`Wheel_Start_Initial_Current/Kick_ms` 等只被
   `applyWheelSpeedControl` 的软件电流环分支使用；speed 模式下直接下发驱动器速度目标，**没有 kick 可调**。
3. **切换到 current 模式后低速严重失稳**：直接注入合法 SafeMotionCommand 扫描（每档 9 s，持续发布无间隙）：

| 目标速度 | 实测均值 | 标准差 | 峰值 | 轮速峰峰值 |
|---|---|---|---|---|
| 0.05 m/s | 0.197 | 0.105 | 0.451 | 96.9 rpm |
| 0.08 m/s | 0.226 | 0.120 | 0.483 | 40.2 rpm |
| 0.10 m/s | 0.238 | 0.091 | 0.473 | 96.3 rpm |
| 0.12 m/s | 0.195 | 0.095 | 0.414 | 78.9 rpm |

current 模式任务级复测：FORWARD 过冲 +5.5 cm、BACKWARD -5.3 cm，矩形第 2 段 cross-track 中止；
起步峰值 0.805/0.825 m/s（约 6-7 倍目标速度）。**current 环路当前不可用，需要专项调参后才能做 kick 对照。**

### kick 对照（30/60/120）暂缓的原因

- kick 只在 current 模式生效；该模式目前开环/闭环行为异常（实测速度约 2 倍目标且大幅振荡），
  在未修复前做 kick 对照没有意义（峰值主要来自环路失稳，而不是 kick 电流）。
- speed 模式无 kick 逻辑，起步峰值已很低（0.13 m/s），无需 kick。
- 已保留 current 模式配置样本 `config_current_mode.xml` 供后续调参使用；当前设备已恢复 speed 模式。

### 独立反馈丢失测试（未完成，方案已定）

- 仅断开 CAN 不能区分“CAN 断链”和“反馈丢失”。计划在 v4 加一个**仅测试用**的注入开关
  （`--inject-feedback-loss-after-s N`：保持 CAN 通信、强制 feedback 无效），验证：
  1) 规定时间内（< 0.25 s，控制周期级）进入 `LATCHED_FAULT / CHASSIS_FEEDBACK_LOST`；
  2) 关自主模式再开可清除锁存；3) 清除后能重新接收命令。
- 该开关只用于台架验证，不进入默认启动路径。

### 断网停车设计（建议）

- 分层：底盘本地看门狗（控制/导航/安全层失效→停车）已在 v4 内实现；
  “外部连接断开即停车”属于第二层，需显式启用。
- 外部心跳建议：周期 100 ms；失效阈值 500 ms（保守 1 s）；动作=零速+锁存；恢复=人工重新使能。
- 不把 SSH 断开作为停车判据；`eth0` 周期性 link down/up 属运维网络问题，单独排查
  （dmesg 已记录 4 次；EEE 不支持，建议检查网线/交换机端口/供电/驱动协商）。

## 2.7 speed 模式低速扫描 + 反馈丢失注入测试（2026-10-23 19:40-20:00）

配置冻结：`Wheel_Control_Mode=speed`。current 模式仅保留样本 `config_current_mode.xml`，
**不作为默认配置、不用于地面测试**；kick 对照标记为“speed 模式不适用”，不阻塞阶段目标。

### 低速稳态扫描（直接注入合法 SafeMotionCommand，每档 9 s，3 次重复）

| 目标 | 实测均值 | 标准差 | 峰峰值 | 左右轮相关系数 | 起步峰值 |
|---|---|---|---|---|---|
| 0.05 m/s | 0.0495-0.0506 | 0.0018-0.0021 | 0.008-0.011 | -0.06~+0.12 | 0.054-0.056 |
| 0.08 m/s | 0.0786-0.0800 | 0.0029-0.0035 | 0.013-0.018 | -0.21~+0.22 | 0.088-0.089 |
| 0.10 m/s | 0.0991-0.1004 | 0.0036-0.0041 | 0.017-0.019 | -0.19~+0.05 | 0.107 |
| 0.12 m/s | 0.1199 | **0.0002** | **0.0009** | -0.05~+0.05 | 0.120-0.123 |

- 直接速度注入下左右轮相关系数接近 0：**无持续反相摆动**；
- 0.12 m/s 波动最小（std 0.0002 m/s），确认为当前台架稳定速度；
- 0.10 m/s 仍有约 ±0.004 m/s（≈±0.4 rpm）纹波，但比早期 9.5 rpm 抖动明显减小。

### 任务级低速验证（速度模式，FORWARD 0.5 m，每档 3 次）

- 12/12 **COMPLETED**；
- 到位误差：0.05 m/s +0.6~+1.1 cm；0.08 m/s -0.5~+5.7 cm（1 次异常）；
  0.10 m/s +0.6~+1.2 cm；0.12 m/s +0.9~+1.3 cm；
- 停车后 1 s 残余速度峰值 0（1 次 0.0105 m/s，已衰减）；
- 任务轨迹中左右轮相关系数约 -0.9：来自**航向修正的左/右轮差速指令**，不是轮速反相振荡；
  直接速度注入（无航向修正）时为 0，可区分。

### 反馈丢失注入测试（仅测试用参数）

`--inject-feedback-loss-after-s 8 --inject-feedback-loss-duration-s 4`：保持 CAN 通信，强制反馈无效 4 s。

| 检查项 | 结果 |
|---|---|
| 是否进入锁存 | ✅ `LATCHED_FAULT / CHASSIS_FEEDBACK_LOST`（与注入在同一控制周期，<20 ms） |
| 注入结束后 | ✅ 锁存保持（不会自动恢复） |
| 关自主模式→再开 | ✅ 锁存清除，`fault_reason=motion_permitted`，`motion_allowed=true` |
| 命令恢复 | ✅ 发布器继续下发时重新运动（`linear_velocity=+0.0959 m/s`，odom 前进） |
| 发布器停止后 | ✅ 重新进入 `SAFE_COMMAND_TIMEOUT` 锁存（预期） |

### 附带修正

- `/chassis/state` 的 `linear_velocity/angular_velocity` 改为 ROS 约定（前进 +、左转 +），与 `/odom` 一致；
  此前为底盘内部镜像符号（已修）。

## 2.8 hardware 模式接口全量检查（2026-10-23 20:00-20:25，不启动电机、不切换默认服务）

被测链路：`/root/chassis_ros2_nav_v4` + `navigation_node` + `safety_supervisor`（不启动 grid/mission），
chassis 保持 MANUAL，检查期间 `/odom` 位置保持 `(-0.0, 0.0)`。

### 结果汇总

| 检查 | 命令 | 结果 |
|---|---|---|
| 接口注册表检查（idle） | `check_ros_interfaces.py --mode hardware` | **PASS=17 FAIL=0 WARN=1 SKIP=13** |
| v4 专项审计（passive+estop） | `audit_v4_interfaces.py` | **PASS=22 FAIL=0** |
| 跟踪态频率检查 | `check_ros_interfaces.py --mode hardware --rate`（goal_straight 激活、仍 MANUAL） | **PASS=17 FAIL=0 WARN=1**，motion_request 20.4 Hz |
| 安全校验行为 | `v4_rejection_test.py`（停安全层，直接注入） | **PASS=8 FAIL=0** |

### 逐项核对

- `/safety/safe_motion_command`：唯一发布者 `safety_supervisor`，20.4 Hz，`sequence` 严格递增，`ttl_s=0.10`；
- `/chassis/state`：唯一发布者 `laifei_chassis_driver`，47.6 Hz，字段完整（control_mode/motion_allowed/emergency_stop/
  can_healthy/feedback_valid/linear_velocity/angular_velocity/wheel_rpm[4]/safety_state/fault_reason/command_age_s）；
- `/odom`：唯一发布者 `laifei_chassis_driver`，47.6 Hz，`odom`/`base_link`，运动时符号与 ROS 约定一致；
- `/chassis/set_autonomous_mode`、`/set_autonomous_mode`、`/control/set_autonomous_mode` 均存在且类型正确；
- `/cmd_vel`：**0 发布者**（v4 仅订阅兼容，`ROS_Legacy_CmdVel_Enable=0`）；
- 零半径旋转（lin=0, ang=0.1）：拒绝且 **odom 位移 0**，不锁存；
- 超限线速度（0.20 m/s > 配置上限 0.15）：拒绝且 **odom 位移 0**，不锁存；
- 命令超时：1.2 s 无消息 → `LATCHED_FAULT / SAFE_COMMAND_TIMEOUT`，`motion_allowed=false`；
- 关→开自主模式可清除超时锁存；急停可观测（`chassis_state.emergency_stop=true`、`safety/status=STOP:EMERGENCY_STOP`），
  锁存清除后 `fault_reason=no_motion_request`；
- v3 服务 `laifei-wheel-controller.service` = **inactive**，v3 二进制 md5 未变；检查后无残留进程。

### 说明与残留事项

- WARN 仅来自 `/set_autonomous_mode` 兼容别名（v4 有意保留，旧脚本可用）；
- `/navigation/motion_request` 仅在目标激活时发布 20 Hz（idle 无消息），故频率检查在 goal_straight 激活、
  chassis 仍 MANUAL 的状态下完成；检查期间无运动；
- 纵深防御调整：v4 配置速度上限从 0.5/1.0 收紧到 **0.15 m/s / 0.30 rad/s**，仍高于安全层 0.12/0.20，
  超限拒绝测试使用 0.20 m/s 验证；
- 未切换 systemd 默认服务，未进入地面测试。

### 版本哈希（本次检查）

```text
sha256 v4 二进制   c3d7674ba46a78e16b4851c58363e0b95af9f8371b6e5f320d628d06962d38c8
sha256 v4 main.cpp 9106b5357dac5e37fe139425403e3803869b4cd20c2a8b116de312c73a72e321
sha256 v4 config   653faa2d5059812bba4bcf9bd938e0fc038517decce7a82fec101b6d814efc96
md5    v3 二进制   829052eb019f30bc169bad5421366468
```

## 2.9 v4 长时间空载/往复稳定性（2026-10-23 20:27-20:52，全自动脚本，轮子离地）

脚本：`/root/ros2_bridge/stability_run.sh`（后台自动运行，阶段内自行采样，无人工轮询）；
链路：v4 + navigation_node + safety_supervisor + blank grid，chassis 在每轮任务内短暂使能。

### 空载 idle 10 min（每 60 s 采样，共 10 次）

- v4 进程 10/10 存活；RSS 恒为 **20 896 kB**（无增长）；
- `/chassis/state`：`feedback_valid=true`、`can_healthy=true`、`fault=no_motion_request` 全程稳定；
- `/odom` x 仅 0.000139 m 的初始量化值，之后**无漂移**；
- 结果：**idle_phase PASS**。

### 往复 20 次（FORWARD/BACKWARD 0.5 m @0.12 m/s）

- **20/20 COMPLETED**，v4 每轮存活；
- 单次行程 0.4826-0.5159 m（前进 0.506-0.516 m，后退 0.482-0.485 m）；
- 20 轮净位移 x≈0.270 m（每对前进/后退约 +1.35 cm 偏置，与低速任务的正向偏置一致，追踪会修正）；
- RSS 全程 20 896 kB，无增长；
- 结果：**cycles_ok=20/20**。

### 系统健康

- `can0` 统计：`re-started=0 bus-errors=0 arbit-lost=0 error-warn=0 error-pass=0 bus-off=0`，
  RX/TX `errors=0 dropped=0`；dmesg 无 CAN 错误（仅初始化行）；
- 测试期间 `eth0` link down 计数未增加（仍为 5 次历史记录）；
- 结束后进程 CLEAN，默认服务 `laifei-wheel-controller.service` 仍 `inactive`。

### 结论

**长时间稳定性 PASS**，满足 systemd 切换前置条件之一；未切换服务、未进入地面测试。
切换方案见 `docs/systemd_switch_plan_v4_20261023.md`（草案，待现场确认）。

## 2.10 systemd 切换窗口执行结果（2026-10-23 22:01-22:08，现场确认后执行）

现场确认：人员在场 ✓、急停/断电可立即执行 ✓、轮子离地 ✓、允许新增 unit ✓、窗口内仅 v4 控制 CAN ✓。

### 执行过程（脚本 `switch_window_v4.sh`，全自动 + 失败自动回滚）

| 尝试 | 结果 | 原因/处理 |
|---|---|---|
| 第 1 次 22:01 | **自动回滚** | hook 安装目标目录不存在，v4 ExecStart 缺文件 → 服务未启动；回滚删除 unit、清理进程 |
| 第 2 次 22:02 | **自动回滚** | hook 未加载 ROS 环境，v4 缺 `librosidl_typesupport_cpp.so`（status=127）；回滚成功 |
| 第 3 次 22:03 | **PASS** | hook 增加 `. /root/nav_ws/env.sh`；`StartLimit*` 移到 `[Unit]` 后正常 |

两次失败均**自动回滚成功**（unit 删除、进程清理、无残留），验证了回滚路径可用。

### 第 3 次窗口结果

- **dry-run（服务未启动）**：PASS（MANUAL、零速、/chassis/state 唯一发布者、/cmd_vel 0 发布者）
- **启动单元**：PASS（MANUAL、/chassis/state 1 发布者、/odom 1 发布者、/cmd_vel 0 发布者、CAN 控制者仅 v4）
- **轮子离地任务**：
  - FORWARD 0.5 m → **COMPLETED**，x 0 → 0.5116（+1.16 cm）
  - BACKWARD 0.5 m → **COMPLETED**，x 0.5116 → 0.0252（位移 0.4864，-1.36 cm）
  - RECTANGLE_LOOP 2.0 m（r=0.6）→ **COMPLETED**，x 0.0252 → 0.0577
- **急停审计**：`AUDIT RESULT: PASS=22 FAIL=0`（含 emergency_stop 可观测与锁存清除）
- **超时/TTL**：`REJECTION RESULT: PASS=8 FAIL=0`（零半径/超限拒绝、超时锁存、清除）
- **结束状态**：chassis MANUAL、零速；两个 unit **enabled + active**；nav/safety/grid/mission 已停止

### 安装后的单元与哈希

```text
sha256 /etc/systemd/system/laifei-sbus-emu.service             29a1680c2b38758826a6640c7d98b884770fd1e381fc5a73cd66d1c840b2ce67
sha256 /etc/systemd/system/laifei-chassis-v4.service           f1a439b552be88a00e0c4cb14b392f97441861d3d657c272b726c003cf304308
sha256 /root/chassis_ros2_nav_v4/scripts/gen_config_emu_and_run.sh e4eb840a577ae447448089ae92c1eb0b585a4b53e05a22feb330c70ff1cbb07a
```

### 切换后当前状态（22:08）

- `laifei-sbus-emu.service`：enabled，active（PID python3 sbus_emu）
- `laifei-chassis-v4.service`：enabled，active（PID RemoteControl_WheelPID_V2）
- `/chassis/state`：1 发布者，MANUAL，feedback_valid=true，can_healthy=true，零速，fault=no_motion_request
- `/odom`：1 发布者；`/cmd_vel`：0 发布者；`can0`：UP、ERROR-ACTIVE、bitrate 500000
- v3 备份保持完整，回滚命令保留（无 v3 systemd 单元）

### 未覆盖/残留

- 本次窗口未执行 `systemctl restart` 重启验证（建议后续单独做一次并核对零速/恢复）；
- sbus_emu “进程活着但不发帧”场景未覆盖（已确认接受该限制，BindsTo 只覆盖退出/失败）；
- 地面测试仍禁止。

## 2.11 systemd 运行期验证（restart / stop / BindsTo / 运动中重启，2026-10-23 22:11-22:13）

### 结果

| 测试 | 结果 | 证据 |
|---|---|---|
| `systemctl restart laifei-chassis-v4` | ✅ PASS | 新 PID 68346，active，MANUAL、零速、feedback/can healthy、`/cmd_vel` 0 发布者 |
| `systemctl stop laifei-chassis-v4` | ✅ PASS | unit inactive，v4 进程消失；日志 `Stopped safely.`、`Deactivated successfully` |
| stop 后再次 start | ✅ PASS | active，MANUAL、零速 |
| `systemctl stop laifei-sbus-emu`（BindsTo） | ✅ PASS | sbus inactive → **chassis 同时 inactive**，v4 进程消失（sbus 退出/失败时自动停车） |
| 恢复启动两个 unit | ✅ PASS | sbus=active、chassis=active、均 enabled，MANUAL 零速 |
| 运动中 `restart`（FORWARD 2.0 m 进行中） | ✅ PASS | 重启后新实例 MANUAL/零速、`motion_allowed=false`，mission ABORTED；无持续运动 |

### 说明

- v4 收到 SIGINT 后走 `controller.stopAll(true)` + 心跳，日志输出 `Stopped safely.`；
- 服务重启后 v4 内部里程计从 0 开始（odom 重置），若在任务中重启需要重新定位/重新下发目标；
- 全程 `can0` 错误计数保持 0；两个 unit 均保持 enabled，默认 MANUAL；
- 仍未做地面测试。

## 3.1 地面测试 G0（静态检查，2026-10-24 15:27-15:29）

设备重启后（RTC 不持久，已人工校时到 2026-10-24 15:27 CST），在**不使能自主模式、不发运动指令**条件下检查：

| 项目 | 结果 |
|---|---|
| systemd 自启动 | ✅ 重启后 `laifei-sbus-emu.service` 与 `laifei-chassis-v4.service` 自动 enabled+active |
| 进程 | ✅ 仅 sbus_emu + v4（无 wheel_speed_node / hardware_adapter / nav / safety） |
| `/chassis/state` | ✅ MANUAL、motion_allowed=false、linear_velocity=0、feedback_valid=true、can_healthy=true、fault=no_motion_request |
| `/odom` | ✅ 位置 (0,0,0)，无运动 |
| `/cmd_vel` | ✅ 0 发布者 |
| `can0` | ✅ UP、ERROR-ACTIVE、bitrate 500000、错误计数全 0 |
| 急停信号通路 | ✅ `/safety/emergency_stop=true` → `safe_motion_command.emergency_stop=true/enable=false/linear_x=0`；v4 保持 MANUAL，无运动 |
| 日志 | ✅ 无启动错误 |

### 发现的预期行为

- v4 在 **MANUAL 模式**下收到 estop 安全命令也会锁存 `SAFE_COMMAND_ESTOP`（`fault_reason` 可见）；
  清除方式为“使能一次自主模式”或重启服务；G0 已通过服务重启清除，状态恢复 `no_motion_request`。
- 因此地面测试中每次急停触发后，需要人工重新使能自主模式再继续。

### 待人工确认（G1 前）

- [ ] 物理急停按钮按下可切断/锁存（按下后确认、复位）
- [ ] 四轮着地、地面干燥平整、场地清空（≥3×3 m）、周围无人/无宠物/无障碍
- [ ] 人工轻推前进/后退无异响、卡滞、异常阻力（可同时采样轮速/odom）
- [ ] 电池/供电状态正常（电压/电量目视或仪表）
- [ ] 现场监护与远程 SSH 监护分工明确（一人持急停）

G0 期间**未执行任何运动**。

## 3.2 地面测试 G1：直线前进 0.3 m ×3（2026-10-24 15:50-15:53）

| 次 | 结果 | odom 位移 | 误差 |
|---|---|---|---|
| 1 | COMPLETED | 0.3180 m | +1.80 cm |
| 2 | COMPLETED | 0.3146 m | +1.46 cm |
| 3 | COMPLETED | 0.3232 m | +2.32 cm |

- 3/3 COMPLETED，地面直线前进成功；平均偏置约 +1.9 cm（+6%），比台架（+1.2 cm/0.5 m）略大，可能与地面轮胎打滑导致 odom 偏大有关；
- 结束后：两个 unit active、MANUAL、零速、`/cmd_vel` 0 发布者、`can0` 错误计数 0、无 journal 错误；
- 观察项：本次测试后 `/odom` y≈-0.337 m（此前可能有人工推车/移动，未作为直线偏差结论）；G2 将记录每轮 x/y/航向以评估跑偏。

## 3.3 方案 A 标定落地（2026-10-24 20:14）

### 背景数据

- 旧配置：`Pole_Pairs=10`、`Gear_Ratio=5.2`、`Wheel_Radius_m=0.10`、速度模式 speed；
- 单轮 CAN 测试：命令 `erpm=1560`，20 s 转 11 圈+240°（11.667 圈）→ 轮速 35.0 rpm → `K_eff≈44.5–45`；
- 旧配置 K=52 偏大约 15%，叠加轮径 0.10（实际 6 寸 0.0762）导致“odom 多读、实际偏慢”；
- 地面卷尺 1.0 m 指令（odom 0.98 m、物理 1.12 m）可由“比例误差 + 停车滑行约 0.25 m”解释。

### 落地配置（方案 A：固定极对数 10 + 6 寸轮，反推减速比）

```text
Pole_Pairs      = 10      （保持，符合铭牌）
Gear_Ratio      = 4.5     （K=45，实测 K_eff≈44.5–45）
Wheel_Radius_m  = 0.0762  （6 寸轮）
Track_Width_m   = 0.45    （暂未标定）
Wheel_Control_Mode = speed
```

- 备份：`/root/chassis_ros2_nav_v4/src/config.xml.bak_before_calibA_20261024`；
- 新 `config.xml` sha256：`f838c1da49b5b6b4b19876810cab87e8026841e383174fb1715848a8d4a86fb7`；
- 新 `config_current_mode.xml` sha256：`7cbad10af21e39cee51e961f1aae1dcb37a8f8716c9b1465ef182fab7c5072f2`；
- 服务重启后日志确认 `Pole pairs/gear ratio=10/4.5`、`Wheel control mode=speed`；
- 验证：MANUAL、零速、feedback/can healthy、`/cmd_vel` 0 发布者、CAN 错误 0；
- 目标轮速换算：0.12 m/s → 15.0 rpm；0.10 m/s → 12.5 rpm（journal 中 `target_left=-13` 与 0.10 m/s 对应）。

## 3.4 落地前全量台架回归（2026-10-24 20:42-21:00，轮子离地，全部 PASS）

### 接口与安全

| 项目 | 结果 |
|---|---|
| hardware checker（idle） | PASS=17 FAIL=0 WARN=1 |
| 跟踪态频率检查 | PASS=17 FAIL=0，motion_request 20.1 Hz |
| 急停审计 | PASS=22 FAIL=0 |
| TTL/拒绝测试（新配置） | PASS=8 FAIL=0（零半径、超限、超时锁存/清除） |
| unit restart/stop/BindsTo | PASS（停 sbus-emu 连带停 v4；恢复 MANUAL 零速） |

### 速度扫描（0.05/0.08/0.10/0.12 ×3，直接注入 SafeMotionCommand）

| 目标 | 3 次均值范围 | std | 峰峰值 | 左右轮相关 |
|---|---|---|---|---|
| 0.05 m/s | 0.0498–0.0500 | 0.0016–0.0022 | 0.0074–0.0103 | 约 0 |
| 0.08 m/s | 0.0799–0.0800 | 0.0029–0.0036 | 0.0142–0.0165 | 约 0 |
| 0.10 m/s | 0.0996–0.1003 | 0.0034–0.0038 | 0.0135–0.0171 | 约 0 |
| **0.12 m/s** | **0.1199–0.1200** | **0.0001** | **0.0004–0.0005** | 约 0 |

- 0.12 m/s 极稳定；无左右轮反相摆动；RMSE 级别波动远小于旧配置。

### 任务（台架）

- FORWARD 0.5 m ×3：全部 COMPLETED；
- BACKWARD 0.5 m ×3：全部 COMPLETED（其中一次 odom 采样出现 echo 竞争，x0=x1；随后独立 traced BACKWARD 复测正常）；
- RECTANGLE_LOOP 2.0 m（r=0.6） ×1：COMPLETED；
- traced BACKWARD 0.5 m 复测：odom 位移 **-0.4867 m**（误差 -1.3 cm），v_max 0.122 m/s，运动段平均 0.104 m/s（含加减速）。

### 稳定性与故障

- idle 5 min：v4 存活、RSS 恒为 20 876 kB、feedback/can 正常；
- 10 次 F/B 往复：**10/10 COMPLETED**，RSS 无增长；
- 反馈丢失注入：`LATCHED_FAULT / CHASSIS_FEEDBACK_LOST` → 注入结束后保持 → 关→开自主模式清除 → 命令恢复运动（linear_velocity≈0.097 m/s，odom 前进 0.86 m）；重启 unit 后恢复 MANUAL 零速。

### 其他

- binary 哈希不变（`c3d7674b…`），unit 文件不变；仅配置变更；
- 完整报告：`docs/pre_ground_regression_20261024.txt`。

## 3.5 地面两点标定（待执行）

- 目标：用 BACKWARD 1.0 m 与 2.0 m 两次卷尺测量解出 `physical = s×odom + c`；
- 验收：`s∈[0.95,1.05]`；`c` 记为停车滑行距离；
- 若超差：按 `Wheel_Radius_m` 或 `Gear_Ratio` 修正，重跑台架回归与两点标定（最多 2 轮）；
- 之后再做转弯/轮距标定、G3（F/B 0.5 m）、G4（矩形 2.0 m）。
