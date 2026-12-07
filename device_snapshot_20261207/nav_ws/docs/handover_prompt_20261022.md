# 交接提示词（可直接粘贴给接手的 Agent / 工程师）

> 生成时间：2026-10-22　设备：Horizon X5 / aarch64 / Ubuntu 22.04.5
> 工作区：`D:\AIview`（Windows），设备 IP `192.168.137.10`，ROS 2 Humble（精简版 + 官方 arm64 补充树）

## 0. 你的任务

接手“给四轮差速割草底盘接入 ROS 2 导航栈”的工作。目标：导航目标 → 安全层 →
真实底盘速度闭环；保留原底盘版本（V2.zip `releases/20260921_134951_frozen_ros2_app`），
不更换底盘新版本。C++ 底盘启动问题已由修复 `libc6-dev` CRT 对象解决；ROS 速度模式
和 `/odom` 有设备验证记录，但正式安全接口尚未闭合。现场地面测试仍需用户明确解除暂停。
请先阅读本文件与 `docs/acceptance_20261022.md`、
`docs/interface_matrix.md`、`config/interface_register.yaml` 再动手。

## 1. 访问方式

```powershell
ssh -i $env:USERPROFILE\.ssh\id_ed25519 root@192.168.137.10
```
设备无外网：需要新软件时在 Windows/WSL 下载，再用 scp 送到设备（用户明确要求这样做）。
Windows 侧 WSL 可用 TUNA 镜像下载 arm64 deb；设备上已装 dpkg 包与 gcc-11/gcc-12、cmake、gdb（gdb 依赖已补齐）。

## 2. 已验证的台架链路（历史记录；运行前核对当前设备版本）

```
navigation_scenario(栅格+目标) → navigation_node → safety_supervisor
        → /safety/safe_motion_command → hardware_adapter.py → /cmd_vel
        → wheel_speed_node.py (rclpy + can0 直控，驱动器速度模式)
        → /odom + /chassis/state 回馈导航/安全
```
2026-10-22 实测：1.5 m 目标，轮速实测 47.5–47.7 RPM（目标 48.0，≈0.5 m/s），
导航状态 `COMPLETED / goal_reached=true`，里程计 1.568 m（轮子离地）。
安全测试通过：急停→STOP:EMERGENCY_STOP；模式关闭→STOP:AUTONOMOUS_MODE_DISABLED；
适配器被杀→轮速节点 fresh=False 目标 0；底盘状态丢失→CHASSIS_STATE_HEARTBEAT_LOST。

## 3. 设备上的关键路径

| 内容 | 路径 |
|---|---|
| ROS 环境 | `/root/nav_ws/env.sh`（含 `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`，勿删） |
| 导航/安全/底盘包 | `/root/nav_ws/install/{navigation_interfaces,navigation_ros2,safety_supervisor,chassis_adapter}` |
| 导航配置 | `/root/nav_ws/install/navigation_ros2/share/navigation_ros2/config/navigation.yaml` |
| 接口注册表 | `/root/nav_ws/src/config/interface_register.yaml` |
| 接口检查器 | `/root/nav_ws/scripts/check_ros_interfaces.py` |
| 过渡节点 | `/root/wheel_speed_node.py`、`/root/nav_ws/scripts/hardware_adapter.py` |
| 感知骨架 | `/root/nav_ws/scripts/sensor_fusion_node.py`、`fake_radars.py` |
| 启动/停止 | `/root/ros2_bridge/start_nav_hardware_dry_run.sh`、`stop_nav.sh` |
| C++ 底盘补丁（未启用） | `/root/chassis_ros2_nav_v3/build/RemoteControl_WheelPID_V2` |
| 原厂底盘（回滚用） | `/root/chassis_ros2_app_20260921/` |
| 备份 | `/root/backup_20261021_nav/` |
| 官方 ROS 树 | `/opt/ros/humble_official`（194 个 arm64 deb 解压，rclcpp 16.0.21） |

## 4. 常用命令

```bash
# 安全启动（默认：手动模式 + 零速 + 无模拟目标；默认干跑，不发 /cmd_vel）
bash /root/ros2_bridge/start_nav_hardware_dry_run.sh
# dry-run 检查：确认无任务目标、无自主模式许可，并检查节点/安全状态
ros2 node list
ros2 topic echo --once /safety/status

# `--allow-cmd-vel`、使能自主模式和启动 demo mission 都是动力测试操作。
# 只有轮子离地、操作者在场且急停/断电可触达时才进入该步骤；当前未获现场确认。

# 只测轮速（不启导航）
python3 /root/wheel_speed_pid_test.py --all 10 --duration 3      # 10 RPM 保持
python3 /root/wheel_speed_pid_test.py --v 0.3 --duration 3       # 差速目标

# 接口校验
source /root/nav_ws/env.sh
python3 /root/nav_ws/scripts/check_ros_interfaces.py --mode bench --rate

# 停止 / 回滚
bash /root/ros2_bridge/stop_nav.sh
bash /root/ros2_bridge/start_chassis_ros2.sh   # 回原厂 ROS2 底盘模式
```

## 5. 已知问题与必须遵守的坑

1. ~~**C++ 启动期 dispatch 异常**~~ **已解决（2026-10-22）**：根因是 `libc6-dev` 的 8 个 CRT
   启动对象符号表被裁剪，修复官方 CRT 对象后 `dpkg -V libc6-dev` 通过；C++ 订阅、底盘程序启动、
   ROS 速度模式和 `/odom` 修正均有验证记录
   （前进后 odom x=+0.331 m）。**当前 C++ 链路剩余工作**：底盘发布 /chassis/state、
   服务名 /chassis/set_autonomous_mode + 兼容别名、按 navigation_interfaces 重新构建。
   精确根因（2026-10-22 18:20 复核）：`Scrt1.o`/`crt1.o`/`crti.o`/`crtn.o`/`gcrt1.o`/
   `grcrt1.o`/`rcrt1.o`/`libmcheck.a` 这 8 个 libc6-dev crt 对象被裁掉了符号表
   （`nm Scrt1.o` 无符号），链接时 `cannot find entry symbol _start`，本机编译程序入口点错误，
   才在启动期表现为 dispatch 伪错/死循环/随机崩溃。已用 libc6-dev 官方 crt 对象覆盖修复
   （`dpkg -V libc6-dev` 通过），备份 `/root/backup_20261021_nav/crt_corrupt_20261022.tar.gz`。
   原排查记录（供参考）：
   设备上编译的任何 C++ 订阅程序在 main() 之前（静态初始化阶段）抛
   `Cannot dispatch std::unique_ptr<...> message to rclcpp::SerializedMessage`；
   backtrace 指向 `AnySubscriptionCallback<Twist>::dispatch_intra_process` 变体 #19。
   已排除：精简 ROS 树（官方 16.0.21 同样复现）、gcc-11/12、-O0/-O2/-O3、非 PIE、
   显式 std::function 回调、use_intra_process_comms(false)。
   当前仍待完成的是 `SafeMotionCommand` 直连、C++ `/chassis/state`、服务名对齐及移除可绕过的
   公共 `/cmd_vel` 入口；不能因启动问题解决就认定正式安全接入完成。
2. **FastDDS 共享内存不稳**：会导致 /cmd_vel 偶发接收不到（现象：电机只响或完全不动）。
   环境已固定 `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`，不要移除；新启动脚本要 source env.sh。
3. **空闲保持力矩**：目标为 0 时若继续速度模式会持续通电嗡嗡响；速度节点已做 0.5 s 后释放
   （0x01 零电流），改写节点时保留此逻辑。
4. **极低速静摩擦**：<5 RPM 可能起不来；速度节点有 200 ms 起步电流 kick（与 C++ 底盘逻辑一致）。
5. **导航时序余量**：设备上偶发 `LOCALIZATION_FEEDBACK_STALE`；当前配置
   `odom_max_age_s=1.50`、`grid_max_age_s=4.0`（台架权宜值，正式链路需复测或降负载）。
6. **方向约定**：物理前进 = 逻辑负转速；erpm = 逻辑RPM × Pole_Pairs(10) × Gear_Ratio(5.2) × Dir。
   轮子几何当前复位为 `Wheel_Radius_m=0.10`、`Track_Width_m=0.45`；
   用户提到过另一套更小轮子（80 mm/0.52 m）但要求已重置，改动前务必与用户确认。
7. **轮子编号**（与 config 一致）：物理左前=CAN ID 2、左后=1、右前=4、右后=3；
   Dir：FL=-1、RL=-1、FR=-1、RR=+1。
8. **不要替换底盘版本**，旧部署 `/root/chassis_ros2_app_20260921` 保留可回滚。
9. 设备无遥控接收机：C++ 底盘需要 `/root/ros2_bridge/sbus_emu.py` 注入中性 SBUS 帧。

## 6. 安全约束（用户明确要求）

- 只做台架/轮子离地测试；**不做落地（地面）实验**，除非用户明确解除该限制。
- 电机动作前确认轮子离地；测试时用户在场可断电。
- 不擅自改导航算法；接口改动必须先改 `interface_register.yaml` 并跑检查器。
- 设备无外网，所有下载在 Windows/WSL 完成再 scp。

## 7. 下一步优先级

1. 完成 demo mission 的本机收尾修正部署核对：最终完成/中止停车、等待自主模式服务结果、
   默认 dry-run 不启动 CAN 速度节点；本机修改尚未部署到设备。
2. 底盘发布 `/chassis/state`、服务名对齐、按 `navigation_interfaces` 重新构建，并让底盘直接消费
   `SafeMotionCommand`；取消公共 `/cmd_vel` 可绕过入口。
3. 用 `check_ros_interfaces.py --mode hardware` 建立正式链路门禁；补齐 300 ms 指令超时、
   急停、CAN 断链、模式丢失的 C++ 侧完整故障锁存。当前启动/停机脚本与适配器已做第一批
   安全加固；设备部署版本需核对（见 `docs/safe_startup_policy.md`）。
4. 用户现场确认轮子离地、急停可触达且人在场后，先做 0.5 m 前进，再做 0.5 m 后退，逐项核对
   方向、里程计符号、停车和反馈；通过后再跑低速圆角矩形。
5. 真实传感器接入：4 路毫米波雷达（can1 预留）、双目相机；按 `config/sensors.yaml` 标定位姿，
   启用 `launch/sensors_tf.launch.py`，用 `sensor_fusion_node.py` 出栅格。
6. 地面运行和主动避障另设阶段；当前不做地面测试，也不要求先实现主动绕障。

## 8. 工作区文件（Windows `D:\AIview`）

- `newest/ros2_navigation_workspace_20260923/`：导航栈源码、docs、config、launch、检查器
- `newest/chassis_ros2_nav_patch/`：底盘可调速 C++ 补丁（config.xml/main.cpp/CMakeLists）
- `tools/wheel_speed_node.py`、`tools/hardware_adapter.py`、`tools/sensor_fusion_node.py`、
  `tools/fake_radars.py`、`tools/wheel_speed_pid_test.py`
- 历史：`tmp/V2_zip_20261021/`（V2 原始包解压）、`tmp/ros_humble_arm64_debs/`（官方 deb 缓存）

## 9. 2026-10-22 晚更新：台架 M1-M3 已通过

- 本机修正已部署，设备哈希一致；dry-run 验收通过（无 CAN 节点、无 /cmd_vel、自主模式关闭、
  无 odom 拒绝启动、停机无残留）。
- 新增 `demo_mission_manager`（FORWARD/BACKWARD/RECTANGLE_LOOP/STOP，`/demo_mission/start|stop`、
  `/demo_mission/status`），并在导航节点新增无网格的 `/navigation/goal_straight`、
  `/navigation/goal_arc`、`/navigation/goal_reverse`（直边/圆角/后退不再依赖栅格规划）。
- 台架实测（轮子离地）：FORWARD 0.5 m → +0.5033 m；BACKWARD 0.5 m → -0.5014 m；
  矩形 2.0 m（r=0.6、step=0.4）→ 一圈 COMPLETED，闭合误差 5.2 cm、最大偏离 6.3 cm、
  终航向误差 4.2°。
- 仍未做：地面运行、主动避障；正式接地前必须完成底盘直接消费 `SafeMotionCommand`、
  C++ 底盘 `/chassis/state`、独立急停/失联保护等验收。

## 10. 2026-10-23：C++ 安全出口 v4 台架验收

- `/root/chassis_ros2_nav_v4`：C++ 底盘直接订阅 `/safety/safe_motion_command`，进程内校验
  sequence/TTL(steady_clock)/enable/stop/estop/限幅/零半径旋转，发布 `/chassis/state`，
  提供 `/chassis/set_autonomous_mode`（兼容 `/set_autonomous_mode`）；旧 `/cmd_vel` 默认关闭。
- v3 保留、未切换默认服务；v4 台架链路不启动 Python wheel_speed_node/hardware_adapter。
- 轮子离地 0.12 m/s：FORWARD 0.5 → 0.5148 m，BACKWARD 0.5 → -0.4882 m，矩形 2.0 m → COMPLETED（闭合 6.4 cm）。
- 故障：急停/安全层被杀/CAN 断 均锁存停车；杀导航节点→请求 TTL 停车；
  **断 eth0 不停车**（本地节点走 loopback）→ 若要“断网停车”需增加远程心跳/独立看门狗判据。
- 未完成：v4 默认服务切换、kick 30/60/120 对照、0.10 m/s 低速抖动复测、eth0 链路抖动排查。

## 11. 2026-10-23 晚：speed 模式低速验证与反馈丢失测试

- 确认并冻结 v4 `Wheel_Control_Mode=speed`；current 模式（软件电流环）实测约 2 倍目标速度、
  大幅振荡（0.05-0.12 均不稳），另立专项排查，不纳入落地路径；kick 对照在 speed 模式不适用。
- speed 模式低速扫描 3 次重复：0.05-0.12 m/s 稳态均值误差 <1%，0.12 m/s 波动最小（std 0.0002 m/s），
  0.10 m/s 仍有小纹波；任务级 12/12 COMPLETED，到位误差 ≤1.3 cm（1 次 5.7 cm 异常）。
- 反馈丢失注入（仅测试参数 `--inject-feedback-loss-after-s/-duration-s`）：
  同一控制周期内 `CHASSIS_FEEDBACK_LOST` 锁存；注入结束后保持；关→开自主模式清除；
  命令恢复后重新运动；测试参数不得进入默认启动。
- `/chassis/state` 速度符号已改为 ROS 约定（前进 +、左转 +）。
- 下一步：`check_ros_interfaces.py --mode hardware`、v4 连续运行稳定性、systemd 切换评估
  （切换前仍需完成反馈测试复验、回滚命令/哈希记录、现场断电保障）；current 环路专项另行安排。

## 12. 2026-10-23 晚：hardware 模式接口检查全绿

- v4 + nav + safety 链路（不启动 grid/mission、chassis MANUAL、无运动）完成接口检查：
  idle `PASS=17 FAIL=0 WARN=1`，审计 `PASS=22 FAIL=0`，跟踪态频率 `PASS=17 FAIL=0`（motion_request 20.4Hz），
  安全校验 `PASS=8 FAIL=0`；
- 覆盖：safe cmd 唯一出口/频率/sequence/ttl、chassis state 唯一发布者/字段/频率、服务（含旧别名）、
  /cmd_vel 0 发布者、零半径+超限拒绝（odom 位移 0）、超时锁存与清除、急停可观测、v3 inactive、无残留进程；
- 纵深防御：v4 配置上限收紧为 0.15 m/s / 0.30 rad/s（高于安全层 0.12/0.20）；
- 版本哈希已记录于 acceptance §2.8；未切换 systemd 默认服务。
- 下一步：v4 长时间空载/往复稳定性 → 生成 systemd 切换方案 → 现场确认后切换 → 切换后 dry-run → 离地复测。

## 13. 2026-10-23 晚：v4 长时间稳定性 PASS

- 全自动脚本 `stability_run.sh`：idle 10 min（10 次采样）+ 往复 20 次 FORWARD/BACKWARD 0.5 m @0.12；
- 结果：idle PASS（RSS 20 896 kB 恒定、无漂移、反馈/CAN 正常）、20/20 COMPLETED、v4 无异常退出；
- CAN 错误计数全 0，测试期间无新 eth0 掉链，结束后进程 CLEAN；默认服务仍 inactive；
- 当前已满足切换前置：hardware 检查全绿 + 长时间稳定性 PASS；仍缺 v3 服务备份与现场确认，
  切换方案草案见 `docs/systemd_switch_plan_v4_20261023.md`。

## 14. 2026-10-23 晚：systemd 切换备份与依赖核对（未切换）

- **重要发现**：设备上不存在 `laifei-wheel-controller.service` 或任何 laifei/chassis/wheel systemd 单元；
  `is-active=inactive` 是因为 unit 不存在（`systemctl cat` 报 No files found）；
  v3 一直由手动脚本 `start_chassis_ros2.sh` 启动，无开机自启（rc.local/crontab 也无）。
- 备份完成：`/root/backup_systemd_switch_20261023_2139`（66 文件 sha256；v3 app md5 `59c21bb4…`、
  v3 补丁构建 md5 `829052eb…`、v4 binary sha256 `c3d7674b…`），清单见 `docs/v3_backup_manifest_20261023.txt`。
- 依赖核对：can0 初始化 → sbus_emu（PTY）→ config_emu → v4 → nav/safety → grid → mission；
  冲突风险：CAN 只能一个控制者（v3/v4/Python 速度节点不可同时运行）；v3 脚本会自动使能自主模式。
- 切换方案已更正为“新增 v4 两个 systemd 单元（sbus-emu + chassis-v4）”，回滚=移除单元并回手动 v3；
  本次未执行任何 enable/start/stop/daemon-reload/ip link set，未启动电机。
- 前置条件：hardware 检查 ✓、稳定性 ✓、备份 ✓、依赖核对 ✓；剩余：现场窗口确认 + 切换后 dry-run/离地复测。

## 15. 2026-10-23 22:08：systemd 切换完成（PASS）

- 新默认：`laifei-sbus-emu.service` + `laifei-chassis-v4.service`（均 enabled+active），v4 为默认底盘驱动；
- 切换脚本 `switch_window_v4.sh` 全自动执行；前两次尝试因 hook 安装路径/ROS 环境问题失败并**自动回滚成功**，
  第三次 PASS；
- 窗口内验证：dry-run PASS、MANUAL/唯一发布者、F/B/R 离地 COMPLETED、急停审计 PASS=22、超时 PASS=8、结束 MANUAL 零速；
- 单元哈希：sbus `29a1680c…`、chassis `f1a439b5…`、hook `e4eb840a…`；
- 回滚：备份 `/root/backup_systemd_switch_20261023_2139` + 手动 `start_chassis_ros2.sh`（v3 无 systemd 单元）；
- 剩余：restart 验证、sbus 卡死场景（已接受限制）、地面测试仍禁止。

## 16. 2026-10-23 22:13：systemd 运行期验证 PASS

- restart/stop/start 均正常；stop 时日志 `Stopped safely.`（零速 + 心跳后退出）；
- `BindsTo` 生效：停 `laifei-sbus-emu` 会同时停 `laifei-chassis-v4`（sbus 退出/失败场景自动停车）；
- 运动中 restart：新实例 MANUAL 零速，mission ABORTED，无持续运动；
- 注意：v4 重启后 odom 归零，任务中重启需重新定位；
- 两个 unit 当前 enabled+active，默认 MANUAL；地面测试仍未开始。

## 17. 2026-10-24 21:00：方案 A 标定落地 + 落地前全量台架回归

- 配置：`Pole_Pairs=10`、`Gear_Ratio=4.5`、`Wheel_Radius_m=0.0762`（K_eff=45，实测 44.5–45）；
  备份 `config.xml.bak_before_calibA_20261024`，新 config sha256 `f838c1da…`；
- 台架回归全部 PASS：checker 17/0/1（跟踪态 20.1Hz）、audit 22/0、拒绝/TTL 8/0、
  0.12 m/s 扫描 std 0.0001、F/B×3 + 矩形全部 COMPLETED、idle 5min RSS 恒定 + 10/10 往复、
  反馈注入锁存/清除/恢复、unit restart/BindsTo 正常；
- 待执行：地面两点标定（BACKWARD 1.0/2.0 m 卷尺）→ 转弯/轮距标定 → G3/G4；
- 注意：停车滑行约 0.2–0.25 m 仍存在，地面终点测量会包含这段；
- 二进制/unit 未变，仅配置变更；v3 备份与回滚保持。
