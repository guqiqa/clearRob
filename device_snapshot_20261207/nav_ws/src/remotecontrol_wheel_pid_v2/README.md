# 遥控器控制四轮小车程序

本目录为四轮差速小车控制程序，适合提交到公司代码库。代码已按“主控程序、里程计、网页控制、调试工具、配置文件”整理，并在关键模块处标注功能。

## 1. 功能概览

- **遥控器 SBUS 输入**：读取油门、转向、割草电机、档位开关等通道。
- **CAN 电机控制**：通过 SocketCAN 控制四个行走轮电机和割草电机。
- **轮速闭环 PID**：支持电流模式/速度模式，包含起步补偿、堵转检测、超速保护。
- **差速运动控制**：支持前进、后退、弧线转弯、原地旋转。
- **IMU 航向保持**：直行时可使用 IMU 做航向修正。
- **可选 ament 打包**：可以放入 ROS2 工作区由 `colcon` 编译，但当前版本不订阅 `cmd_vel`，也不发布 ROS2 `odom`、`joint_states` 或 TF。
- **手机网页控制**：`app_web_control.py` 提供 HTTP 网页，向主程序发送 UDP 控制指令。
- **安全保护**：SBUS/APP/ROS2 超时停车、急停、方向切换等待、速度反馈超时保护。

## 2. 文件说明

| 文件 | 功能 |
| --- | --- |
| `main.cpp` | 主控制程序：配置读取、SBUS、CAN、APP/ROS2 输入融合、电机控制、安全状态机 |
| `odometry.h` / `odometry.cpp` | 四轮差速里程计计算，输出位置、航向、线速度、角速度 |
| `config.xml` | 设备端口、电机 ID、控制参数、限流/限速、安全阈值 |
| `app_web_control.py` | 手机网页控制服务，HTTP 8080 + UDP 8091 |
| `sbus_monitor.cpp` | SBUS 通道检测工具，用于确认遥控器通道映射 |
| `CMakeLists.txt` / `package.xml` | 独立 CMake 构建，以及可选的 ROS2/ament 打包配置 |
| `SPEED_PROFILES.md` | 不同速度配置说明 |
| `set_xml_param.py` | 安全修改/添加 XML 参数的调参工具，自动备份并兼容常见中文编码 |
| `show_tune_params.py` | 查看当前配置中关键调参参数 |
| `底盘驱动与调参说明书.md` | 底盘驱动原理、参数范围、调参流程和可复制命令 |

## 2.1 仓库目录规范

提交到代码仓库时，根目录只保留源码、配置、构建文件、调试工具和说明文档：

```text
remotecontrol_wheel_pid_v2/
├── main.cpp                         # 主控程序
├── odometry.cpp / odometry.h        # 四轮差速里程计
├── app_web_control.py               # 手机网页控制
├── sbus_monitor.cpp                 # SBUS 通道检测工具
├── set_xml_param.py                 # XML 调参工具
├── show_tune_params.py              # 参数查看工具
├── config.xml                       # 设备配置基线，部署前请按设备修改
├── CMakeLists.txt / package.xml     # ROS2 构建文件
├── README.md
├── SPEED_PROFILES.md
├── 底盘驱动与调参说明书.md
├── .gitignore
└── archive/                         # 本地归档，不作为常规提交内容
    ├── history/                     # 历史源码、配置和二进制备份
    ├── runtime/                     # 运行日志、CSV 和本地可执行文件
    └── build-artifacts/             # build/install/log 构建产物
```

`archive/` 是为了保留现场历史而设置的本地归档目录，已被 `.gitignore` 排除。正式仓库不应提交历史备份、运行日志、里程计 CSV、编译产物和本地二进制文件。

本仓库当前根目录的 `main.cpp` 来自 `best_versions` 中已确认的 `BEST_arc_exit_smooth_20260813_152520` 版本，作为 CMake 的正式编译入口。若设备实际运行的是其他版本，应在提交前明确版本号并更新本文档。

## 3. 构建

在 ROS2 环境中可作为 ament 包编译：

```bash
colcon build --packages-select remotecontrol_wheel_pid_v2
source install/setup.bash
```

单独使用 CMake 时：

```bash
cmake -S . -B build
cmake --build build -j
./build/RemoteControl_WheelPID_V2 ./config.xml
```

## 4. 运行

```bash
ros2 run remotecontrol_wheel_pid_v2 RemoteControl_WheelPID_V2 /path/to/config.xml
```

如果不传配置文件，程序默认读取当前目录下的 `config.xml`。

注意：上述 `ros2 run` 只是通过 ament 查找并启动可执行文件；当前程序本身没有ROS2话题接口。

上车前可先只检查配置，不打开串口、CAN或IMU：

```bash
./build/RemoteControl_WheelPID_V2 --check-config ./config.xml
```

## 5. 手机网页控制

先启动主控程序，再启动网页控制服务：

```bash
python3 app_web_control.py
```

浏览器访问：

```text
http://小车IP:8080
```

网页控制通过 UDP `127.0.0.1:8091` 发送到 C++ 主程序；网页断开或息屏后会自动发送停车。

## 6. 遥控器通道确认

```bash
g++ -std=c++17 -O2 sbus_monitor.cpp -o sbus_monitor
./sbus_monitor /dev/ttyS1
```

逐个拨动遥控器摇杆/开关，记录变化的 `CH1..CH18`，再填写到 `config.xml` 中的：

- `Throttle_Channel`：油门
- `Steering_Channel`：转向
- `Mower_Channel`：割草开关
- `Gear_Channel`：三档速度开关

## 6.1 割草电机速度与电流

割草电机支持两种模式：

- `Mower_Control_Mode=current`：发送 `Cut_Speed` 电流值，单位为 10 mA/count；
- `Mower_Control_Mode=speed`：发送 `Mower_Speed_RPM` 机械 RPM 目标，内部按
  `Mower_Speed_Erpm_Per_RPM` 换算为驱动器 eRPM，并使用
  `Mower_Speed_Max_Current` 作为闭环限流。

当前配置示例：

```xml
<Mower_Control_Mode>speed</Mower_Control_Mode>
<Mower_Speed_RPM>1</Mower_Speed_RPM>
<Mower_Speed_Erpm_Per_RPM>10</Mower_Speed_Erpm_Per_RPM>
<Mower_Speed_Accel_RPM_s>30</Mower_Speed_Accel_RPM_s>
<Mower_Speed_Decel_RPM_s>60</Mower_Speed_Decel_RPM_s>
<Mower_Speed_Max_Current>800</Mower_Speed_Max_Current>
```

例如修改为机械 10 RPM：

```bash
python3 set_xml_param.py config.xml Mower_Speed_RPM 10
```

修改配置后必须重新启动主控服务；`Cut_Speed` 仅在 `current` 模式下生效。

## 7. 提交公司代码库建议

建议提交以下源码文件：

- `main.cpp`
- `odometry.h`
- `odometry.cpp`
- `config.xml`
- `app_web_control.py`
- `sbus_monitor.cpp`
- `CMakeLists.txt`
- `package.xml`
- `README.md`
- `SPEED_PROFILES.md`
- `.gitignore`

不要提交 `archive/`、`build/`、`install/`、`log/`、运行生成的 `.csv` 日志和本地可执行文件。仓库中只提交当前确认过的正式源码和配置。

## 8. 提交前检查

```bash
git status --short
git diff --check
python3 -m py_compile app_web_control.py set_xml_param.py show_tune_params.py
```

确认 `config.xml` 中的设备端口、CAN ID、轮径、轮距、减速比和电机方向均为目标设备配置后再部署。
