# 基于 micro-ROS 的差速移动机器人（端到端自主导航）

<p align="center">
  <img src="https://img.shields.io/badge/License-MIT-green" alt="License">
  <img src="https://img.shields.io/badge/ROS%202-Humble-22314e" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/MCU-ESP32-00979d" alt="ESP32">
  <img src="https://img.shields.io/badge/Build-PlatformIO-f5822c" alt="PlatformIO">
  <img src="https://img.shields.io/badge/Comm-micro--ROS-cf2534" alt="micro-ROS">
</p>

一个从 **ESP32 底层固件** 到 **ROS 2 上层自主导航** 的端到端移动机器人系统。ESP32 通过 micro-ROS 经 WiFi/UDP 直接接入 ROS 2 网络，执行差速运动学逆解与双轮 PI 闭环并发布里程计；上位机基于 URDF/TF、YDLidar 与 Nav2 完成室内地图定位与自主导航。

> 一句话：让一块 20 元级的 ESP32 成为 ROS 2 网络里的一等公民节点，无需串口桥接、无需上位机转发。

---

## ✨ 特性

- **双核实时架构**：ESP32 双核 + FreeRTOS 任务隔离，Core 0 跑事件驱动的 micro-ROS 通信、Core 1 跑 100 Hz 严格周期轮速闭环，仅通过单一共享变量解耦，网络抖动不传导为电机抖动。
- **一等公民节点**：micro-ROS（rclc）订阅 `/cmd_vel`、定时发布 `/odom`（best_effort QoS），并完成 rmw 时钟同步，无需串口桥接。
- **完整控制链路**：差速运动学逆解 → PCNT 硬件正交解码测速 → PI 闭环（含积分限幅抗饱和）→ MCPWM 驱动双电机。
- **端内里程计**：差速模型位姿积分（yaw 归一化），供 Nav2/AMCL 定位链路使用。
- **Nav2 全栈导航**：URDF/TF + odom2tf + YDLidar + AMCL 定位 + BT Navigator，完成室内地图自主导航。

---

## 🏗 系统架构

```mermaid
flowchart LR
    subgraph PC["ROS 2 主机（PC / Ubuntu）"]
        NAV["Nav2 / teleop_twist_keyboard"]
        AGENT["micro-ros-agent<br/>(UDP :8888)"]
        LIDAR["YDLidar 驱动"]
    end

    subgraph ESP["ESP32（240 MHz 双核）"]
        C0["Core 0 · micro-ROS 通信<br/>订阅 /cmd_vel · 发布 /odom"]
        C1["Core 1 · 100 Hz 轮速闭环<br/>PCNT 编码器 + PI + MCPWM"]
    end

    MOTOR["双直流电机 ×2"]

    NAV -->|"/cmd_vel (Twist)"| AGENT
    AGENT <-->|"WiFi / UDP"| C0
    C0 -->|"目标轮速"| C1
    C1 -->|"PWM"| MOTOR
    MOTOR -->|"PCNT 正交解码反馈"| C1
    C0 -.->|"/odom (Odometry)"| AGENT
    LIDAR -->|"/scan (LaserScan)"| NAV
```

---

## 📦 硬件清单

| 部件 | 参数 |
|---|---|
| 主控 | ESP32（240 MHz 双核，内置 WiFi） |
| 电机 | 双直流减速电机 ×2（自带霍尔编码器，减速比 1:45） |
| 编码器 | 11 线四倍频 = 44 脉冲/圈（PCNT 硬件正交解码） |
| 底盘 | 轮径 65 mm，轮距 150 mm |
| 传感器 | YDLidar 激光雷达 |

---

## 📁 目录结构

```
www_robot/
├── firmware/                    ESP32 固件（PlatformIO + micro-ROS）
│   ├── src/main.cpp             双核任务、运动学逆解、里程计发布
│   ├── lib/
│   │   ├── Kinematics/          运动学正/逆解、ticks→线速度换算
│   │   └── PidController/       PI 控制器（限幅 / 抗积分饱和）
│   ├── tools/                   构建修复脚本
│   └── platformio.ini
├── ros2_ws/                     ROS 2 Humble 工作空间
│   └── src/
│       ├── www_description/     URDF 建模（TF 树）
│       ├── www_bringup/         launch 编排 + odom2tf 节点
│       ├── www_navigation2/     Nav2 参数 + 地图
│       └── ...                  （第三方子模块）
├── .gitmodules
└── README.md
```

---

## 🚀 快速开始

### 1. 拉取仓库（含子模块）

```bash
git clone https://github.com/Www050505/www_robot.git
cd www_robot
git submodule update --init --recursive
```

### 2. 编译烧录固件（`firmware/`）

```bash
cd firmware
# 修改 src/main.cpp 中的 WiFi SSID/密码 与 agent_ip（运行 agent 的 PC 的 IP）
pio run -t upload
pio device monitor -b 115200
```

### 3. 启动上位机（`ros2_ws/`，Ubuntu + ROS 2 Humble）

```bash
sudo apt install ros-humble-micro-ros-agent   # 安装 agent
cd ros2_ws
colcon build
source install/setup.bash
ros2 launch www_bringup bringup.launch.py    # micro-ros-agent + 雷达 + odom2tf
```

### 4. 启动导航

```bash
ros2 launch www_navigation2 navigation2.launch.py
# RViz 里用 2D Pose Estimate 定位，再用 Nav2 Goal 下发目标点
```

---

## ⚙ 关键控制参数

| 项目 | 数值 |
|---|---|
| 控制频率 | 100 Hz（Core 1，10 ms 周期） |
| PI 参数 | Kp = 0.625，Ki = 0.125，Kd = 0（编码器量化噪声取舍） |
| 输出限幅 | ±100（PWM 占空比 %） |
| 积分限幅 | ±2500（抗积分饱和） |
| 编码器分辨率 | 0.1031 mm/pulse（44 脉冲/圈 × 1:45 减速比，轮径 65 mm） |
| 通信 | micro-ROS UDP transport，agent 端口 8888 |
| 里程计 | 端内积分并发布 `/odom`（best_effort），odom2tf 转为 TF |
| AMCL | likelihood_field + DifferentialMotionModel，粒子 500–2000，max_beams = 60 |

---

## 🔗 第三方依赖（子模块）

| 子模块 | 来源 | 用途 |
|---|---|---|
| micro-ROS-Agent | [micro-ROS](https://github.com/micro-ROS/micro-ROS-Agent) | 端-主机通信代理 |
| micro_ros_msgs | [micro-ROS](https://github.com/micro-ROS/micro_ros_msgs) | 消息定义 |
| ros_serial2wifi | [fishros](https://github.com/fishros/ros_serial2wifi) | 雷达串口 WiFi 透传 |
| ydlidar_ros2 | [fishros](https://github.com/fishros/ydlidar_ros2) | YDLidar 驱动 |

## 🙏 致谢

- [micro_ros_platformio](https://github.com/micro-ROS/micro_ros_platformio) — micro-ROS 的 PlatformIO 适配
- [fishros/Esp32McpwmMotor](https://github.com/fishros/Esp32McpwmMotor)、[fishros/Esp32PcntEncoder](https://github.com/fishros/Esp32PcntEncoder) — 电机与编码器驱动
- [鱼香ROS](https://www.fishros.com/) — 运动学与 PID 实现参考

## 📄 License

本项目 [MIT](LICENSE) © 2026 Www050505；第三方子模块遵循各自许可协议。
