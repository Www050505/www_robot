# 基于 micro-ROS 的差速移动机器人（端到端自主导航）

一个从 **ESP32 底层固件** 到 **ROS 2 上层自主导航** 的端到端移动机器人系统。ESP32 通过 micro-ROS 经 WiFi/UDP 直接接入 ROS 2 网络，执行差速运动学逆解与双轮 PI 闭环并发布里程计；上位机基于 URDF/TF、YDLidar 与 Nav2 完成室内地图定位与自主导航。

> 一句话：让一块 20 元级的 ESP32 成为 ROS 2 网络里的一等公民节点，无需串口桥接、无需上位机转发。

---

## 系统架构

```
        ┌───────────────────────────────────────────────┐
        │            ROS 2 主机（PC / Ubuntu）            │
        │   Nav2 / AMCL / YDLidar  →  /cmd_vel  ←  /odom │
        └───────────────────────┬───────────────────────┘
                                │ UDP :8888（micro-ros-agent）
                     ┌──────────▼──────────┐
                     │   WiFi               │
   ┌─────────────────▼──────────────────────▼──────────────┐
   │                      ESP32（240MHz 双核）               │
   │   Core 0：micro-ROS 通信（订阅 /cmd_vel，发布 /odom）     │
   │   Core 1：100Hz 轮速闭环（PCNT 编码器 + PI + MCPWM）     │
   └────────────────────────────────────────────────────────┘
```

---

## 目录结构

```
www_robot/
├── firmware/        # ESP32 固件（PlatformIO + micro-ROS）
│   ├── src/main.cpp       双核任务、运动学逆解、里程计发布
│   └── lib/               Kinematics / PidController
├── ros2_ws/         # ROS 2 Humble 工作空间
│   └── src/
│       ├── www_description/     URDF 建模（TF 树）
│       ├── www_bringup/         launch 编排 + odom2tf 节点
│       ├── www_navigation2/     Nav2 参数 + 地图
│       └── （第三方子模块，见下）
└── README.md
```

---

## 硬件清单

| 部件 | 参数 |
|---|---|
| 主控 | ESP32（240MHz 双核，内置 WiFi） |
| 电机 | 双直流减速电机 ×2（自带霍尔编码器，减速比 1:45） |
| 编码器 | 11 线四倍频 = 44 脉冲/圈（PCNT 硬件正交解码） |
| 底盘 | 轮径 65 mm，轮距 150 mm |
| 传感器 | YDLidar 激光雷达 |

---

## 快速开始

### 1. 拉取仓库（含子模块）

```bash
git clone https://github.com/Www050505/www_robot.git
cd www_robot
git submodule update --init --recursive
```

### 2. 编译烧录固件（`firmware/`）

```bash
cd firmware
# 修改 src/main.cpp 中的 WiFi SSID/密码 与 agent_ip
pio run -t upload
pio device monitor -b 115200
```

### 3. 启动上位机（`ros2_ws/`，Ubuntu + ROS 2 Humble）

```bash
cd ros2_ws
colcon build
source install/setup.bash
ros2 launch www_bringup bringup.launch.py   # micro-ros-agent + 雷达 + odom2tf
```

### 4. 启动导航

```bash
ros2 launch www_navigation2 navigation2.launch.py
# RViz 里用 2D Pose Estimate 定位，再用 Nav2 Goal 下发目标点
```

---

## 关键控制参数

- 控制频率 100 Hz；PI：Kp=0.625、Ki=0.125、Kd=0（编码器量化噪声取舍）
- 里程计在端内积分并发布 `/odom`（best_effort），`odom2tf` 节点转为 TF
- AMCL：likelihood_field + DifferentialMotionModel，粒子 500–2000，max_beams=60

---

## 第三方依赖（子模块）

| 子模块 | 来源 | 用途 |
|---|---|---|
| micro-ROS-Agent | micro-ROS | 端-主机通信代理 |
| micro_ros_msgs | micro-ROS | 消息定义 |
| ros_serial2wifi | fishros | 雷达串口 WiFi 透传 |
| ydlidar_ros2 | fishros | YDLidar 驱动 |

## License

本项目 MIT；第三方子模块遵循各自许可协议。
