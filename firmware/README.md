# ESP32 双轮差速小车 · micro-ROS 运动控制

基于 **ESP32 + micro-ROS** 的差速驱动移动机器人。ESP32 通过 WiFi/UDP 接入 ROS 2 网络，订阅 `geometry_msgs/Twist` 速度指令，经运动学逆解与串级 PID 闭环，驱动双直流电机并读取编码器反馈，实现与标准 ROS 2 生态的无线协同控制。

> 目标：让一块 20 元级的 ESP32 成为 ROS 2 网络中的一等公民节点，无需上位机转发、无需串口桥接。

---

## 1. 系统架构

```
        ┌───────────────────────────────────────────────┐
        │            ROS 2 主机（PC / Ubuntu）            │
        │   nav2 / teleop_twist_keyboard  →  /cmd_vel   │
        └───────────────────────┬───────────────────────┘
                                │ UDP :8888
                     ┌──────────▼──────────┐
                     │  micro-ros-agent    │
                     └──────────┬──────────┘
                                │ WiFi
   ┌────────────────────────────▼────────────────────────────┐
   │                      ESP32 (240MHz 双核)                 │
   │                                                          │
   │  ┌─── Core 0 ──────────────────────────────────────┐     │
   │  │ micro-ROS 通信任务                               │     │
   │  │  UDP transport → rclc node "esp32_car"          │     │
   │  │  rclc_executor.spin_some()  →  twist_callback() │     │
   │  │  逆解：(v, ω) → (v_left, v_right) mm/s          │     │
   │  └───────────────────┬─────────────────────────────┘     │
   │                      │ 共享：PID 目标值（唯一跨核接口）    │
   │  ┌───────────────────▼─────────────────────────────┐     │
   │  │ Core 1 · 100Hz 轮速闭环                          │     │
   │  │  PCNT 硬件正交解码 → ticks → 实测线速度(mm/s)    │     │
   │  │  PID(目标 − 实测) → PWM(-100~100) → MCPWM       │     │
   │  └──────────────────────────────────────────────────┘    │
   └──────────────────────────────────────────────────────────┘
```

### 为什么分核

通信是**事件驱动 + 长阻塞**（等 UDP 包，`spin_some` 最多阻塞 100ms），控制是**严格周期**（每 10ms 采样一次）。两者放同一核会互相拖慢：网络抖动会打乱 PID 采样节奏，PID 计算又会让收包延迟。

用 `xTaskCreatePinnedToCore` 把 micro-ROS 任务钉在 Core 0，Arduino 的 `loop()` 天然跑在 Core 1，两者仅通过「PID 目标值」这一个变量交互 —— 通信侧再慢也只是改个设定值，不会直接抖动电机。

---

## 2. 硬件清单

| 部件 | 型号 / 参数 | 说明 |
|---|---|---|
| 主控 | ESP32（Feather ESP32 / WROOM-32） | 240MHz 双核，内置 WiFi |
| 电机 | 双直流减速电机 ×2 | 自带霍尔编码器 |
| 减速比 | 1:45 | 电机转 45 圈 → 轮子 1 圈 |
| 编码器 | 11 线，四倍频 = 44 脉冲/圈 | PCNT 硬件正交解码 |
| 轮径 | 65 mm | |
| 轮距 | 150 mm | 左右轮中心距 |
| 驱动 | MCPWM 外设（板载引脚直驱） | 每路 2 脚：PWM + 方向 |

### 引脚分配

| 功能 | 电机 0（左） | 电机 1（右） |
|---|---|---|
| PWM / 方向 | GPIO 22 / 23 | GPIO 12 / 13 |
| 编码器 A / B | GPIO 32 / 33 | GPIO 26 / 25 |

---

## 3. 控制链路

### 3.1 运动学逆解（Core 0，收到 `/cmd_vel` 时）

由差速模型把整车速度分解为左右轮线速度：

```
v_left  = v − ω · L / 2
v_right = v + ω · L / 2          (L = 150 mm)
```

- **直行**：两轮同速
- **原地左转**：左轮反转，右轮正转
- **原地右转**：反之

⚠️ ROS 的 `linear.x` 单位是 **m/s**，而本工程运动学全部按 **mm** 计算，因此回调中必须 `linear_x * 1000`。

### 3.2 轮速换算（Core 1，每 10ms）

编码器脉冲 → 实际线速度：

```
per_pulse_distance = (π · D) / (reduction_ratio · pulse_ratio)
                   = (π · 65) / (45 · 44)  ≈ 0.1031 mm/pulse

v [mm/s] = Δticks · per_pulse_distance · 1e6 / Δt [μs]
```

实现上由 `Kinematics::update_motor_ticks()` 用 `speed_factor` 预计算，避免每周期重复除法。

### 3.3 PID 闭环

| 参数 | 值 |
|---|---|
| Kp | 0.625 |
| Ki | 0.125 |
| Kd | 0 |
| 输出限幅 | ±100（= PWM 占空比百分比） |
| 积分限幅 | ±2500（抗积分饱和） |
| 控制频率 | ~100 Hz（`delay(10)`） |

Kd 取 0 是刻意选择：编码器测速本身存在量化噪声，微分会把噪声放大成电机抖动。Ki 用于消除带载时的稳态误差（轮子阻力不一致会导致两轮跑偏）。

### 3.4 里程计推算（`Kinematics::update_bot_odom`）

每次 `update_motor_ticks()` 内部都会调用一次里程计积分，按差速模型推算位姿：

```
v     = (v_left + v_right) / 2            [mm/s] → /1000 → [m/s]
ω     = (v_right − v_left) / L            [rad/s]
yaw  += ω · dt_s                          → 归一化到 (−π, π]
x    += v · dt_s · cos(yaw)               [m]
y    += v · dt_s · sin(yaw)               [m]
```

`dt_s` 直接由微秒换算（`dt / 1e6`），若写成 `(dt/1000)/1000` 会因整数除法丢掉不足 1ms 的部分，小 dt 时误差偏大。

结果通过 `kinematics.odom()` 返回，`loop()` 每 1000ms 打印一次，便于验证：手动推行 1m，`x` 应增加约 1.0；原地转 90°，`yaw` 应约为 1.57。

---

## 4. 目录结构

```
├── src/main.cpp                  主程序：任务创建、回调、控制循环
├── lib/
│   ├── Kinematics/               运动学正解/逆解、ticks→线速度换算
│   └── PidController/            PID 控制器（带回零重置与积分限幅）
├── tools/
│   ├── fix_scons_split.py        修复 SCons Split() 嵌套列表导致的构建崩溃
│   ├── fix_tmpdir.py             修复 /tmp 空间不足导致 esptool 解压失败
│   └── clean_ccpp_config.py      清理 VSCode C/C++ 插件缓存
├── platformio.ini                PlatformIO 工程配置
└── .vscode/extensions.json       推荐插件
```

---

## 5. 编译与烧录

### 环境要求

- PlatformIO Core（或 VSCode + PlatformIO IDE 插件）
- 依赖库在 `platformio.ini` 中自动拉取：
  - `micro_ros_platformio`（micro-ROS 的 PlatformIO 适配）
  - `Esp32McpwmMotor`、`Esp32PcntEncoder`（fishros）

### 步骤

```bash
# 1. 克隆
git clone https://github.com/Www050505/www_motion_control_microros.git
cd www_motion_control_microros

# 2. 修改你的网络配置（src/main.cpp 第 42、45 行）
#    agent_ip  → 运行 micro-ros-agent 的 PC 的 IP
#    WiFi SSID / 密码

# 3. 编译
pio run

# 4. 烧录
pio run -t upload

# 5. 串口监视
pio device monitor -b 115200
```

### 上位机侧

```bash
# 安装 agent（Ubuntu，Humble）
sudo apt install ros-humble-micro-ros-agent

# 启动（UDP，端口与固件中一致）
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888

# 另开终端，检查节点
ros2 node list          # 应出现 /esp32_car
ros2 topic list         # 应有 /cmd_vel

# 发速度指令
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.2}, angular: {z: 0.5}}" -r 10
```

---

## 6. 构建问题排查（工程踩坑记录）

本项目在 `platform espressif32 8.0.0 / Arduino core 3.3.12 / SCons 4.11.1` 环境下遇到了两个非代码逻辑的构建问题，都用 `pre:` 阶段脚本解决：

### 6.1 `TypeError: sequence item 0: expected str instance, list found`

**现象**：`pio run` 在 micro_ros_platformio 的 `extra_script.py:93` 崩溃。

**根因**：Arduino core 的 `platformio-build.py` 写了 `env.Append(CFLAGS=[load_flags(...)])`，形成「列表套列表」。旧版 SCons 的 `Split()` 会递归展开嵌套序列，4.11.1 不再递归，导致 `env['CFLAGS']` 里残留 list 元素，后续 `' '.join(env['CFLAGS'])` 抛错。

**修复**：[`tools/fix_scons_split.py`](tools/fix_scons_split.py) 在 `pre:` 阶段恢复 `Split()` 的递归展开行为。

### 6.2 `Failed to extract libpython3.13.so.1.0` / `ENOSPC`

**现象**：生成 `firmware.bin` 时 esptool 报解压失败，伴随 `no space left on device`。

**根因**：某环境下 `/tmp` 是仅 10MB 的 tmpfs，而 esptool 5.4.0 是 PyInstaller 单文件程序，启动时需解压约 30MB 的 libpython 到临时目录。工程盘其实空间充足，清构建缓存无用。

**修复**：[`tools/fix_tmpdir.py`](tools/fix_tmpdir.py) 构建前创建 `.pio/tmp`，把 `TMPDIR/TMP/TEMP` 指向它，子进程继承。

---

## 7. 已知限制与后续计划

当前是**可用的控制原型**，距离产品化还差以下几点：

- [ ] **`/cmd_vel` 超时保护** —— 上位机断线后目标值停留在最后一帧，小车会持续前进。需在 `loop()` 中检查距上次收包时间，超 500ms 归零。
- [ ] **跨核数据同步** —— PID 目标值 Core 0 写、Core 1 读。float 单字读写通常原子，严谨起见应加临界区或改用队列。
- [ ] **`micros()` 回绕** —— `uint32_t` 约 71.6 分钟回绕一次，回绕瞬间会产生测速尖峰。应改用 `esp_timer_get_time()`（64 位）。
- [ ] **控制周期抖动** —— `delay(10)` 是「至少 10ms」，实际周期约 11ms 且有抖动。应改用 `vTaskDelayUntil`。
- [ ] **`/odom` 话题发布** —— 里程计推算（`update_bot_odom`）已在端内完成，但尚未通过 `nav_msgs/Odometry` 发布到 ROS 2，上位机仍拿不到位姿。下一步在 Core 0 建 publisher 并广播 `odom→base_link` TF。
- [ ] **断线重连** —— agent 掉线后不会自动重建会话，需实现 rmw 状态机（ERROR → 销毁 → 重建）。
- [ ] **速度斜坡与死区补偿** —— 阶跃指令会让电机瞬间大电流；极小目标速度无法克服静摩擦。

---

## 8. 致谢

- [micro_ros_platformio](https://github.com/micro-ROS/micro_ros_platformio) —— micro-ROS 的 PlatformIO 适配
- [fishros/Esp32McpwmMotor](https://github.com/fishros/Esp32McpwmMotor)、[fishros/Esp32PcntEncoder](https://github.com/fishros/Esp32PcntEncoder) —— 电机与编码器驱动
- [鱼香ROS](https://www.fishros.com/) —— 运动学与 PID 实现参考

## License

MIT
