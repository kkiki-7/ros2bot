# FishBot 四驱机器人 · 项目交接说明

> **2026-11-17 最新状态（最高优先级）**：SSH 已恢复，Ubuntu 为 `192.168.1.126`；两块板目标地址已更新并读回。用户已上电并重启整车，当前仅静止监测，未启动运动。减速保护已部署，14 项隔离 ROS 检查通过；新 SLAM 60 秒静止检查通过，RViz 已打开。先读 `docs/SENSOR_RECOVERY_2026-11-17.md` 与 `docs/COLLISION_2026-11-17.md`；低障碍盲区及低速真机验证仍待处理，禁止直接恢复中速自主探索。

> 碰撞部位已由用户确认是椅子贴近地面的横杆或底座，优先检查二维雷达高度盲区。减速保护修复不能解决未被扫描到的低障碍。恢复 SSH 的命令已执行，运动进程已停止。

> 用户决定暂不加入超声波模块。继续建图前必须清除低于雷达扫描平面的障碍，完成静止传感器检查，并先做有人看守的低速验证。

> 面向接手开发者。所有结论以当前代码与实测结果为准；未验证的内容标注「待确认」。

> **2026-11-17 收工状态（优先阅读）**：用户要求停止今日工作，明天继续建图。运动已关闭，自主探索/Nav2 已停止。栅格地图与 SLAM 位姿图已保存到 VM `~/fishbot_maps/endofday_20261117_001017.*`，Windows 副本在 `maps/endofday_20261117/`。中速 0.12 m/s、0.30 rad/s 已部署，但 20 分钟测试未完成；最后仍因 TF 查询向过去外推而中断，尚待解决。代码、证据和明日入口见 `docs/SESSION_2026-11-17.md`。
> 编写时间：2026-11-15 23:20（北京时间）

> **2026-11-16 最新进展（优先于旧正文）**：TF、SLAM、Nav2 前沿探索已接通，完成首轮 20 秒自主移动建图，用户现场确认移动。第一个目标到达，已知栅格 1041→2321；到期取消并关闭运动开关。完整房间建图尚未完成。固件已加 500 ms 超时停车，PID reset 保留增益；雷达朝向已实测核对。雷达网络仍有间歇停顿，门控遇停更会停车。启动、证据、限制和备份见 `docs/AUTONOMY_BRINGUP_2026-11-16.md`。用户要求不再做距离标定验证，继续沿用 `calib_dx=1.457`。

---

## 1. 项目目标与使用场景

### 要解决的问题
让一台四驱差速移动底盘具备「室内自主建图 + 避障导航」能力。

### 最终功能
1. 稳定发布轮式里程计 `/odom` 与激光雷达 `/scan`
2. 遥控建图（SLAM），生成房间二维栅格地图
3. 基于地图做路径规划与自主导航（Nav2）
4. 前方有障碍时自动绕行，换方向继续前进

### 使用者与典型流程
- 使用者：机器人课程 / 毕业设计场景下的学生本人（单人开发）
- 典型流程：
  1. 上电 → 运控板连 WiFi → 连上 micro-ROS agent
  2. 启动雷达驱动 → `/scan` 出数据
  3. 键盘遥控走一圈 → SLAM 建图
  4. 保存地图 → 用 Nav2 指定目标点导航

### 完成标准（建议）
- `/odom` 20 Hz ±2，1 米直线误差 <5%
- `/scan` ≥8 Hz，量程内无明显缺失
- 能在 20~40 m² 房间内建出闭合、墙体平直的地图
- 给定目标点能自主到达，途中遇障碍能绕行

---

## 2. 代码与版本

| 项 | 值 |
|---|---|
| 主机代码目录 | `E:\ROS2开发\fishbot4wd_v2`（Windows 镜像，供编辑） |
| 虚拟机代码目录 | `/home/kiki/fishbot4wd_v2`（真实编译 / 烧录环境） |
| Git 仓库 | **无**（`.git` 已删除，无远程仓库） |
| 分支 | **无**（未使用版本控制） |
| 未提交修改 | 不适用（无 git），但工作区含大量本地改动（见下） |

### 当前有效版本
`~/fishbot4wd_v2` 是唯一有效固件工程，基于官方仓库
`fishbot_motion_control_microros_four_driver_v2`，板型 `fishbot_motion_control_four_driver_v2`。

本地相对官方版本的改动：
- `src/fishbot.cpp`：新增 `/wheel_speeds` 调试发布者（四轮实时速度）
- `lib/*`、`src/*`：加入大量中文逐行注释（**只改注释，逻辑未动**）
- `.pio/libdeps/.../metas/colcon.meta`：MTU 改为 2048（关键！见第 9 节）
- `lib/MicroRosRwm/micro_ros_transport_wifi_udp.h`：2026-11-15 核对主机和虚拟机，当前代码仍为最多等待约 2 s；此前“已改为 20 s”的记录不准确。

### 容易混淆的目录

| 路径 | 说明 | 状态 |
|---|---|---|
| `~/fishbot4wd_v2` | **当前有效固件工程** | 使用 |
| `~/fishbot4wd` | 早期魔改版本 | 废弃，勿改 |
| `~/chapt9/example_project` | 教程书本示例（Blink / 运动学演示） | 与生产无关 |
| `~/fishbot4wd_v2/backup_orig` | 加注释前的原始文件备份 | 回滚用 |
| `~/fishbot_ws` | ROS 2 工作空间（仅 `fishbot_interfaces` 接口包） | 使用 |
| `~/ydlidar_ws` | 雷达驱动工作空间（从容器拷源码后原生编译） | 使用 |
| Docker 容器 `fishbot_laser` | 旧的雷达驱动容器 | 已停用，保留可回滚 |

---

## 3. 开发与运行环境

### 操作系统与版本

| 层 | 环境 |
|---|---|
| 主机 | Windows（VMware Workstation 运行虚拟机） |
| 虚拟机 | **Ubuntu 26.04.1 LTS**，内核 `7.0.0-43-generic` |
| ROS 2 | **lyrical**（`/opt/ros/lyrical`），唯一安装版本 |
| Python | 3.14.4（系统 `/usr/bin/python3`） |
| Node.js | v22.23.4 |
| 固件构建 | PlatformIO Core（`~/.platformio/penv`），`platform = espressif32@6.8.1` |
| 容器 | Docker（用户 `kiki` 在 docker 组，可免 sudo） |

### 实际运行位置
- **固件**：ESP32-S3 运控板（车载）
- **上位机软件**：VMware 虚拟机内的 Ubuntu（ROS 2）
- **雷达驱动**：虚拟机内原生 Python 进程（非容器）
- **micro-ROS agent**：虚拟机内 Docker 容器 `micro_ros`

### 必装依赖

```bash
# ROS 2 lyrical（已装）
/opt/ros/lyrical

# 串口
sudo apt install python3-serial
# 用户需在 dialout 组

# 固件编译
# PlatformIO Core：~/.platformio/penv/bin/pio

# Docker
docker pull microros/micro-ros-agent:jazzy
```

### 环境配置
- 无 `.env` 文件
- 关键环境变量：`ROS_DOMAIN_ID=0`（全系统一致）
- 编译固件时需 `export PATH="$HOME/.platformio/penv/bin:$PATH"`
- HTTP 代理（仅拉取依赖时需要）：`http://192.168.1.116:7897`（**会变，需按实际网络调整**）

---

## 4. 硬件与外部服务

### 设备清单

| 设备 | 型号 | 连接方式 | 协议 |
|---|---|---|---|
| 运控板 | FishBot Motion Control Four Driver **v2.0.0**（ESP32-S3） | WiFi 2.4G | micro-ROS over **UDP 8888** |
| 雷达转接板 | FishBot Laser Board（ESP32） | WiFi 2.4G | 自定义 TCP，端口 **8889** |
| 激光雷达 | **YDLIDAR X2K**（8 m，360°） | 串口接雷达板 | 115200 8N1 |
| 电机 ×4 | 带编码器减速电机 | 板载 H 桥 | PWM + 正交编码器 |
| IMU | **LSM6DS3TR-C**（板载） | I2C（SDA=12, SCL=13） | 目前**未驱动成功** |
| OLED | SSD1306（板载） | I2C（同上） | 正常 |

### 网络拓扑

```
运控板 192.168.1.132 ──UDP 8888──> 虚拟机 192.168.1.112
雷达板 192.168.1.119 ──TCP 8889──> 虚拟机 192.168.1.112
WiFi: CJ_taiku（2.4 GHz）
```

> 虚拟机为 DHCP，IP **每次重启可能变化**。查法见第 6 节。

### 必须真机才能验证的功能
- 电机转向、四轮同步、编码器计数方向
- PID 闭环实际速度
- 里程计距离 / 角度精度
- 雷达点云质量与安装位置
- IMU 数据（当前不可用）

---

## 5. 架构与核心代码

### 三层结构

```
┌────────────── 运控板固件（ESP32-S3, C++）──────────────┐
│  控制链路：/cmd_vel → 逆解 → PID×4 → PWM → 电机          │
│  感知链路：编码器 → 轮速 → 正解 → 里程计 → /odom         │
│  通信链路：micro-ROS 客户端（WiFi UDP）                  │
└───────────────────────────┬─────────────────────────────┘
                            │ UDP 8888
┌───────────────────────────▼─────────────────────────────┐
│  micro-ROS agent（Docker, jazzy）                        │
└───────────────────────────┬─────────────────────────────┘
                            │ DDS (ROS_DOMAIN_ID=0)
┌───────────────────────────▼─────────────────────────────┐
│  上位机：ROS 2 lyrical 虚拟机                            │
│  ydlidar 驱动（原生）→ /scan                             │
│  [待建] TF / SLAM / Nav2                                 │
└─────────────────────────────────────────────────────────┘
```

### 固件模块

| 模块 | 路径 | 职责 |
|---|---|---|
| 入口 | `src/main.cpp` | 双任务：控制循环 + 通信任务 |
| 主逻辑 | `src/fishbot.cpp` | 初始化、状态机、回调、发布 |
| 配置 | `src/fishbot_config.cpp` + `include/fishbot_config.h` | NVS 读写、串口配置协议、默认值 |
| 运动学 | `lib/Kinematics/` | 正解 / 逆解、里程计积分、四元数 |
| 速度环 | `lib/PidController/` | 单轮 PID |
| 传输 | `lib/MicroRosRwm/` | WiFi-UDP / 串口传输 |
| 显示 | `lib/Displays/` | OLED |
| IMU | `lib/Imu/` | MPU6050 驱动（与板载芯片不符） |

### 上位机模块

| 模块 | 路径 | 职责 |
|---|---|---|
| 雷达驱动 | `~/ydlidar_ws/src/ydlidar_ros2` | TCP 收雷达数据 → `/scan` |
| 接口包 | `~/fishbot_ws/src/fishbot_interfaces` | `/fishbot_config` 服务类型 |

### 新接手优先阅读顺序

1. `AGENTS.md`（项目全貌 + 所有踩坑记录，10 分钟）
2. `HOST_WORKFLOW.md`（主机 ↔ 虚拟机同步方式）
3. `lib/Kinematics/Kinematics.cpp`（**核心算法**，已逐行注释）
4. `src/fishbot.cpp` 的 `loop_fishbot_control()`、`callback_twist_subscription_()`、`callback_sensor_publisher_timer_()`
5. `lib/PidController/PidController.cpp`（已注释）

---

## 6. 安装、构建、启动与测试

### 0) 确认虚拟机 IP（每次都要）

```powershell
& "D:\Program Files (x86)\VMware\vmrun.exe" -T ws getGuestIPAddress "E:\虚拟机\Ubuntu 64 位.vmx"
```

若 IP 变化，需同步修改：
- 运控板 `$udpserver_ip`
- 雷达板 `$server_ip`

### 1) 启动 micro-ROS agent

```bash
docker start micro_ros
```

### 2) 启动雷达驱动

```bash
setsid nohup bash ~/start_laser.sh < /dev/null > ~/laser_supervisor.log 2>&1 &
```

`~/start_laser.sh` 是**带自动重启的守护脚本**（Python 驱动会周期性崩溃，见第 8 节）。

### 3) 验证话题

```bash
source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=0
# 用 Python 订阅更可靠（ros2 CLI 偶发 wait set 报错）
/usr/bin/python3 <订阅脚本>
```

**成功现象**：
- `/odom` ≈20 Hz，`frame_id=odom`，`child_frame_id=base_footprint`
- `/scan` 5~10 Hz，约 708 点/帧，`frame_id=laser_frame`

### 4) 编译与烧录固件（需 USB 连到虚拟机）

```bash
cd ~/fishbot4wd_v2
export PATH="$HOME/.platformio/penv/bin:$PATH"
pio run                                       # 编译
pio run -t upload --upload-port /dev/ttyUSB0  # 烧录
```

### 5) 测试资源（现成）

| 脚本 | 位置 | 用途 |
|---|---|---|
| 四轮速度测试 | `/tmp/test_wheels.py` | 发 cmd_vel，打印 4 轮速度 + odom |
| 里程计检查 | `/tmp/odom_verify.py` | 统计 /odom 频率与位姿 |
| 雷达检查 | `/tmp/scan_check.py` | 统计 /scan 频率、点数、量程 |
| 板子配置 | `/tmp/config-motion-board.py`、`/tmp/config-laser-v2.py` | 串口读 / 写配置 |
| 雷达守护 | `~/start_laser.sh` | 带自动重启 |
| agent 启动 | `~/start_agent.sh` | — |

> 注：`/tmp` 下脚本**重启后会丢失**，建议迁移到 `~/tools/`。

---

## 7. 当前完成情况

### 已完成且实测通过

| 功能 | 实测数据 | 验证方式 |
|---|---|---|
| `/odom` 发布 | 19.87 Hz | Python 订阅 8 s 计数 |
| 差速运动模型 | `wz=0.000`（直行不偏） | 发 vx 观察 odom |
| 四轮速度一致性 | 98~105 mm/s（目标 100），误差 <7% | `/wheel_speeds` 话题 |
| PID 调参 | kp=0.8, ki=0.05, kd=0 | 阶跃响应 |
| `/scan` 发布 | 5~10 Hz，708 点，8.6 m | Python 订阅 |
| 板子配置读写 | 串口 + ROS 服务双通道 | 读回比对 |
| OLED 显示 | 正常刷屏 | 目视 |

### 代码写好但**未验证**
- `/imu` 发布链路（板载是 LSM6DS3，固件用 MPU6050 驱动，**实际无数据**）
- `calib_dx=1.46` 的合理性（尚未做地面标定）
- 转角精度（手转 360° 仅读出 4.3°，轮胎打滑严重，未做角度标定）

### 未开始
- TF 树 / URDF
- SLAM（slam_toolbox）
- Nav2 导航
- 避障节点
- 雷达 / 驱动开机自启（当前手动启动）

---

## 8. 当前问题与复现方法

### 问题 1：agent 重启后运控板不再重连【2026-11-15 已修改固件，验证见修复报告】

- **现象**：`docker restart micro_ros` 后，板子能 ping 通，但 agent 日志无新 `session established`，`/odom` 无数据
- **复现**：`docker restart micro_ros`，等 60 s，订阅 `/odom` → 0 帧
- **预期**：板子每 2 s ping 一次 agent，自动重连
- **实际**：停留在旧会话状态，不重连
- **已尝试**：等待 60 s、重启容器 → 无效
- **有效解法**：**给运控板断电重启**（拔电源 5 s 再上电）
- **日志**：`docker logs micro_ros`

**修复更新**：已在 `src/fishbot.cpp` 修复实体创建失败仍返回成功、断线遗漏释放 IMU/轮速发布者的问题；重建前清零实体句柄，清理时先释放 executor，执行器异常触发重连。连接检查连续三次失败后进入重建，并清零电机目标速度。已编译、烧录，回归脚本为 `tools/run_reconnect_check.sh`。当前版本的底层 ping 本身会校验会话，不需要额外高频时间同步。完整实测记录见 `docs/ODOM_RECONNECT_FIX.md`。

### 问题 2：雷达驱动周期性崩溃

- **报错**：

```
struct.error: unpack requires a buffer of 2 bytes
  at ydlidar_node.py line 862, in add_frame_data
[ros2run]: Process exited with failure 1
```

- **原因**：fishbot 的 Python 版 ydlidar 驱动在 TCP 流错位时没有做长度校验
- **影响**：`/scan` 静默消失
- **已缓解**：`~/start_laser.sh` 改为守护循环，崩溃后 3 s 自动重启
- **根治建议**：给 `add_frame_data` 加长度校验，或改用 C++ 版 ydlidar_ros2_driver

### 问题 3：ROS CLI 偶发不可用

- **报错**：`failed to initialize wait set: the given context is not valid`
- **绕过**：用 Python rclpy 脚本订阅，不用 `ros2 topic echo/hz`

### 问题 4：虚拟机重启后 USB 串口丢失

- **现象**：`/dev/ttyUSB0` 不存在，`lsusb` 无 CH340
- **解决**：VMware → 设置 → USB 控制器 → 勾选「自动连接新的 USB 设备」；或手动「虚拟机 → 可移动设备 → 连接」

### 问题 5：里程计尺度未标定

- **现象**：指令 vx=0.1 m/s，`/odom` 报 0.117 m/s（偏高约 17%）
- **可能原因**：`calib_dx=1.46` 是出厂值，与实际轮径 / 减速比不匹配
- **待办**：地面 1 米标定（见第 11 节）

---

## 9. 关键设计决定与踩坑记录

### 关键决定

| 决定 | 原因 |
|---|---|
| 运动模型用 `differential` 而非 `mecanum` | 车是四轮差速，麦轮模式会导致直行偏转（实测 wz=-0.27） |
| micro-ROS agent 用 **jazzy** | humble 版创建 `/fishbot_config` 服务后必崩（`NotEnoughMemoryException`） |
| micro-ROS MTU 改 **2048** | 默认 512，`nav_msgs/Odometry` 序列化 700+ 字节会被静默丢弃 |
| 雷达驱动**不用容器**，改原生 lyrical 编译 | humble 容器 + jazzy agent + lyrical 主机同域互相干扰，CPU 100%，`/scan` 掉到 0.02 Hz |
| 固件平台锁 `espressif32@6.8.1` | arduino-esp32 3.x 与 micro_ros_platformio 不兼容 |
| 分区表改 4 MB | 板子 flash 只有 4 MB，官方默认 8 MB 会导致启动失败 |

### 明确排除的方案
- ESP32-S3 用蓝牙 SPP 传数据（S3 无经典蓝牙）
- 用 GPIO34 读电池电压（S3 该引脚无 ADC）
- 直接在 `rmw_microxrcedds` 设 `RMW_UXRCE_MAX_TRANSPORT_MTU`（不生效，必须改 uxr 客户端）
- 让雷达容器与主系统共域长期运行（版本冲突）

### 修改时必须注意
1. **`.pio/libdeps/.../colcon.meta` 的 MTU 改动会随 `.pio` 删除而丢失** —— 重编前务必确认 `config.h` 里 `UXR_CONFIG_CUSTOM_TRANSPORT_MTU = 2048`
2. **改配置一次只改一个变量**，改完立刻验证
3. **雷达板 run/flash 模式**：配置用 `flash&config`，跑数据用 `run`，搞反就没数据
4. **不要用 `set -u`** 包 ROS 的 `setup.bash`（有未定义变量，脚本会立刻退出）
5. **PATH 污染**：加了 PlatformIO penv 后 `python3` 不再有 numpy，ROS 脚本要用 `/usr/bin/python3`

---

## 10. ROS 2 专项信息

| 项 | 值 |
|---|---|
| 发行版 | **lyrical** |
| 工作空间 | `~/fishbot_ws`（接口）、`~/ydlidar_ws`（雷达驱动） |
| 构建方式 | `colcon build`（ament_python / ament_cmake） |
| RMW | Fast DDS（默认） |
| ROS_DOMAIN_ID | **0**（agent、驱动、订阅端必须一致） |
| 多机 | 无，全部本机回环 + 板子经 WiFi 接入 |

### 节点

| 节点 | 来源 | 说明 |
|---|---|---|
| `fishbot_motion_control` | 运控板（micro-ROS） | 不参与 ROS 图发现，`ros2 node list` **看不到**（正常现象） |
| `fishbot_laser_driver_node` | 虚拟机 ydlidar | 发布 `/scan` |
| `micro_ros_agent` | 容器 | 桥接 |

### 话题

| 话题 | 类型 | 方向 | QoS | 频率 |
|---|---|---|---|---|
| `/odom` | `nav_msgs/Odometry` | 板 → 上位机 | **BEST_EFFORT** | 20 Hz |
| `/cmd_vel` | `geometry_msgs/Twist` | 上位机 → 板 | BEST_EFFORT | 按需 |
| `/scan` | `sensor_msgs/LaserScan` | 驱动 → 上位机 | BEST_EFFORT | 5~10 Hz |
| `/wheel_speeds` | `std_msgs/Float32MultiArray` | 板 → 上位机 | BEST_EFFORT | 20 Hz（调试用，本地新增） |
| `/imu` | `sensor_msgs/Imu` | — | — | **当前无数据** |

> 订阅端必须用 `qos_profile_sensor_data`（BEST_EFFORT），用默认 RELIABLE 收不到。

### 服务

| 服务 | 类型 | 说明 |
|---|---|---|
| `/fishbot_config` | `fishbot_interfaces/srv/FishBotConfig` | 读写板子配置；`key="system", value="restart"` 可重启板子 |

### TF 坐标系（现状）
- `/odom` 消息里 `frame_id=odom`、`child_frame_id=base_footprint`
- `/scan` 消息里 `frame_id=laser_frame`
- **2026-11-16 已建立 TF**：`odom → base_footprint → base_link → laser_frame`，新增包 `extra_packages/fishbot_description` 已在虚拟机编译并运行。雷达相对车体中心 x=-0.09 m、离地暂按 0.145 m；y/yaw 暂按 0。`map → odom` 等后续 SLAM 发布。

### 仿真 / 建图 / 导航进度

| 方向 | 进度 |
|---|---|
| 仿真 | 无，全部真机 |
| 底盘控制 | 完成 |
| 建图 | 2026-11-16 /scan 已恢复，SLAM active，初始地图保存成功；待现场遥控采集完整房间 |
| 导航 | 未开始 |
| 机械臂 | 不涉及 |

---

## 11. 下一步工作与验收标准

### 优先级 1：恢复 `/odom`（阻塞一切）
- **动作**：本项固件修复与实测见 `docs/ODOM_RECONNECT_FIX.md`。正常 agent 重启应自动恢复，不再以板子断电重启作为解决方案。
- **验收**：`/odom` 稳定 ≥18 Hz 连续 60 s

### 优先级 2：地面 1 米标定
- **动作**：
  1. 车放地面，前方留 1.5 m
  2. 发 `vx=0.1` 持续 5 s（理论 0.5 m）
  3. 尺量实际距离
  4. 按 `calib_dx_new = calib_dx_old × (实际距离 / odom距离)` 修正
  5. `ros2 service call` 写入 → `system=restart` 重启板子
- **验收**：直线 1 m 误差 <5%；原地转 360° 的 yaw 误差 <10%

### 优先级 3：TF 树 + SLAM 建图
- **动作**：
  1. 写 URDF（车体 + 雷达），实测雷达安装偏移（x/y/z）
  2. `robot_state_publisher` 发布 `base_footprint → base_link → laser_frame`
  3. `slam_toolbox` 建图，键盘遥控走一圈
- **验收**：地图墙体平直、闭合、无重影；保存 `.pgm` + `.yaml`

### 优先级 4（后续）：Nav2 + 自主探索
- **验收**：给定目标点能自主到达；途中遇障碍能绕行

### 约束
- 截止时间：**待确认**
- 性能要求：`/odom` ≥18 Hz、`/scan` ≥8 Hz（现有硬件能力上限约 20 Hz / 10 Hz）
- 必须兼容：ROS 2 lyrical、ESP32-S3 运控板 v2.0.0、YDLIDAR X2K

---

## 12. 交接附件与待确认事项

### 附件清单

| 文件 | 位置 | 说明 |
|---|---|---|
| `AGENTS.md` | 工程根目录 | 项目全貌 + 踩坑记录（给 AI 助手用，人也适用） |
| `HOST_WORKFLOW.md` | 工程根目录 | 主机 ↔ 虚拟机同步命令 |
| `backup_orig/` | 工程根目录 | 加注释前的原始源码 |
| `~/laser.log` | 虚拟机 | 雷达驱动运行日志 |
| 固件配置快照 | 本文档第 4 / 9 节 | 板子全部参数 |

### 仍需向项目负责人确认

1. **电机减速比与编码器线数**（当前只有合并后的 `dspeed_factor=103.13`，无法反推验证）
2. **雷达在车体上的安装位置**（x/y/z 偏移与朝向），建 TF 必需
3. **车体尺寸与轮径实测值**（URDF 需要）
4. **`calib_dx=1.46` 的来源**：出厂默认值还是人工设置过？
5. **项目截止时间与交付形式**（课程作业 / 竞赛 / 论文）
6. **是否计划改用树莓派等车载上位机**（目前依赖笔记本虚拟机，移动时需 WiFi 覆盖）
7. **WiFi 账号密码属于私有凭据**，配置在板子 NVS 中；文档不记录明文，迁移环境时需重新写入

---

## 接手建议（TL;DR）

**先读**：`AGENTS.md` → `lib/Kinematics/Kinematics.cpp` → `src/fishbot.cpp` 的三个回调

**先跑**：

```powershell
& "D:\Program Files (x86)\VMware\vmrun.exe" -T ws getGuestIPAddress "E:\虚拟机\Ubuntu 64 位.vmx"
```

```bash
# 进虚拟机后
docker start micro_ros
setsid nohup bash ~/start_laser.sh < /dev/null > ~/laser_supervisor.log 2>&1 &
# 用 Python 订阅 /odom 和 /scan 确认频率
```

**先检查**：`/odom` 重连问题已修改固件并进行真机验证，详见 `docs/ODOM_RECONNECT_FIX.md`。连接后应收到约 20 Hz 数据；若再次异常，先检查最新日志和 USB/WiFi 状态。

**然后按顺序**：地面标定 → TF/URDF → SLAM → Nav2。

## 2026-11-19 Agent 受限取证代码实施（已安装并验收）

本轮直接新增 `tools/agent_guard/`：固定无参数 root 只读取证助手、普通 kiki 启动器、限定 sudoers、安装/回滚程序、受控验收脚本和隔离测试。Ubuntu 已通过 96/96 测试（含真实文件锁），原生 visudo 解析通过；11 个交付文件 SHA 已核对。暂存目录 `/home/kiki/agent_guard_20261119_v1`。

生产 `/home/kiki/start_agent.sh` 已替换，新 SHA 为 `06f4f0141be8cadbda6727d0139e2a15eb0609e055b141ae0f66bf0eb48a53a8`。接入前安全版本为 `47237d859265243f8bebcb73fc74a04bef294b171fe5ebce47de33f6a79ec4be`，作为本次回滚目标。原始备份仍为 `afd61fba44997b075aaf2f068508d629763f6e526723035f2171397feb5fc86d`，未改变。实施记录与 diff：`docs/audits/agent_guard_20261119/`；安装及回滚说明：`tools/agent_guard/README.md`。

用户已在 Ubuntu 本机完成管理员安装。普通 kiki 执行 `verify_deployment.py` 生产验收通过：仅调用一次生产启动器，返回 `READY_LOCAL: REUSED`，前后容器 ID、StartedAt、RestartCount、init/Agent 代次、socket inode/FD 一致。忽略 sudo 缓存的无参数授权成功，带参数调用在 sudo 层被拒绝；特权路径对 kiki 不可写。当前 Agent PID2462/start_ticks2446、init2318/2015、UDP inode39551/FD3，StartedAt 为 `2026-11-19T13:27:38.78755381Z`；与历史采样不同，不声称跨重启不变。未操作 Docker 生命周期，未发送机器人运动命令。验收证据：`docs/audits/agent_guard_20261119/acceptance.json`。本机 Agent 复用成功不代表机器人、odom 或雷达数据已通过健康检查。

## 2026-11-19 机器人通信与导航检查

用户要求检查通信和导航。已启动雷达驱动及 description/odom TF 各一个实例；生产域静止观察35秒、复核15秒通过：odom约20Hz、雷达10.65–11.11Hz、四轮反馈约20Hz且全零；合计510次扫描时间戳TF查询无失败。运控板当前IP `.124`，雷达 `.123`，VM `.126`。生产域 `/cmd_vel` 无发布者、无速度消息，未发送目标/速度或启用运动。

保存地图 `exploration_attempt_20261117_2038.yaml` 在隔离域92成功加载，Navfn/A*规划得到39点、约1.035m路径；速度门控隔离域91的14项检查通过。隔离测试进程已退出。生产域无map/AMCL/SLAM/Nav2，缺少 `map→odom`，尚不能直接导航。下一步确认当前环境对应哪张地图，加载map_server+AMCL，RViz设置初始位姿并核对，再在运动关闭状态检查Nav2。`/imu`虽有数据，其型号和SI单位尚未验收，勿称IMU正常。近地障碍盲区和低速真机停车验收仍待完成。详细证据：`docs/audits/robot_health_20261119/RESULTS.md`。

## 2026-11-19 YAML 对比配置及速度链路修复

用户要求的 YAML 修改已完成：RPP desired_linear_vel=0.25，曲率/代价降速均false（临时对比测试），expected_planner_frequency=5.0（仅监测阈值）；SLAM采用HuberLoss，原minimum_travel_distance/heading=0.10及回环true保持。未运行实车对比，不宣称漂移或停车症状已改善。

后续用户要求修复速度覆盖：exploration.launch.py 默认从navigation.yaml读desired_linear_vel，统一传给controller/gate；显式max_linear_speed参数仍会同步覆盖二者。上位机fishbot_velocity_gate默认及支持上限从0.07/0.15调整为0.25，默认运动仍关闭；无velocity_smoother。未发现底盘固件0.15m/s硬编码，固件未修改。6项链路、9项几何、14项0.25m/s隔离ROS门控共29项通过。Ubuntu运行install指向已修改源码，备份已留；本轮未启动生产导航/运动，SLAM和其他RPP参数值未更改。详见 `docs/audits/speed_chain_20261119/RESULTS.md` 和 `changes.diff`。实际底盘达到0.25与制动能力尚待真机验收。
