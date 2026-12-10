# FishBot 四驱导航项目：硬件与引脚

> 本文区分原项目源码中的 GPIO、历史运行配置和需要实车核对的信息。**GPIO 编号不是插座针脚编号，本表不能代替原理图或线束接线图。** 未拆机、未读取现车配置、未驱动电机。

## 1. 硬件组成

| 部件 | 型号或组成 | 用途 |
| --- | --- | --- |
| 移动底盘 | FishBot 四轮差速底盘，4 个带 A/B 正交编码器的减速电机 | 左侧两轮和右侧两轮分别成组；靠左右轮速差转向，不是麦克纳姆底盘 |
| 运动控制板 | FishBot Motion Control Four Driver v2.0.0，ESP32-S3 | 采四路编码器，执行 PID、输出电机 PWM，计算里程计，通过 micro-ROS 通信 |
| 激光雷达 | YDLIDAR X2K，二维激光雷达 | 提供平面距离数据，用于定位、建图和导航 |
| 雷达转接板 | FishBot Laser Board | 雷达 UART 数据转为 Wi-Fi/TCP；现车 PCB 版本、主芯片和插座定义待核对 |
| 板载外设 | OLED、IMU、按键、状态 LED、电池电压采样 | 显示或诊断；IMU 身份和数据有效性未确认，不作为导航复刻的必需输入 |
| 上位机 | VMware 中运行的 Ubuntu 虚拟机，ROS 2 Lyrical | 运行 micro-ROS Agent、雷达驱动、TF、定位和 Nav2 |
| 电源与保护 | 电池、动力与逻辑供电 | 额定电压、供电拓扑和能否独立切断电机动力待实物确认 |

## 2. 运控板 ESP32-S3 GPIO

轮位按固件运动学的顺序填写，左右以车头朝前为准；实际线束是否同序仍需核对。

| 固件通道（从 0 开始） | 轮位 | 驱动输入 IN1 | 驱动输入 IN2 | 编码器 A | 编码器 B |
| --- | --- | --- | --- | --- | --- |
| 0 | 左前 | GPIO5 | GPIO4 | GPIO6 | GPIO7 |
| 1 | 右前 | GPIO15 | GPIO16 | GPIO18 | GPIO17 |
| 2 | 左后 | GPIO3 | GPIO8 | GPIO20 | GPIO19 |
| 3 | 右后 | GPIO46 | GPIO9 | GPIO11 | GPIO10 |

- `IN1/IN2` 是主控到板载驱动的逻辑信号，**不是电机动力端子**。当前固件使用 5 kHz MCPWM；编码器 A/B 为上拉输入，由 PCNT 计数。
- 固件数组不提供电机插座 `M+/M−` 或编码器插座 `VCC/GND/A/B` 的物理排列和电压。
- 当前固件串口传输分支使用 `Serial`。旧注释提到的 `Serial2`（GPIO16/17）与右前电机和编码器占用冲突，不是这套引脚配置的空闲串口。

| 板载功能 | GPIO / 接口 | 说明 |
| --- | --- | --- |
| OLED | SDA = GPIO12，SCL = GPIO13 | 共享 I²C；源码使用 SSD1306 接口，128 × 64，地址 `0x3C` |
| IMU | SDA = GPIO12，SCL = GPIO13 | 交接资料记载 LSM6DS3 系列，但当前源码实例化 `MPU6050` 驱动；实物型号和数据有效性需验证 |
| 状态 LED | GPIO48 | 初始化为输出，通信阶段翻转 |
| 用户按键 | GPIO0 | `OneButton` 低有效；不是实体急停 |
| 电池电压检测 | GPIO14 | 板载分压后的 ADC 输入；代码将采样电压乘 `5.02` 估算电池电压。不能将电池直接接入 GPIO14 |

## 3. 雷达转接板与串口

- **原项目配置：** X2K → 雷达转接板的串口为 `115200`；雷达转接板通过 Wi-Fi/TCP 连接上位机 `8889` 端口。虚拟机 IP 可能变化，不把历史 IP 当作固定配置。
- **公开参考固件：** FishROS 的 `fishbot-laser-control` 参考版本面向 ESP8266，使用 UART0、8N1、无硬件流控；两路 PWM 为 GPIO4/GPIO5，按键 GPIO0，LED GPIO2。原项目交接资料记载现车转接板为 ESP32，**不能直接把公开版本的 GPIO 套到现车**。
- **现车待核对：** 雷达与转接板插座的针脚顺序、TX/RX 方向、逻辑电平、供电电压以及是否引出电机控制线。以实物版本对应的原理图、丝印和厂商资料为准，不按线色猜测。

## 4. ROS 2 对接与尺寸

| 链路 | 原项目接口 |
| --- | --- |
| 上位机 → 运控板 → 电机 | `/cmd_vel`（`geometry_msgs/msg/Twist`），经 micro-ROS Agent 和 Wi-Fi/UDP 传给运控板；Agent 监听 `8888/UDP` |
| 编码器 → 运控板 → 上位机 | `/odom`（`nav_msgs/msg/Odometry`），父坐标系 `odom`，子坐标系 `base_footprint`；ROS 转发节点据此发布动态 TF |
| X2K → 雷达转接板 → 上位机 | UART → Wi-Fi/TCP `8889` → 雷达驱动 → `/scan`（`sensor_msgs/msg/LaserScan`），坐标系 `laser_frame` |

原项目记录车体长 `0.280 m`、宽 `0.185 m`，左右轮中心距 `0.170 m`。雷达中心在车体中心后方约 `0.090 m`，模型中离地约 `0.145 m`，即相对 `base_link` 高 `0.070 m`。轮径和精确安装偏移以实测为准。二维雷达可能看不到扫描平面以下的低矮障碍。

## 5. 接线前核对清单

- 记录两块板的 PCB 版本、芯片型号、各插座丝印和 1 号针位置；核实电池额定电压、各路电源、编码器和驱动芯片规格。
- 断电核对四轮插座对应关系；电机前进极性和编码器方向未在本文验证，不按 GPIO 表直接改接或上电。
- 核实是否有能独立切断电机动力的实体急停；零速指令和软件禁动不能代替物理断电。

## 6. 核对来源

下列源码路径相对原工程 `fishbot4wd_v2/`，不是新工作区的文件。

- `src/fishbot.cpp:109`、`src/fishbot.cpp:392`、`src/fishbot.cpp:405`、`src/fishbot.cpp:434`、`src/fishbot.cpp:508`：按键、LED、I²C、四轮引脚、电池采样和串口选择。
- `src/checked_control_io.cpp:4`、`src/checked_control_io.cpp:46`、`lib/Kinematics/Kinematics.cpp:171`：编码器、MCPWM 和轮位顺序。
- `lib/Displays/fishbot_display.cpp:13`、`boards/fishbot_motion_control_four_driver_v2.json:1`：OLED 和 ESP32-S3 板卡配置。
- `docs/TF_SETUP.md:5`、`docs/UBUNTU_STARTUP_GUIDE.md:30`、`AGENTS.md`：安装尺寸、网络端口和历史配置记录。
- [FishROS 雷达转接板公开参考源码](https://github.com/fishros/fishbot-laser-control/tree/656fde403e545d8d28a4b5fc8cdbf68e4b1e1775)：`README.md`、`components/uart_protocol/`、`components/mpwm/mpwm.h`、`components/key/key.c`、`components/led/led.c`。
