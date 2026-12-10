# FishBot 4WD 全系统代码审查与故障诊断报告

审查日期：2026-11-18（北京时间）。范围：当前 Windows 工程、Ubuntu 实际工作空间、已安装依赖、Docker Agent、只读 ROS 图与参数、历史验证文件。

本轮按照用户最新指令只做审查。没有修改生产源码、配置、依赖、板端参数，没有重启 Agent、烧录固件、启用运动或进行标定。新增内容仅为本报告、修复计划及审查证据文件。两台机器的工程均没有 Git 仓库，本轮没有初始化 Git。

## 阅读约定和证据

- **S（源代码证实）**：能从所指文件直接确认实现或保护缺口，不等于已经在机器人上造成故障。
- **R（本轮运行证实）**：2026-11-18 只读采样、参数查询、端口和进程输出。
- **H（历史记录）**：已有 JSON、日志和用户现场观察，不能当成本轮新测量。
- **T（待实验）**：需要带条件的硬件验证；本轮没有执行。
- P0 表示潜在安全后果优先处理，并不表示本轮小车失控；本轮实测门控关闭、所有观察到的速度命令为零。

本报告本地源码根目录为 `E:/ROS2开发/fishbot4wd_v2/`。Ubuntu 固件工程为 `/home/kiki/fishbot4wd_v2/`，真正的 ROS 应用来源主要是 `/home/kiki/fishbot_ws/src/` 和 `/home/kiki/ydlidar_ws/src/`。下文行号针对本次扫描文件；依赖源码行号取自 Ubuntu 已安装副本，不是备份目录。

| 证据文件，均位于 docs/verification/ | 内容 |
|---|---|
| system_audit_runtime_20261118.json | 17:26 左右的 12.04 秒被动收发统计、运行参数、TF、源文件哈希 |
| system_audit_environment_20261118.json | Docker、端口、Agent 日志、实际电机/编码器库源码、工作空间差异 |
| system_audit_dependencies_20261118.json | 已生成 MTU、依赖版本、安装路径解析、IMU 库单位证据 |
| system_audit_followup_20261118.json | UDP 8888 的 inode/进程归属、Arduino UDP 实现、IMU 芯片识别逻辑 |
| system_audit_endpoints_20261118.json | 话题类型/发布者/订阅者/QoS、micro-ROS 支持的发行版配置 |
| system_audit_arithmetic_20261118.json | 按源码公式复核整数截断、时间截断和运动学；**不是硬件测量** |
| system_audit_tests_20261118.json | ROS_DOMAIN_ID=91，五个现有测试文件共 15 项通过 |
| system_audit_source_manifest_20261118.json | 本地 90 个生产工程/工具文件的 SHA-256 基线 |

交付前已按该清单重新计算90个文件哈希，未发现差异；8份本轮JSON证据均可解析。现有15项隔离测试通过，未执行固件构建、刷写或真机运动。报告中的建议代码是待授权设计，不是已实施补丁或已通过编译的实现。

## 第一章：项目总体架构

### 1.1 已核实的系统

```mermaid
flowchart TB
  subgraph ESP[下位机 ESP32-S3 / Arduino / FreeRTOS]
    RX[Twist 接收回调] --> CMD[带临界区的四轮目标快照]
    CMD --> LOOP[控制循环和 500 ms 指令检查]
    PCNT[四路 PCNT 编码器] --> KIN[轮速计算和里程计积分]
    KIN --> LOOP
    LOOP --> PID[四路独立 PID]
    PID --> PWM[MCPWM 5 kHz / H 桥 / 四个电机]
    KIN --> PUB[odom 和 wheel_speeds 发布]
  end
  subgraph VM[Ubuntu 虚拟机 / ROS 2 Lyrical]
    subgraph DOCKER[Docker / host 网络]
      AGENT[micro-ROS Agent Jazzy / UDP 8888]
    end
    LASER[原生 Python ydlidar 驱动 / TCP 8889] --> SCAN[/scan LaserScan]
    ODOM[/odom Odometry] --> OTF[odom TF 转发]
    OTF --> TF[TF 树]
    MODEL[URDF / robot_state_publisher] --> TF
    TF --> SLAM[slam_toolbox]
    SCAN --> SLAM
    SLAM --> MAP[/map OccupancyGrid]
    SLAM --> TF
    MAP --> FRONT[前沿探索器]
    RVIZ[RViz Nav2 Goal] --> BT[Nav2 BT Navigator]
    FRONT --> BT
    MAP --> COST[全局和局部代价地图]
    SCAN --> COST
    BT --> PLAN[NavFn A-star 全局规划]
    BT --> CONTROL[Regulated Pure Pursuit 跟踪]
    COST --> PLAN
    COST --> CONTROL
    CONTROL --> RAW[/autonomy/cmd_vel_raw TwistStamped]
    RAW --> GATE[velocity_gate / 默认关闭]
    SCAN --> GATE
    ODOM --> GATE
    TF --> GATE
    GATE --> TWIST[/cmd_vel Twist]
    MAP --> CLOUD[map_to_cloud / RViz 显示]
  end
  TWIST --> AGENT
  AGENT -->|Wi-Fi UDP / XRCE-DDS| RX
  PUB -->|Wi-Fi UDP / XRCE-DDS| AGENT
  AGENT --> ODOM
  LIDAR[激光雷达 / 雷达转接板] -->|Wi-Fi TCP| LASER
```

Windows 是开发与 VMware 宿主机，ROS 算法运行在 Ubuntu；Docker 只承载此链路的 Agent，雷达驱动、SLAM、Nav2 并不运行在该容器内。未发现当前工程使用 ros2_control、diff_drive_controller 或 EKF 来控制/融合底盘。

### 1.2 本轮实际状态

Ubuntu IP 为 `192.168.1.126`，ROS_DISTRO 为 `lyrical`，Python 3.14.4，内核 7.0.0-43-generic，2 个 vCPU。环境采样可用内存约 11.3 GiB、交换区未使用；不能据此排除过去的计算阻塞，也不能声称本轮内存不足。

| 项目 | 本轮结果 | 结论边界 |
|---|---|---|
| Agent | Jazzy 镜像，host 网络，udp4 --port 8888，restart=always，RestartCount=0 | 容器存活不等于机器人在线 |
| /cmd_vel | 239 条，约 20.02 Hz，239 条均为零 | 上位机门控在输出停车指令；不能证明断电板子收到 |
| /odom、/wheel_speeds、/scan | 12.04 秒均收到 0 条 | 数据不健康；此前用户报告电池没电，不能归因于固件崩溃 |
| /autonomy/gate_status | enabled=false，health_reason=scan_stale | 运动关闭状态已被观察确认 |
| /map | 约 0.5 Hz；294×336；0.05 m/格；已知格 34,174 | SLAM 在重发既有地图，不代表新扫描正在更新地图 |
| SLAM | mode=mapping，restamp_tf=true | 当前是在线 SLAM 模式 |
| Nav2 / gate 上限 | 0.15 m/s、0.30 rad/s；门控时限 1200 秒 | 运行覆盖值，和 YAML 默认 0.07/0.25 不同；当前没有运动 |
| 目标朝向容差 | 实际 0.35 rad | Ubuntu 固件工程目录仍有旧 3.15 配置副本 |

## 第二章：项目文件结构及模块职责

```text
fishbot4wd_v2/
├── platformio.ini                     ESP32 构建、micro-ROS distro 和依赖
├── boards/                           ESP32-S3 板型、core 1、4 MB flash
├── src/main.cpp                      setup、Arduino loop、core 0 通信任务
├── src/fishbot.cpp                    控制/通信状态机、回调、发布和配置服务
├── src/fishbot_config.cpp             NVS 字符串参数、串口命令解析
├── include/                          固件头文件和默认配置
├── lib/Kinematics/                   编码器差分、四轮正逆解、odom 积分
├── lib/PidController/                四路使用的 PID 类
├── lib/MicroRosRwm/                   Wi-Fi UDP / 串口 custom transport
├── lib/Displays/                     OLED；部分代码在控制任务内执行
├── lib/Imu/                          已安装 fishros IMU 库的封装
├── extra_packages/fishbot_interfaces/ FishBotConfig.srv
├── extra_packages/fishbot_description/URDF、固定 TF、odom TF 转发
├── extra_packages/ydlidar_ros2/       Python TCP/串口接收、X2K 分帧和 LaserScan
├── extra_packages/fishbot_bringup/    SLAM launch、slam.yaml、RViz 配置
├── extra_packages/fishbot_autonomy/   Nav2 launch/config、前沿探索、安全门控
├── tools/                            启动、地图保存、观察、诊断和测试脚本
├── maps/                             栅格图与部分 SLAM 序列化文件
├── docs/verification/                历史和本轮证据
└── backups/                          旧代码，仅作备份证据
```

`backup_orig` 在文档中有提及，但本地当前不存在；不能假定回滚材料完整。`backups/` 不能作为运行源码。当前没有 `.git`，多份源码独立存在，已经发生内容漂移。

实际加载依据：`~/fishbot_ws/install/fishbot_description/lib/.../odom_tf_broadcaster.py` 解析到 ws/src；autonomy Python 模块和 navigation.yaml 也解析到 ws/src。SLAM 使用 install 下复制的 slam.yaml。本轮实际依赖代码从 `.pio/libdeps/...` 读取。

以下索引用于展开后文的问题表简称，避免把备份或同名旧副本作为修改入口：

| 后文简称 | 本地实际文件 |
|---|---|
| main.cpp / fishbot.cpp / config.cpp | [src/main.cpp](E:/ROS2开发/fishbot4wd_v2/src/main.cpp)、[src/fishbot.cpp](E:/ROS2开发/fishbot4wd_v2/src/fishbot.cpp)、[src/fishbot_config.cpp](E:/ROS2开发/fishbot4wd_v2/src/fishbot_config.cpp) |
| Kinematics.cpp / .h | [lib/Kinematics/Kinematics.cpp](E:/ROS2开发/fishbot4wd_v2/lib/Kinematics/Kinematics.cpp)、[Kinematics.h](E:/ROS2开发/fishbot4wd_v2/lib/Kinematics/Kinematics.h) |
| PidController.cpp | [lib/PidController/PidController.cpp](E:/ROS2开发/fishbot4wd_v2/lib/PidController/PidController.cpp) |
| MicroRosRwm/...cpp | [lib/MicroRosRwm/micro_ros_transport_wifi_udp.cpp](E:/ROS2开发/fishbot4wd_v2/lib/MicroRosRwm/micro_ros_transport_wifi_udp.cpp) |
| Displays/...cpp / ImuDriver.cpp | [lib/Displays/fishbot_display.cpp](E:/ROS2开发/fishbot4wd_v2/lib/Displays/fishbot_display.cpp)、[lib/Imu/ImuDriver.cpp](E:/ROS2开发/fishbot4wd_v2/lib/Imu/ImuDriver.cpp) |
| odom_tf_broadcaster.py / URDF | [odom_tf_broadcaster.py](E:/ROS2开发/fishbot4wd_v2/extra_packages/fishbot_description/fishbot_description/odom_tf_broadcaster.py)、[fishbot.urdf](E:/ROS2开发/fishbot4wd_v2/extra_packages/fishbot_description/urdf/fishbot.urdf) |
| ydlidar_node.py | [extra_packages/ydlidar_ros2/ydlidar/ydlidar_node.py](E:/ROS2开发/fishbot4wd_v2/extra_packages/ydlidar_ros2/ydlidar/ydlidar_node.py) |
| mapping.launch.py / slam.yaml / mapping.rviz | [mapping.launch.py](E:/ROS2开发/fishbot4wd_v2/extra_packages/fishbot_bringup/launch/mapping.launch.py)、[slam.yaml](E:/ROS2开发/fishbot4wd_v2/extra_packages/fishbot_bringup/config/slam.yaml)、[mapping.rviz](E:/ROS2开发/fishbot4wd_v2/extra_packages/fishbot_bringup/config/mapping.rviz) |
| exploration.launch.py / navigation.yaml | [exploration.launch.py](E:/ROS2开发/fishbot4wd_v2/extra_packages/fishbot_autonomy/launch/exploration.launch.py)、[navigation.yaml](E:/ROS2开发/fishbot4wd_v2/extra_packages/fishbot_autonomy/config/navigation.yaml) |
| velocity_gate.py / safety.py | [velocity_gate.py](E:/ROS2开发/fishbot4wd_v2/extra_packages/fishbot_autonomy/fishbot_autonomy/velocity_gate.py)、[safety.py](E:/ROS2开发/fishbot4wd_v2/extra_packages/fishbot_autonomy/fishbot_autonomy/safety.py) |
| frontiers.py / frontier_explorer.py | [frontiers.py](E:/ROS2开发/fishbot4wd_v2/extra_packages/fishbot_autonomy/fishbot_autonomy/frontiers.py)、[frontier_explorer.py](E:/ROS2开发/fishbot4wd_v2/extra_packages/fishbot_autonomy/fishbot_autonomy/frontier_explorer.py) |
| map_to_cloud.py / verify_mapping.py | [tools/map_to_cloud.py](E:/ROS2开发/fishbot4wd_v2/tools/map_to_cloud.py)、[tools/verify_mapping.py](E:/ROS2开发/fishbot4wd_v2/tools/verify_mapping.py) |

标注“依赖”的文件位于 Ubuntu 的 `/home/kiki/fishbot4wd_v2/.pio/libdeps/fishbot_motion_control_four_driver_v2/<库名>/`；框架 WiFiUdp.cpp 位于 `/home/kiki/.platformio/packages/framework-arduinoespressif32/libraries/WiFi/src/WiFiUdp.cpp`。完整路径及读取内容保存在本轮 JSON 证据中。`~/start_agent.sh` 指 `/home/kiki/start_agent.sh`，不在本地工程根目录。

## 第三章：micro-ROS 通信诊断

### 3.1 三个发行版与 MTU

`platformio.ini:13` 指定 `espressif32@6.8.1`，`:19` 指定 `board_microros_distro=humble`，`:18` 选择自定义传输。Ubuntu 安装的 micro_ros_platformio Git 提交为 `cfee17faffaa532363b7151dd13af6a85c69d3c1`；library.json 的 0.0.1 不能替代该提交号作为版本标识。实际 Arduino 框架目录为 `framework-arduinoespressif32@3.20017.241212+sha.dcc1105b`，不是仅凭平台版本推断。

已安装 `microros_utils/repositories.py:78,94,121,167` 存在 Humble、Jazzy 构建源配置；本轮未找到 Lyrical 源配置条目。主机是 Lyrical，Agent 是 Jazzy，固件工程选择 Humble。这是跨发行版组合，**不是“必然不兼容”的证据**：历史会话创建、odom 和实际移动成功证明其至少曾互通；完整服务和长期稳定性仍需隔离回归。未升级、降级或重新构建依赖。

已生成头文件 `.../micro_ros_platformio/libmicroros/include/uxr/client/config.h:60` 确认 custom MTU=2048；同文件 UDP_PROFILE 的 512 不表示当前 custom transport 仍使用 512。配置保存在 `.pio` 的依赖元数据中，清缓存会丢失；后续应迁入项目可追踪的用户 meta。缓存 `.a` 的存在还会让 builder 跳过重建，修改 distro 字段不代表已重编、更不代表板上固件已更新。

### 3.2 本地端口、目标端口和 Agent 端口

`lib/MicroRosRwm/micro_ros_transport_wifi_udp.cpp:19` 的 `udp_client.begin(locator->port)` 是在 **ESP32 上绑定本地 UDP 端口**。同文件 `:34` 的 `beginPacket(locator->address, locator->port)` 设置发送目的地址和目的端口。Agent 在 Ubuntu 绑定 `0.0.0.0:8888`。

三者可以数值相同，位于不同主机不会因此冲突。历史日志 `192.168.1.123:47138` 表示 Agent 看到的**源端点**，不是 Agent 监听在 47138。源码明确绑定 8888，日志源端口却是 47138；需要结合烧录版本、socket 实际重建路径或网络转换核实，当前没有活动板端包可确认。没有证据时不能直接把本地端口改成 47138 或改 Agent 端口。

### 3.3 errno 98 的确切边界

Agent 日志确实有 `server stopped → bind error errno:98`，也有恢复 `running...` 的记录。errno 98 是本机绑定地址/端口已被占用，不是 ESP32 电机或 PID 错误。

本轮 `pgrep` 看到一个 ros2 包装进程和一个 Agent 二进制，不能把这对父子进程当作两个 Agent。通过容器 `/proc/net/udp` 与 fd 对照，8888 当前只有一个 socket，归属容器 PID 11 的 Agent。Docker RestartCount=0、最近五分钟 Agent 无新日志，均不支持“当前 Docker 正在反复重启”的断言。历史冲突瞬间的占用者和线程行为未保留，确切根因待补证。

`~/start_agent.sh` 每次会 `docker rm -f micro_ros` 后重建，重复执行会主动中断现有服务。脚本没有端口所有者检查、互斥、就绪检查和清晰的失败退出。当前已有容器时不能把此脚本当成无副作用的状态检查。

只读排查命令（本轮未执行任何重启命令）：

```bash
docker inspect micro_ros --format '{{.Config.Image}} {{.HostConfig.NetworkMode}} {{json .Config.Cmd}} {{.RestartCount}}'
docker ps --no-trunc
ss -lunp 'sport = :8888'
pgrep -af micro_ros_agent
docker logs --tail 100 micro_ros
```

普通用户 `ss` 可能看不到 root 进程信息；容器里本轮没有 ss 命令，已用只读 `/proc` 检查代替，未安装工具。

### 3.4 custom transport 与生命周期

已做好的部分：open/close 调用 begin/stop；read 有超时且 delay(1) 让出 CPU；WiFi 开启自动重连与禁睡眠；ROS 实体构建有返回值检查；每次先清零句柄；重连销毁先释放 executor，再处理 timer/service/subscriber/publisher/node/support；连续三次 session ping 失败触发重建；断线使目标无效。

还需处理：

- `setup_fishbot_transport():298-321` 计算了 `setup_success` 却始终返回 true；main.cpp 通信任务也未处理返回值。
- Wi-Fi 等待约 2 秒后函数仍返回 true，未连接和已经就绪的状态混在一起；自动重连开关本身存在，不能声称完全没有 Wi-Fi 重连。
- write 末尾 `udp_client.flush()` 清的是 Arduino UDP 的**接收缓冲**，不是发送完成。已查框架 `WiFiUdp.cpp:270-274`，若尚有缓存回复会被丢弃；是否导致现有丢包需包级验证。
- read/write 忽略 errcode；没有包大小和异常计数。XRCE MTU=2048，而该 Arduino WiFiUDP 发送缓存按 1460 字节处理；大报文可能被拆成独立 UDP 包。odom 的历史报文并未证明超过 1460，不能认定这是已发生的 odom 故障。
- 配置请求/响应字符串在初始 transport setup 分配，不是每次会话重新分配；不能仅凭重连就认定这四块内存不断泄漏。长时重连仍应记录 free heap/最低水位。

### 3.5 话题与端到端收发

| 话题 | 类型 | 实际发布者 → 订阅者 | QoS | 本轮 |
|---|---|---|---|---|
| /cmd_vel | geometry_msgs/msg/Twist | velocity_gate → fishbot_motion_control | RELIABLE depth10 → BEST_EFFORT depth1，兼容 | 约20Hz，均为0；无法证明离线板子收到 |
| /autonomy/cmd_vel_raw | geometry_msgs/msg/TwistStamped | controller_server → velocity_gate | RELIABLE depth10 → RELIABLE depth1 | 另4秒观察无新指令 |
| /odom | nav_msgs/msg/Odometry | fishbot_motion_control → TF/Nav2/gate | BEST_EFFORT；上位机订阅已匹配 | 0条 |
| /wheel_speeds | std_msgs/msg/Float32MultiArray | fishbot_motion_control → 调试工具 | BEST_EFFORT，顺序0/1/2/3，单位mm/s | 0条 |
| /scan | sensor_msgs/msg/LaserScan | fishbot_laser_driver_node → SLAM/costmaps/gate | **驱动发布是 RELIABLE**，订阅多为BEST_EFFORT，兼容 | 0条 |
| /imu | sensor_msgs/msg/Imu | fishbot_motion_control | BEST_EFFORT，实体存在不等于有数据 | 另4秒0条 |

本轮图中能看到 `fishbot_motion_control`，旧文档“micro-ROS 节点在 node list 一定看不到”不适合作为诊断规则。Agent 可保留发现实体，topic list、publisher count 和 session established 都不足以证明实时通信。

H 证据：11月15日五次 Agent 重连测试恢复约3.42～8.58秒；后续60秒 odom 19.93Hz，但最大间隔0.489秒。11月16日短直行有四轮77mm/s反馈且用户看见前移。它们支持历史链路通畅，**不构成本轮 `/cmd_vel` 板端接收确认**。后续需要接收计数/时标及新鲜编码器响应来证明。

## 第四章：ESP32 固件和 FreeRTOS 诊断

`src/main.cpp:30-41` 完成初始化后，将通信任务绑到 core 0，优先级1、栈10240；板型 `boards/fishbot_motion_control_four_driver_v2.json:11` 指定 Arduino loop 在 core 1。`main.cpp:47-50` 每轮 delay(10) 后执行 `loop_fishbot_control()`，是至少10ms加函数执行时间，不是恒定100Hz。

调用链：

1. `callback_twist_subscription_():752` 检查有限值、m/s转mm/s、逆解四轮、在 motion_command_mux 下更新目标与 received_ms。
2. `loop_fishbot_control():446` 在同一临界区取快照；超500ms目标置零；读四编码器；更新运动学；四路 PID；调用 MCPWM 输出。
3. 控制函数随后还执行 ADC、显示刷新、button.tick 和 imu.update，`:480-494`。
4. `loop_fishbot_transport():500` 维护状态机，处理串口和 executor；发布定时器从通信任务运行。

通信与运动已经分任务，不需要未经分析再重写一套双任务结构。速度命令快照已受保护。但 odom、轮速、IMU 数据和部分显示 String 的读写仍跨任务，且配置服务直接改另一核正在使用的 PID。`volatile` 无法解决多字段一致性。

OLED 只在超过1000ms时真正刷新，但仍在控制线程走 I2C。故正常循环会有周期性额外负载；I2C或其他控制函数若阻塞，500ms命令检查也会停止执行，PWM硬件仍保持上次设置。尚无本轮调度抖动/阻塞时间数据，不能宣称已经发生控制失调。任务创建、四路 encoder.init 的返回值没有形成禁动故障路径。

## 第五章：四轮差速运动学诊断

`Kinematics.cpp:197-214,224-239` 的**差速分支正逆解匹配**：

```text
vL = v - omega * L/2    → 0、2轮
vR = v + omega * L/2    → 1、3轮
v  = (v0+v1+v2+v3)/4
omega = (v1+v3-v0-v2)/(2L)
```

这里轮目标是轮缘线速度 mm/s，编码器比例也转换成 mm/s，所以不需要再除轮半径 r；只有改用轮角速度rad/s接口才需要 v/r。上位机 m/s 在回调乘1000，角速度保持 rad/s。不能把用户给的角速度公式直接替换现有线速度公式。

| 代码轮号 | 运动学位置 | 电机IN1/IN2 | 编码器A/B |
|---|---|---|---|
| 0 | 左前 | 5/4 | 6/7 |
| 1 | 右前 | 15/16 | 18/17 |
| 2 | 左后 | 3/8 | 20/19 |
| 3 | 右后 | 46/9 | 11/10 |

引脚与初始化在 `fishbot.cpp:207-214`。表中“位置”是代码约定；实际插头位置、电机极性和编码器方向仍需台架确认，不能靠注释认定接线正确。

静态复核：v=100mm/s、omega=0时四轮均100；v=0、omega=0.25、L=170mm时为[-21.25,+21.25,-21.25,+21.25]；正解可还原输入。没有发现差速公式本身需要整体替换的证据。

历史配置 L=170mm，dspeed_factor=103.13，calib_dx=1.457；本轮未读板端 NVS，不能把历史值写成今日读回值。URDF轮半径0.03m仅作显示近似，不是驱动实际轮径。四轮滑移转向的有效轮距不一定等于尺量轮中心距；需要真实角度对照后再决定修改。

## 第六章：编码器和 PID 诊断

### 6.1 实际编码器库

已读取 Ubuntu 的 `.pio/libdeps/fishbot_motion_control_four_driver_v2/Esp32PcntEncoder/`：

- `Esp32PcntEncoder.cpp:42-61` 用 PCNT 两个通道处理 A/B 相双边沿；不是在 Arduino loop 中软件轮询每个边沿。
- `:5-6,17-30` 在±100边界通过 ISR 累计 `accumu_count`。已经有硬件边界累计，不能说完全没有溢出处理。
- `:117-122` 先读硬件计数，再直接加 ISR 写的 accumu_count，没有一致性保护和错误检查；溢出事件跨越读取可能产生±100脉冲的不一致快照。风险由源码证实，实际出现频率未测。
- 累计值是普通 int；长期有符号溢出及上层32位差分边界未明确处理。
- `:78,84-89` 将1000传给旧PCNT滤波接口，形参名叫us，但不能直接理解为1000微秒；应核对该IDF接口时钟周期单位再测信号。不要盲目调滤波值。
- 应用没有检查 init()/getTicks底层错误，也没有编码器断线、异常跳变和堵转诊断。

### 6.2 两处确定的数值截断

`Kinematics.h:43` speed_factor为uint32，`:47` motor_speed为int16；`Kinematics.cpp:118,132` 的 dt 是uint32，先算 `speed_factor/dt`，小数已经丢失，之后再乘脉冲无法恢复。

按历史factor=103.13×1000的离线计算：

| dt / 脉冲增量 | 当前公式 mm/s | 浮点参考 mm/s | 算术偏差 |
|---|---:|---:|---:|
| 10ms / 10 | 100 | 103.13 | -3.04% |
| 12ms / 12 | 96 | 103.13 | -6.91% |
| 30ms / 30 | 90 | 103.13 | -12.73% |
| 150ms / 150 | 0 | 103.13 | -100% |

这不是小车实测误差，而是相同每秒脉冲率在不同采样周期下会产生不同反馈的静态证据。没有dt=0/异常间隔防护，输出int16又损失小数。**仅在赋值前加(float)不够**，必须在除法前转换并保留浮点结果。

`Kinematics.cpp:150` 的 `(float)(dt/1000)/1000` 还先丢微秒；dt=10999us得到0.010s，而不是0.010999s。后续应使用 `dt * 1e-6` 并定义首次采样、零间隔和超长间隔处理，避免把异常直接吞成零速。

以历史比例计算，10ms窗口一个脉冲约10.313mm/s；omega=0.30时单侧轮速仅25.5mm/s。原地低速旋转只有每窗约2～3个计数，量化对PID影响可能显著。滤波/时间窗要在噪声和响应延迟之间实测选择。

### 6.3 PID

`PidController.cpp:24-47` 是位置式PID，有积分累计限幅±2500和输出限幅，但没有按输出饱和方向冻结积分或回算。error_sum += error没有dt；D=上次误差减本次误差，且没有除dt，和常规正D定义相反。历史kd=0，因此不能把D符号说成已导致本次偏航。

注释写每50ms，调用却是每个Arduino控制循环，至少10ms+I/O；现有ki是“每次调用”的离散增益。改成时间积分后必须换算离散增益的物理含义并重新验证，不能保留同一数值就声称等效。历史kp=.8、ki=.05、kd=0没有在本轮改动。

`fishbot.cpp:786-791` ROS服务只对0和1轮实时更新PID与限幅；串口 `deal_command():259-283` 对kp/ki/kd更新四轮。这是确定的接口行为差异；运动中还可能跨核改一半参数。应先在禁动状态通过配置快照统一四轮，再安排实验。

现有reset保留增益、清运行状态的修复已存在。目标零时直接PWM=0，并不继续闭环到轮速零。实际制动模式取决于H桥；依赖库 `Esp32McpwmMotor.cpp:50-77` 只控制两个输出，`stopMotor():46` 还是空函数，但当前停车调用路径用的是updateMotorSpeed(0)，不能把空stopMotor说成当前停车根因。

## 第七章：直线偏移和旋转过冲原因分析

按证据强弱分层，不能给出单一“根因已找到”的结论：

| 因素 | 当前判断 | 下一项能区分原因的数据 |
|---|---|---|
| 轮速整数截断/低速量化 | S，已确认，随dt变化 | 原始四路计数、dt、float参考轮速 |
| ROS在线调PID只生效两轮 | S，已确认；是否近期触发未知 | 每轮生效参数与更新途径 |
| 不恒定周期下离散I/D | S，已确认 | 控制周期直方图、PWM和目标/反馈曲线 |
| 接线、编码器极性 | T | 抬轮台架逐轮方向和计数符号 |
| 左右轮径、轮胎摩擦、载荷差 | T | 各轮实际周长、架空与落地对照 |
| 四轮侧滑与有效轮距 | T | 左右转90/180度外部角度与轨迹 |
| 电池电压和压降 | 用户先前报告没电；没有今日负载电压 | 满电/低电下电压、轮速/PWM和掉线时间 |
| RPP先转向策略 | S，方向误差>0.6rad时可先转后走 | raw指令、实际yaw、跟踪状态 |
| IMU辅助角度 | 当前不能作为有效参照 | 芯片识别、单位、轴方向、频率与独立参考 |

历史77mm/s四轮峰值相同，不证明整段时序一致或实际轮缘速度相同；轮速测量共享相同数学误差。历史odom最大位移也不等于实际行驶路程。八项标定实验的目的、条件、数据、判断和参数见修复计划；本轮均未执行，不自动重复用户此前取消的标定。

## 第八章：ROS 2 里程计和 TF 诊断

编码器反馈链：PCNT → getTicks → update_motor_ticks → kinematic_forward → update_bot_odom_ → callback_sensor_publisher_timer → /odom 与 /wheel_speeds → 上位机TF与Nav2。`calib_dx/dyaw` 只在里程计正向结果乘入，不能把它们解释为已经修正了电机逆解指令。

TF职责：

```text
map → odom              当前由 slam_toolbox 提供；未来静态地图模式交给 AMCL
odom → base_footprint   fishbot_odom_tf_broadcaster
base_footprint → base_link (z=0.075)
base_link → laser_frame (x=-0.09,y=0,z=0.070)
上述固定变换及固定车轮模型由 robot_state_publisher 提供
```

雷达离地合计0.145m；车长0.28m、宽0.185m来自用户近似测量。前/左方向此前纸箱对照验证支持yaw=0，但安装高度和位置精度仍应测量。不能通过改URDF高度伪造低障碍检测。

确定的问题：

- odom计算在控制核、发布在通信核，`fishbot.cpp:697` 读取 `kinematics.odom()` 时没有统一的位姿/轮速快照。odom()还根据yaw写四元数，多个字段可能跨两个采样时刻。
- 消息时间戳取发布时刻，非明确采样时刻；上位机 `odom_tf_broadcaster.py:21-25` 再改成接收时刻。消息与TF的采样语义发生变化；延迟在运动时变成位姿误差。不能把restamp当作完成时钟同步。
- odom协方差数组在全局对象中起始为零，回调没有设置估计值。当前没有EKF，因此不会凭空获得融合精度；将来接入滤波前需据测量设置。
- /joint_states没有发布者，URDF车轮是fixed，因此本项目没有轮关节状态动画；这不阻断固定车体/雷达TF，不应假定必须先加joint_states才能建图。
- 话题发现中有两个slam_toolbox TF发布端点，**不证明两套SLAM进程或同一TF边重复发布**。本轮只有一个被观察到的SLAM主进程；需要按GID和具体父子边验证。

本轮没有新odom→base TF，符合odom无新样本；静态TF时间戳很旧是正常的静态变换语义。map→odom仍在发送，也不能据此证明底盘定位有效。

IMU旧结论纠正：实际fishros库 `MPU6050_light.cpp:34-77` 会识别MPU6050和LSM6DS3；不能仅凭类名认定不支持板上芯片。封装 `lib/Imu/ImuDriver.cpp:86-93` 把库getGyro值的度/秒、getAcc值的g直接填到ROS IMU字段，单位确实不符。当前没有可用数据验证芯片、量程、轴向、零偏，不建议现在部署EKF。

## 第九章：SLAM 建图诊断

当前启动 `mapping.launch.py:28-33` 使用online_async_launch及自定义slam.yaml。关键配置为 `/scan`、base_footprint、odom、map；5cm栅格；map更新2秒；TF发布0.05秒；transform_timeout=.3；tf_buffer_duration=30；最小移动0.10m/0.10rad；启用扫描匹配和回环。没有证据要求提高频率或改成更细栅格。

当前运行restamp_tf=true、min_pass_through=1；Ubuntu固件工程中的旧副本仍为false/2，重新同步错误方向会回退。odom转发也在restamp；激光驱动 `ydlidar_node.py:1374` 无条件将scan stamp设为发布当前时刻，再写正time_increment。LaserScan头本应对应首束采集时刻，收到一整圈再盖当前时间会把扫描时间轴推后。再加TCP缓存、排序和反向数组，需要明确首束角度、扫描方向、实际采样顺序和时标，不能只把接收时间减去平均scan_time就假定精确修好。

已安装驱动设置laser_type=2，即代码中的X2K解析分支；Wi-Fi TCP8889、115200参数及历史8m扫描已被确认。硬件铭牌本轮未检查，商品名不足以证明真实测距协议；本轮没有改雷达型号或解析参数。驱动已有长度/校验重同步、EOF和5秒无字节重连、每3秒网络诊断。不能再把旧struct.unpack异常当作当前尚未修复的唯一问题。

H：`static_recovery_20261117.json`：scan11.09Hz、odom20.00Hz、最大扫描间隔.174秒、641次TF成功/0失败。`SESSION_2026-11-17.md`与日志中也有持续运行时向过去外推、目标执行中断。两组证据说明“某次静止正常”与“长时运动稳定”是不同验收。

R：本轮雷达日志transport=None且bytes/3s=0，地图仍以0.5Hz重发，地图stamp约落后19.9小时；当前不能进行建图质量评价。静态地图旧stamp也不一定无效，在线建图必须结合scan和更新内容判断。

建议顺序：先控制数值/时间与真实scan链路，再固定低速和环境收集墙体、回环数据；最后根据残差、CPU和地图误差调整匹配/回环阈值。没有实测支持时不修改min_pass_through、分辨率或超时来掩盖问题。

## 第十章：Nav2 导航诊断

`exploration.launch.py:21-38` 仅启动controller_server、planner_server、bt_navigator、生命周期管理、velocity_gate和frontier_explorer。行为树 `config/exploration_tree.xml` 只做1Hz规划和FollowPath；没有调用Behavior Server、盲后退、spin恢复，这不是缺一个无条件应开启的节点。

- 全局规划器：NavFn，use_astar=true，allow_unknown=false，禁止部分路径。
- 控制器：Regulated Pure Pursuit，非DWB。固定前视0.3m，use_velocity_scaled_lookahead_dist=false；因此当前lookahead_time/min/max并不代表正在随速度自动调整前视。
- rotate_to_heading=true、阈值0.6rad，方向差大时先原地转是配置行为。目标xy容差0.15m、yaw0.35rad；不能把“只转”全部归于电机故障，必须看raw/output/实际轮速。
- 控制15Hz，门控20Hz；局部代价地图8Hz/3m窗口，全球2Hz，分辨率5cm；这些频率本身不能证明延迟合格。
- footprint为28×18.5cm矩形，padding4cm，inflation_radius=.35m。前沿算法采用.235m/.18m几何阈值，其“可达”不等同于Nav2全局代价地图可达；历史规划失败需检查两种可达空间，而非直接缩小安全距离。
- raw为TwistStamped；gate核验stamp、拒绝倒车、加速度限幅再输出Twist。线加速度.10m/s²使0→.15约需1.5秒，这是命令斜坡计算，不是实测响应延迟。
- 门控过期：scan接收>.4秒、odom接收>.4秒、消息stamp>.5秒、raw接收>.25秒等归零，属于保护，不能为了让车走取消。
- gate障碍包络同时检查当前请求和上一输出，已有减速包络修复。前向距离近似 `.14+.09+v*.5`，转向半径.235m；不是根据实测制动距离推导出的通用安全保证。

**静态地图导航缺口已确认**：当前launch没有map_server/AMCL，RViz配置也没有2D Pose Estimate工具。保存PGM/YAML不等于重启后已经定位。后续需独立导航模式，明确SLAM与AMCL只允许一个拥有map→odom，并保留速度门控。

**保存地图显示的确定问题**：map_to_cloud.py:16 发布/map_cloud使用VOLATILE，mapping.rviz:20-34订阅也VOLATILE。map_server通常只在激活/加载时发布地图，转换器收到后只发一次；晚启动RViz就可能错过。在线SLAM周期重发掩盖了该问题。之前“先转点云、再开RViz”的静态地图步骤不保证能显示，应修为两端TRANSIENT_LOCAL或由转换器周期重发缓存。不能以此误判地图文件损坏。

## 第十一章：安全保护机制诊断

| 要求 | 当前实现 | 结论 |
|---|---|---|
| 指令超时停车 | 控制任务独立检查500ms，目标归零、PWM归零 | S/H存在；不等于机械停车时间≤500ms |
| Agent/Wi-Fi掉线 | 会话失败重建+指令超时，host gate数据超时 | S存在；硬件停距和控制线程阻塞需测 |
| 上电默认停止 | 全局目标初始0，fresh命令才驱动；gate初始false | S存在 |
| 非有限速度拒绝 | 板端回调及gate均检查 | S存在；板端有限但超大速度仍缺硬限值 |
| PID限幅 | 每路输出限幅，值来自NVS | S存在；未限制配置本身为有效物理范围 |
| 编码器异常/堵转/超速 | 没有应用级故障状态与锁存 | S缺口，需P0处理潜在后果 |
| 电池电压 | GPIO14 ADC读数主要显示；没有ROS电量诊断/低电停机策略 | S缺口；阈值须有电池规格和测量 |
| 可靠急停 | host SetBool禁动；现场可断电；未见接入固件的独立急停链路 | 不能等同硬件急停；接口方案需原理图 |
| 控制任务自身阻塞 | watchdog与OLED/IMU在同一任务 | 500ms软件检查不能覆盖自身卡死 |
| 数据恢复后重新授权 | 显式关闭会清命令；临时health/command_stale只输出0，不清enabled | 数据恢复且新鲜raw继续到来时可自动继续旧目标 |
| /cmd_vel唯一控制源 | gate只在启用时检查其他发布者 | 启用后新发布者仍可能直接绕过host gate |
| 低矮/透明障碍 | 只有单平面激光数据 | 未观测到的近地障碍无法靠代价地图参数补出 |

P0是上述缺口在特定故障条件下的潜在危险，不是对本轮事故原因的确认。历史500ms测试末段轮速零、odom位移约.03775m，未给精确停止响应分布或外部制动距离，不能声称急停机制完整。

低矮椅子底座碰撞有用户现场证据。约14.5cm扫描平面可能看不到横杆；事发时scan/位姿/输出不足以唯一确定原因。降低速度、增加膨胀或修改max_obstacle_height均不能生成未测到的障碍。用户暂不增加传感器的选择保留，只能把这类障碍移出允许测试区域，不能承诺全环境动态避障可靠。

## 第十二章：问题优先级清单

以下每项的“建议代码”索引指向第十五章，均为**未应用的审查示例**；T测试须在后续明确授权后执行。一个编号可在后续拆成独立提交，不能据本表批量修改。

| ID/等级 | 问题名称；证据 | 文件、函数和行号 | 当前实现 → 原因/可能影响 | 建议/代码索引 | 验证方法 |
|---|---|---|---|---|---|
| F01 P0 | 控制任务卡住时PWM可能保持；S/T | main.cpp:47；fishbot.cpp:446,480-494；fishbot_display.cpp:33 | 超时检查和I2C在同一任务 → 自身阻塞期间不能刷新停车输出 | 隔离非控制I/O、任务健康监测；C01 | 台架故障注入/定时脉冲测周期与实际输出，不落地试卡死 |
| F02 P0 | 编码器失效/堵转/越限缺少故障锁存；S/T | fishbot.cpp:207-221,464-478；fishbot_config.cpp:66 | 反馈失效时PID可继续推到限幅，输入和限幅配置未按物理能力校验 | 故障状态机、有效参数和双层限幅；C02 | 模拟失效、超限、恢复，必须保持禁动；阈值由实验决定 |
| F03 P0 | 保护清除后可能继续旧导航；S | velocity_gate.py:95-149 | health异常只归零，enabled仍真；已有BT可持续给新raw → 未重新授权即可恢复运动 | 严重健康故障锁存、清raw并取消目标；C03 | 隔离域断scan/odom后恢复，确保无显式重启不输出非零 |
| F04 P0 | 单平面雷达近地盲区；S/H/T | safety.py:25；navigation.yaml:84-94；URDF:20 | 所有障碍判断依赖/scan → 低横杆可能不可观测 | 明确允许环境，必要时真实测距硬件接入；C04 | 电机禁动下低横杆/高纸箱对照；盲区存在则不通过全环境避障 |
| F05 P1 | UDP8888历史绑定失败；R/H | ~/start_agent.sh:8-17；Agent日志UDPv4AgentLinux.cpp | EADDRINUSE已证实，确切占用者未证实；脚本总是重建服务 | 端口归属取证、互斥和幂等启动；C05 | 保存瞬间ss/proc/日志和容器事件，再隔离复现；不直接换端口 |
| F06 P1 | 初始化失败被忽略；S | fishbot.cpp:298-321；main.cpp:20,34；fishbot.cpp:211-214 | setup始终true，任务/encoder初始化结果未检查 → 故障不能阻止运行 | 逐级检查、禁动错误态；C06 | 用替身返回失败，确保不创建有效运动状态 |
| F07 P1 | 四轮ROS配置只更新两轮；S | fishbot.cpp:777-791；串口259-283 | 在线PID更新路径不一致且跨核 → 同侧前后轮控制不同 | 控制任务统一应用四路配置快照；C07 | 四路参数读回和仿真闭环；不得靠实际运动验证错误配置 |
| F08 P1 | 静态地图定位导航未接通；S/R | exploration.launch.py:21-38；mapping.rviz:106-110 | 仅在线SLAM模式，无map_server/AMCL/初始位姿工具 | 独立导航launch、生命周期、初始位姿检查；C08 | 仅加载地图与定位回放，单一map→odom，规划成功但运动关闭 |
| F09 P2 | 编码器轮速整数截断和dt异常；S/算术 | Kinematics.cpp:118-134；Kinematics.h:43,47 | 先整数除法、int16保存、无dt检查 → 测速随调度偏差，异常间隔可报0 | 浮点全链路、显式dt/首次采样策略；C09 | 正负计数/多dt/边界/无穷值的离线用例；比对原始计数 |
| F10 P2 | PCNT累计快照可能不一致；S/T | 依赖Esp32PcntEncoder.cpp:17-30,117-122；.h:33 | ISR累计与硬件计数无协调 → 边界可能±100跳变；无错误返回 | 同步事件状态与累计读取，评估保留IDF4.4的实现；C10 | 人工构造溢出交错、外部脉冲计数比较，不能只加volatile |
| F11 P2 | PID时间基准和抗饱和不完整；S/T | PidController.cpp:20-45；main.cpp:49 | 不用dt、D符号相反、仅积分夹紧 → 调度变化改变有效I/D | 先稳定周期/量化，再换算dt增益与条件积分；C11 | 同物理时间不同采样周期响应一致；饱和退出、反转、低速实验 |
| F12 P2 | 里程计积分时间精度与快照竞态；S | Kinematics.cpp:147-184,248；fishbot.cpp:697 | dt截成ms、跨核读写多字段 → 数值偏差或混合时刻 | 微秒浮点dt、采样快照、稳定SE2积分；C12 | dt对照、并发压力下姿态一致、arc/直线积分离线对照 |
| F13 P2 | odom/scan/TF时间语义不一致；S/H | odom_tf_broadcaster.py:21-25；ydlidar_node.py:1374-1376 | 发布/接收重打戳 → 延迟未被测量、扫描可能与TF错位 | 记录采样/接收/发布时刻并恢复一致时间轴；C13 | bag回放扫描首末束TF、时间延迟分布、运动墙体对照 |
| F14 P2 | UDP写时清接收缓冲及包长边界；S/T | MicroRosRwm/...cpp:27-48；框架WiFiUdp.cpp:192,270 | flush会清RX；2048MTU与1460发送缓存不同 → 条件性丢回复/拆包 | 查包边界和缓存后调整；独立local_port；C14 | fake transport+包捕获；长度/回复残留边界；证明不回退odom MTU |
| F15 P2 | IMU单位和协方差不完整；S/T | ImuDriver.cpp:86-93；fishbot.cpp:689-743 | 度/s和g直接发布，odom协方差未设置 → 未来融合尺度错误/过度信任 | 芯片身份确认、SI转换、轴向和实测协方差；C15 | 静止重力约9.81m/s²、已知角速度和方向；未通过不得接EKF |
| F16 P2 | 前沿可达性/计算与Nav2不一致；S/H/T | frontiers.py:42-113；frontier_explorer.py:100-158 | Python全图搜索，安全几何与costmap不同 → 回调阻塞或目标被NavFn拒绝 | 计时后优化、候选规划验证；C16 | 保存大图离线耗时、候选规划结果及回调延迟；不能缩小安全距离硬过 |
| F17 P2 | 静态地图晚开RViz会错过点云；S | map_to_cloud.py:15-17,55；mapping.rviz:20-34 | VOLATILE单次发布，无缓存重发 → 空白显示 | 两端TRANSIENT_LOCAL或周期缓存；C17 | 无新map情况下反复晚启动RViz，必须看到同图 |
| F18 P2 | verify_mapping通过条件遗漏关键指标；S | tools/verify_mapping.py:86-90 | 不约束odom频率、scan最大间隔，允许部分TF失败 → passed可掩盖间歇停更 | 分开感知/运动就绪/地图质量，不只一个passed；C18 | 纯输入边界测试：odom=0、gap>.4、TF缺失不可成为运动ready |
| F19 P3 | 配置服务应答写错、ROS字符串长度未更新；S | fishbot.cpp:803-805 | response.value写的是request.key，sprintf未维护size → 错误/空应答 | 使用ROSIDL字符串赋值、检查保存结果；C19 | 禁动下独立服务序列化与超长字符串边界测试 |
| F20 P3 | 多副本漂移、依赖和构建不可重现；S/R | platformio.ini:20-28；Ubuntu root/ws/install差异 | Git依赖未锁、MTU藏.pio、无版本库 → 重部署可能回退已修功能 | 指定权威来源、保存依赖hash、项目meta和备份；C20 | 三处hash对照、隔离干净构建并比对生成配置 |

当前不发布传感器数据是R状态，电池原因来自用户先前报告，不另列成“代码缺陷”。缺少硬件急停、低电压策略、实际制动模式和固件烧录身份，属于F01/F02/F04后续验证边界，不能假称已配齐。

## 第十三章：分阶段优化计划

完整计划见 [FISHBOT_4WD_FIX_PLAN.md](E:/ROS2开发/fishbot4wd_v2/FISHBOT_4WD_FIX_PLAN.md)。顺序为：

1. 固定证据和权威版本；恢复电量后先做静止状态观察，不自动放行。
2. 通信/Agent只处理经取证确认的问题；保留Humble/Jazzy/Lyrical组合直到兼容性回归有结果。
3. 故障锁存、输出硬限幅、任务健康和配置安全，先替身/台架验证。
4. 四轮统一参数、编码器快照、浮点测速/时间、里程计快照；每次独立修改和构建。
5. 再测周期和电机响应，辨识PID与有效几何；不猜新增益。
6. 修正时间链并验证雷达，再研究SLAM匹配与大地图前沿计算。
7. 建立静态地图定位导航模式，最后用相同路线验证跟踪和障碍响应。

本轮没有实施上述修改。后续任何修改、烧录、运动实验均等待用户明确授权；这来自用户最新任务“本轮任务只完成审查、诊断、报告和修复计划”的要求。

## 第十四章：需要用户提供的硬件信息和实验数据

现在不要求为了报告启动小车。后续按阶段补齐：

| 信息/数据 | 为什么需要 | 当前是否具备 |
|---|---|---|
| 电池串数/化学体系/容量/BMS；满电和带载电压 | 低压保护阈值与响应对照 | 无规格；仅用户报告曾没电 |
| H桥具体芯片/原理图/使能、制动真值表 | 判定零PWM是滑行还是制动，设计急停 | GPIO已知，驱动电气特性未知 |
| 四个轮的实际线缆位置、极性和周长 | 验证软件0/1/2/3映射及轮径差 | 只有代码约定和车体粗测 |
| 编码器PPR定义、减速比、四倍频后的每轮计数 | 把历史合并factor拆解核验 | dspeed_factor历史值已知，物理分项未知 |
| 雷达铭牌/当前板型、扫描平面实测高度 | 解析协议与盲区核验 | 驱动X2K分支已确认，铭牌未查 |
| IMU WHO_AM_I、量程寄存器、安装方向 | 判断实际芯片和SI尺度 | 库支持两种芯片；无当前有效样本 |
| 四轮target/ticks/dt/speed/PWM、电压的同时间序列 | PID、丢计数、同侧差、响应分析 | 现有/wheel_speeds不足以提供全部信息 |
| 外部尺量距离、横向偏移、真实90/180度转角和停距 | 防止拿轮式odom自证准确 | 单次约.705m历史尺量，未完成精度验收 |
| 同步/scan,/odom,/tf,/tf_static,raw,cmd和导航状态bag | 对照延迟、地图重影、路径误差 | 有历史摘要和日志，缺完整同场景bag |
| 漂移与过冲发生的电量、地面/载荷、目标速度 | 区分机械、电源与软件问题 | 尚不能定量比较 |

IMU数据不合格前，计划里的“IMU和编码器角度对照”只能使用外部独立角度参考，不能虚构融合效果。用户之前不做标定复验的决定仍有效；本报告只提出实验，不自行执行。

## 第十五章：建议修改的具体代码及修改理由

下列均为设计示例，**未写入源码、未编译、未部署**。有名称的新增函数/结构体只表示拟新增接口，不能直接粘贴后认为可以编译。具体阈值必须有测量或硬件规格；不提供猜测PID、安全速度或低电阈值。

### C01 / F01：确定性控制与监测

```cpp
// 设计示意：先确定周期和I/O最坏耗时，再替换delay方式。
TickType_t next = xTaskGetTickCount();
for (;;) {
    vTaskDelayUntil(&next, period_ticks);
    // 只做有界的目标快照、反馈采样、故障判断、PID与PWM。
    // OLED、NVS、网络和可能阻塞的I2C移到非控制任务。
    control_step();
}
```

period_ticks需测量后设定，control_step是拟拆分函数。任务看门狗、硬件使能/急停与H桥动作必须另行设计并验证，不能只靠另一个也会阻塞的软件线程承诺安全。

### C02 / F02：故障锁存和硬限幅

```cpp
// 伪代码：limits来自已验证硬件能力；不得把示例当成已存在接口。
if (!config_valid || !feedback_valid || stall_fault || overspeed_fault) {
    latched_fault = true;
}
if (latched_fault || !command_fresh) {
    request_validated_stop_mode();
} else {
    pwm = clamp_finite_pwm(pid_output, validated_pwm_limit);
}
```

在NVS写入前验证finite、正轮距、有效factor、PID参数和PWM范围；堵转判断结合目标、PWM、反馈、启动宽限和电压。速度/电压阈值未经辨识不填写。驱动层再次约束合法占空比；stopMotor空实现应根据电气真值表补齐或明确不使用。

### C03 / F03：严重健康故障后必须重新启用

```python
# 拟新增流程；obstacle停车是否锁存与严重传感器故障分开定义。
if self.enabled and critical_health_fault:
    self.enabled = False
    self.command_time = 0.0
    self.vx = self.wz = 0.0
    self.fault_reason = health_reason
    self.publisher.publish(Twist())
    # 由导航监督层取消当前目标；恢复数据不会自动重启目标。
```

对长期健康故障和通信恢复制定明确策略。保留现有SetBool服务；显式true还要检查故障已消除、没有其他速度源，并要求全新指令。严重停车保留立即归零语义，不能被舒适减速斜坡拖延。

### C04 / F04：不可观测障碍不靠参数解决

```python
# 概念条件，不代表项目已安装低位传感器。
motion_ready = sensor_health_ok and permitted_test_environment
# 若环境包含激光不可见低障碍，当前硬件不能证明motion_ready。
```

现场约束不能自动由这个布尔量真实检测。若将来授权增加传感器，先核实电源、接口、安装和覆盖，再实现代价地图/独立停车链路；不凭空分配GPIO。

### C05 / F05：Agent启动幂等与端口归属

```bash
# 拟新增启动器的前置检查片段；此处仅查询，不创建/删除容器。
set -euo pipefail
exec 9>"${XDG_RUNTIME_DIR:?}/fishbot-agent.lock"
flock -n 9 || exit 75
docker inspect micro_ros --format \
  '{{.State.Running}} {{.Image}} {{.HostConfig.NetworkMode}} {{json .Config.Cmd}}'
ss -H -lunp 'sport = :8888'
```

后续分支须核对容器的实际Image ID、参数、网络与socket所有者：匹配则复用；冲突则报告并退出；不存在才走独立的创建路径。以上不是完整启动脚本，容器不存在时还需显式处理inspect退出码。所有启动入口使用同一把锁才能避免彼此竞态。保留当前镜像digest、host网络和8888；先证实冲突根因，再处理重建线程/socket。检查命令见第三章；没有现成证据支持改镜像。

### C06 / F06：处理真实初始化失败

```cpp
// setup_fishbot_transport() 应返回实际选择路径的结果：
if (config.microros_transport_mode() == CONFIG_TRANSPORT_MODE_WIFI_UDP_CLIENT)
    return microros_setup_transport_udp_client_();
if (config.microros_transport_mode() == CONFIG_TRANSPORT_MODE_SERIAL)
    return microros_setup_transport_serial_(Serial);
return false;
```

调用者还需检查并进入等待/禁动状态；Wi-Fi异步连接中应与致命初始化失败分开。encoder.init和xTaskCreatePinnedToCore返回值同理，不应仅修return而调用者继续忽略。

### C07 / F07：四轮参数同一控制时刻生效

```cpp
// 参数先在通信任务校验并传递快照，在控制任务中统一应用：
for (int i = 0; i < 4; ++i) {
    pid_controller[i].update_pid(params.kp, params.ki, params.kd);
    pid_controller[i].out_limit(-params.pwm_limit, params.pwm_limit);
}
```

params是拟新增快照。需要定义配置更新时如何停机/清积分；不能仅在通信回调把2改成4就宣称跨核竞态解决。

### C08 / F08：静态地图模式的职责声明

```text
已有底盘/雷达/description
  + map_server(yaml_filename=实际存在的地图)
  + AMCL(scan_topic=/scan,base=base_footprint,odom=odom,map=map)
  + 单独的定位lifecycle manager
  + 现有Nav2 planner/controller/BT与velocity_gate
  + RViz初始位姿工具
  - 在线mapping与frontier自动目标
```

这是拟新增启动结构，不是可直接运行的现成launch。AMCL的运动模型、噪声和QoS在轮式误差已测量后设置；初始定位通过前门控保持关闭。map_server需configure/activate；SLAM和AMCL不可同时发布map→odom。

```python
# 拟新增launch中的节点片段；map_yaml和amcl_config需先声明并验证路径。
Node(package='nav2_map_server', executable='map_server', name='map_server',
     parameters=[{'yaml_filename': map_yaml, 'use_sim_time': False}]),
Node(package='nav2_amcl', executable='amcl', name='amcl',
     parameters=[amcl_config], remappings=[('scan', '/scan')]),
Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
     name='lifecycle_manager_localization',
     parameters=[{'autostart': True, 'node_names': ['map_server', 'amcl']}]),
```

### C09 / F09：浮点测速与异常间隔

```cpp
// 前提：delta_ticks已由安全快照/回绕策略得到，dt_us合法。
const double speed_mmps = static_cast<double>(delta_ticks)
                         * static_cast<double>(speed_factor) / dt_us;
```

motor_speed成员也要改为float/double，返回及序列化一致；首次采样只建立基线，dt为零或超过已验证上界时报告故障。不能简单强制dt=1导致巨大速度。32位micros正常回绕可用无符号差计算；不能把现有uint32差在正常周期下自动处理回绕的行为误判为必然71分钟出错。

### C10 / F10：PCNT快照

```cpp
// 接口设计示意，不是现成PCNT API：
bool read_encoder_snapshot_checked(int64_t &ticks);
```

实现须联合处理PCNT硬件值、pending越界事件、ISR累计和临界区/原子语义；仅将accumu_count标成volatile不够，简单关中断也不一定处理已经发生但未入ISR的硬件越界。先在当前IDF版本完成边界模型与测试，不能只为该问题升级ESP-IDF。

### C11 / F11：带时间的PID和条件积分

```text
I_candidate = I + error * dt
D = (error - previous_error) / dt
u_candidate = Kp*error + Ki*I_candidate + Kd*D
若输出未饱和，或本次积分方向能使输出退出饱和，则接受I_candidate
否则冻结本次积分；最终执行合法输出限幅
```

这是算法示意。原ki以“每次调用”计，须基于已测有效周期换算初值并验证。D应加滤波并避免目标阶跃冲击；当前kd=0不随意增大。死区/前馈按四轮和两个方向辨识，不能凭空添加固定PWM补偿。

### C12 / F12：时间精度与一致快照

```cpp
const double dt_s = static_cast<double>(dt_us) * 1e-6;
// 控制任务计算完成后发布一份包含采样时间、四轮速度和odom的快照；
// 通信任务仅复制该快照，四元数与位置来自同一采样，不在读取时改写。
```

弧线积分可采用中点/精确SE2更新；差速vy=0并不意味全局y恒为零。当前麦轮分支的坐标变换符号应单独审查，不在本轮差速任务里无关重构。

### C13 / F13：时间链路

```text
编码器：单调采样时间 → 已校验epoch映射 → odom.header.stamp
TF：保留同一有效采样时刻，不无条件改成接收当前时刻
雷达：确认一圈采样时间/方向 → 首束时间 + 真实束间隔
诊断：单独记录接收/发布时刻与延迟，不替换采样语义
```

直接删除restamp可能使现有TF报错更明显，所以先离线回放和记录延迟，再逐边切换；不能用调大超时掩盖未知时间差。

### C14 / F14：UDP读写边界

```cpp
// 候选修改：write完成后不调用会丢弃RX的flush；设置真实errcode。
// 通过长度检查确保一个XRCE报文按当前协议对应完整UDP数据报。
// 单独命名local_port与agent_port，是否改变数值先核对板上版本。
```

先验证open/close与WiFiUDP缓存行为及大包测试；不要把custom MTU改回512，也不擅自改变现有协议。历史源端口差异先记录来源和固件身份。

### C15 / F15：IMU单位和协方差

```cpp
imu.angular_velocity.x = gyro_x_deg_s * (PI / 180.0);
imu.linear_acceleration.x = accel_x_g * 9.80665;
// y/z同样转换；轴向/量程必须先核验，不凭名字推断。
```

先确认芯片、量程寄存器和库输出尺度，之后采静止/运动数据估计协方差，不能把任意小对角阵当作实测。IMU未启用时不要让一个存在的topic代表“融合已工作”。

### C16 / F16：前沿计算与规划

```python
# 拟新增测量与过期结果保护；snapshot、find_candidates为待定义接口。
started = time.monotonic()
candidates = find_candidates(snapshot.grid, snapshot.pose)
elapsed_s = time.monotonic() - started
if snapshot.version == current_map_version:
    queue_candidates_for_plan_validation(candidates)
record_frontier_duration(elapsed_s, snapshot.version)
```

候选需在已知安全空间生成，再异步调用ComputePathToPose验证；目标有效性还应结合位姿变化和计算耗时。若采用后台计算，使用有界worker和快照，worker不直接操作ROS句柄。避免无限重试同一不可达区域；没有候选不等于建图完成。当前disabled时不计算候选，所以启动指南中要求disabled的candidate_count>0与现代码不符，应更新就绪判据。

### C17 / F17：地图点云晚订阅

```python
cloud_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
self.publisher = self.create_publisher(PointCloud2, '/map_cloud', cloud_qos)
```

同时把RViz MapCloud的Durability Policy设为Transient Local；两端必须配套。或保留volatile但定时重发缓存，在参数和性能允许下二选一；不改变用于规划的/map。

### C18 / F18：分开验证目标

```python
# 示例阈值依据现有门控，不代表最终硬件验收容差。
motion_ready = (scan_hz >= 8 and odom_hz >= 18
                and scan_max_gap_s < 0.4 and scan_tf_failed == 0
                and fresh_stamps and nav_active and not fault_latched)
```

还需检测odom最大间隔、从末帧到观察结束的尾部停更、样本数量与置信区间。保存地图可读、SLAM在线、可安全运动和地图几何合格应是不同结论。

### C19 / F19：合法ROSIDL字符串应答

```cpp
rosidl_runtime_c__String__assign(&res_in->key, req_in->key.data);
rosidl_runtime_c__String__assign(&res_in->value, req_in->value.data);
```

需要添加相应头文件并检查赋值返回值；返回请求值只表示确认内容，不等于已保存/已生效。应另行确定错误返回约定，维持当前服务类型兼容，不使用sprintf伪造字符串长度。

### C20 / F20：可重复部署

```ini
; 拟新增PlatformIO项目选项；本轮未写入platformio.ini。
board_microros_user_meta = microros_user.meta
```

```json
{
  "names": {
    "microxrcedds_client": {
      "cmake-args": ["-DUCLIENT_CUSTOM_TRANSPORT_MTU=2048"]
    },
    "rmw_microxrcedds": {
      "cmake-args": ["-DRMW_UXRCE_MAX_TRANSPORT_MTU=2048"]
    }
  }
}
```

这是拟新增microros_user.meta的片段；应与板型现有实体容量配置合并，不能覆盖丢失原来的publisher/service容量。已安装extra_script.py读取microros_user_meta选项；仍须在隔离构建中核对合并行为、生成头文件和实际链接库，缓存库不会因修改meta自动证明已经重建。

```text
记录权威源码和原始参数 → 备份及SHA256 → 明确目标提交/依赖提交
→ project user meta固化MTU → 单模块构建 → 安装来源及参数读回
→ 对照三处哈希 → 隔离测试 → 授权后台架/地面验证
```

优先保存已验证版本再建立Git管理；不能把目前Ubuntu固件工程中的旧ROS副本直接覆盖到ws/src。最终“优化成功”必须有相同场景的前后实测，不能以本轮15项测试通过或报告完成代替。
