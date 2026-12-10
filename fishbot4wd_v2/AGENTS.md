# FishBot 四驱机器人 · 项目交接文档（AGENTS.md）

> **2026-11-20 最新入口**：先读 `docs/ROUND_SUMMARY_2026-11-20.md` 查看本轮完成项与未完成要求，再读 `docs/AUTOMATIC_RECOVERY_2026-11-20.md` 查看实现和回滚细节。两轮先前 A 测试均发生低矮障碍接触，原 B 未执行。已新增有限次“受阻→保持零速→取消旧目标→换方向前沿”恢复、停稳确认、编码器无进展锁定保护及异步前沿搜索；46 项测试、8 项隔离传输、14 项门控回归通过。之后 60 秒、0.15 m/s 冒烟建图通过，用户确认移动正常且无接触；该轮没有障碍触发恢复，故恢复分支仍只有隔离验证。Nav2 目前可运行但 gate 已禁动，需显式启动探索。真实接触后的自动倒退因缺可靠接触信号和后方近地保护仍禁用；不要用撞击做测试。原传感器盲区限制仍适用。

> **2026-11-17 最新入口（优先于下文）**：先读 `docs/SENSOR_RECOVERY_2026-11-17.md` 及 `docs/COLLISION_2026-11-17.md`。SSH 已恢复，Ubuntu 为 `.126`；两块板的目标地址已更新并读回，用户已上电重启整车。减速保护已部署，14 项隔离 ROS 测试通过；新 SLAM 的 60 秒静止检查通过，RViz 已打开。当前仅静止监测，无 `/cmd_vel` 发布者；低障碍盲区、低速真机停车验证和中速长时验收仍未解决，不得直接恢复自主运动。

> 这份文档是给 Codex / Claude Code / Cursor 等 AI 编码助手的项目上下文。
> 它记录了这个项目**已经做完什么、怎么做的、踩过哪些坑**，以及**下一步该干什么**。
> 最后更新：2026-11-15

> **2026-11-17 最新收工入口**：先读 `docs/SESSION_2026-11-17.md`。用户已停止今日工作；小车运动关闭，Nav2/探索器已退出。地图及位姿图已双份保存。中速参数已部署，20 分钟验收未完成，TF 回调/过去外推故障仍待解决。不要自动恢复运动，也不要重做用户已取消的标定验证。

---

## 一、项目目标

把一台 FishBot 四驱差速机器人（ESP32-S3 + YDLIDAR X2K 雷达）跑通：

```
遥控 → 建图(SLAM) → 导航(Nav2) → 自主避障探索
```

当前进度：**运动控制 + 里程计 + 雷达数据已全部打通**，尚未做 SLAM。

### 2026-11-16 最新状态（优先于下文历史记录）

- 已跑通首轮 20 s Nav2 前沿探索自主移动建图，用户现场确认移动；第一个目标到达，地图已知格 1041→2321，到期取消后停车。完整房间尚未验收。默认运动关闭，见 `docs/AUTONOMY_BRINGUP_2026-11-16.md`。
- 已烧录 500 ms 指令超时停车及 PID reset 保留增益修复。`extra_packages/fishbot_autonomy` 已部署；11 项隔离门控检查、6 项算法测试、4 项雷达功能回归通过。
- 纸箱前方/左侧对照确认雷达 +X 朝前、+Y 朝左，yaw=0 可沿用。SLAM `restamp_tf=true`、`min_pass_through=1`；Nav2 odom 使用 best-effort QoS。雷达仍有间歇网络断流，会触发停车，不能靠放宽超时掩盖。
- 早期里程计少量变化时用户实际未见移动，不应误报成功。最终以用户“看到了自主移动”及 `docs/verification/autonomy_success_20261116.json` 为依据。
- 用户明确要求不再做标定验证；沿用已写入的 `calib_dx=1.457`，串口显示 `1.46`。配置以字符串存储，显示两位小数不代表 NVS 被截断。
- 已新增 `extra_packages/fishbot_description`，虚拟机工作源码位于 `~/fishbot_ws/src/fishbot_description`。
- TF 已建立：`odom -> base_footprint -> base_link -> laser_frame`。由 `/odom` 动态转发及 robot_state_publisher 发布；不发布 `map -> odom`，该边由后续 SLAM/AMCL 提供。
- 尺寸：长 0.28 m、宽 0.185 m、底盘高度约 0.15 m、轮距 0.17 m。雷达距车头 0.23 m，因此相对车体中心 x=-0.09 m。雷达离地暂按 0.145 m，y/yaw 暂为 0；轮径、前后轮距只作显示近似。
- 启动：`bash ~/fishbot4wd_v2/tools/start_description.sh`；验证：source ROS 后执行 `/usr/bin/python3 ~/fishbot4wd_v2/tools/verify_tf.py`。后台日志 `~/fishbot_description.log`。
- `/scan` 已恢复并接入 SLAM：2026-11-16 最终 60 s 验证 scan 11.43 Hz、odom 19.96 Hz、slam_toolbox active，地图和 map->odom 已产生，静止初始快照已保存。尚未遥控走完整间房，勿称完整地图完成。
- 激光包修复、建图/遥控/保存命令与限制见 `docs/SLAM_BRINGUP_2026-11-16.md`。虚拟机当前为 .112，运控板 .124，雷达板 .123；板端地址变化不要误认为 VM 地址变化。
- RViz 已以 xcb 软件渲染打开，仍有地图着色器错误，未完成视觉验收；后台 /map 和保存地图正常。少量 TF 时间戳未匹配和 SLAM 丢帧仍存在。

### 2026-11-15 重连修复更新（优先于下文旧记录）

- agent 重启后 `/odom` 无法恢复的问题已修改固件并烧录；修复创建失败被当成成功、遗漏释放 IMU/轮速发布者以及 executor 异常不重连的问题。
- 真机通过三次快速重启、停机 8 s 和 20 s 的自动重连测试，期间未复位板子；之后 60 s `/odom` 平均 19.93 Hz，5 s 窗口最低 18.2 Hz。
- 详情及回滚位置见 `docs/ODOM_RECONNECT_FIX.md`；复测：`bash ~/fishbot4wd_v2/tools/run_reconnect_check.sh --outage 0 0 0 8 20 --stable-seconds 60`。
- 打开 CH340 串口可能复位运控板。验证自动重连时必须在基线前打开监视，并保持打开，避免误把复位恢复当成重连恢复。
- WiFi 初始化等待当前仍为约 2 s；HANDOFF 曾写“已改为 20 s”，经主机与虚拟机代码核对不符。

---

## 二、硬件与网络拓扑

### 硬件清单

| 部件 | 型号 | 说明 |
|---|---|---|
| 运控板 | FishBot Motion Control Four Driver **v2.0.0** | ESP32-S3，四路电机 + 四路编码器 |
| 雷达转接板 | FishBot Laser Board | ESP32，把雷达串口转成 WiFi TCP |
| 雷达 | YDLIDAR X2K | 8m 量程，360°，串口 115200 |
| 电机 | 4× 带编码器减速电机 | 差速驱动（不是麦轮！） |
| 上位机 | VMware Ubuntu 26.04 虚拟机 | ROS 2 **lyrical** |

### 网络（会变！）

虚拟机是 **DHCP**，IP 每次重启都可能变。查法：

```powershell
# Windows 侧
& "D:\Program Files (x86)\VMware\vmrun.exe" -T ws getGuestIPAddress "E:\虚拟机\Ubuntu 64 位.vmx"
```

当前（2026-11-15）：

```
虚拟机        192.168.1.112     user kiki
运控板        192.168.1.132     → 虚拟机 8888（micro-ROS agent）
雷达板        192.168.1.119     → 虚拟机 8889（ydlidar 驱动）
WiFi          CJ_taiku / <WIFI_PASSWORD>
```

### 端口约定（**不能混**）

| 端口 | 用途 | 协议 |
|---|---|---|
| 8888 | micro-ROS agent（运控板） | UDP |
| 8889 | ydlidar 驱动（雷达板） | TCP |

---

## 三、软件环境

### 虚拟机

- ROS 2 **lyrical**（`/opt/ros/lyrical`）
- micro-ROS agent：Docker 容器 `micro_ros`，镜像 `microros/micro-ros-agent:jazzy`
  - ⚠️ **必须 jazzy**，humble 版会在创建 `/fishbot_config` 服务后崩溃
- ydlidar 驱动：**原生编译在 `~/ydlidar_ws`**（从 humble 容器里拷源码出来重编）

### 关键目录

```
~/fishbot4wd_v2/          固件工程（PlatformIO），已加中文逐行注释
~/fishbot_ws/             ROS 2 工作空间（fishbot_interfaces）
~/ydlidar_ws/             ydlidar 驱动工作空间（原生 lyrical 编译）
~/start_agent.sh          micro-ROS agent 启动脚本
~/start_laser.sh          雷达驱动启动脚本
~/laser.log               雷达驱动日志
```

---

## 四、当前状态（都已实测验证）

| 项目 | 状态 | 实测数据 |
|---|---|---|
| `/odom` | ✅ | **19.87 Hz**，frame_id=odom，child=base_footprint |
| `/scan` | ✅ | **~10 Hz**，708 点/帧，8.6m 量程，frame_id=laser_frame |
| 四轮速度一致性 | ✅ | 误差 <7%，`wz=0.000`（直线不偏） |
| 运动模型 | ✅ | `differential`（差速） |
| 轮距 | ✅ | `wheel_dist=170.0`（实测左右轮中心距） |
| PID | ✅ | `kp=0.8, ki=0.05, kd=0` |
| 距离标定 | ❌ | **未做**，可能有 17% 尺度误差 |
| TF 树 | ❌ | 没建 |
| SLAM | ❌ | 没跑 |

### 运控板完整配置（`$command=read_config` 读出）

```
$motion=differential
$wifi_ssid=CJ_taiku
$wifi_pswd=<WIFI_PASSWORD>
$serial_baud=921600
$microros_mode=udp_client
$udpserver_ip=192.168.1.112      ← 虚拟机地址
$udpserver_port=8888
$ros2_nodename=fishbot_motion_control
$ros2_domainid=0
$odom_topic=odom
$odom_frameid=odom
$odom_c_frameid=base_footprint
$twist_topic=cmd_vel
$odom_pub_period=50              ← 20Hz
$dspeed_factor=103.13            ← 脉冲→速度
$mspeed_factor=76.16
$calib_mx=1.00
$calib_dx=1.24                   ← ⚠️ 线速度被放大 24%（待标定确认）
$calib_myaw=1.22
$calib_dyaw=1.00
$wheel_dist=170.00
$wheel_dist_a=216.00
$wheel_dist_b=177.00
$pid_kp=0.80
$pid_ki=0.05
$pid_kd=0.00
$pid_outlimit=100.00
$board=fishbot_motion_4driver_v2
$version=v2.0.0
```

### 雷达板配置

```
$wifi_ssid=CJ_taiku
$wifi_pswd=<WIFI_PASSWORD>
$server_ip=192.168.1.112
$server_port=tcp:8889
$motor_speed=600
$laser_baud=115200
$net_mode=tcp
$board=laser_board
```

---

## 五、常用命令

### 启动 micro-ROS agent

```bash
docker start micro_ros
# 或
bash ~/start_agent.sh
```

### 启动雷达驱动

```bash
bash ~/start_laser.sh          # 后台运行版见下
# 停止
pkill -f ydlidar_node
```

`~/start_laser.sh` 内容：

```bash
#!/usr/bin/env bash
source /opt/ros/lyrical/setup.bash
source "$HOME/ydlidar_ws/install/setup.bash"
export ROS_DOMAIN_ID=0
exec ros2 run ydlidar ydlidar_node --ros-args -p protocol:=net -p socket_port:=8889
```

### 检查话题

```bash
source /opt/ros/lyrical/setup.bash
ros2 topic hz /odom --qos-reliability best_effort
ros2 topic hz /scan --qos-reliability best_effort
```

> ⚠️ ROS CLI 有时报 `failed to initialize wait set`，用 Python rclpy 订阅更可靠。

### 改运控板配置（串口）

```python
import serial, time
s = serial.Serial('/dev/ttyUSB0', 115200, timeout=0.3)
time.sleep(2); s.reset_input_buffer()
s.write(b"$command=read_config\n"); time.sleep(2)
print(s.read(4096).decode('utf-8','replace'))
# 写入
s.write(b"$udpserver_ip=192.168.1.112\n")
s.write(b"$command=restart\n")
```

### 改运控板配置（已联网时，免串口）

```bash
ros2 service call /fishbot_config fishbot_interfaces/srv/FishBotConfig \
  "{key: 'wheel_dist', value: '170.0'}"
# 重启板子（不用拔电）
ros2 service call /fishbot_config fishbot_interfaces/srv/FishBotConfig \
  "{key: 'system', value: 'restart'}"
```

### 烧录固件

```bash
cd ~/fishbot4wd_v2
export PATH="$HOME/.platformio/penv/bin:$PATH"
pio run -t upload --upload-port /dev/ttyUSB0
```

---

## 六、踩过的坑（重点！）

### 1. `/odom` 发不出去，`rcl_publish` 返回 1

**原因**：micro-ROS 的 `UXR_CONFIG_CUSTOM_TRANSPORT_MTU` 默认 **512 字节**，
而 `nav_msgs/Odometry` 序列化后 **700+ 字节**（两个 36 元素的 float64 协方差数组）。

**表现**：话题存在、类型正确、`Twist`（48 字节）能发，但 odom 静默失败。

**修复**：改 `microxrcedds_client` 的 CMake 参数 `-DUCLIENT_CUSTOM_TRANSPORT_MTU=2048`，
在 `.pio/libdeps/.../micro_ros_platformio/metas/colcon.meta` 里加：

```json
"microxrcedds_client": {"cmake-args": ["-DUCLIENT_CUSTOM_TRANSPORT_MTU=2048"]}
```

⚠️ 这个文件在 `libdeps` 里，**删掉 `.pio` 重编会丢失**。

### 2. 直行时一直偏转（`wz=-0.27`）

**原因**：固件默认 `motion=mecanum`（麦轮），车是差速。

**修复**：`$motion=differential` + 重启板子。

### 3. 速度只到 70%（指令 100mm/s 实测 70）

**原因**：PID 增益太小。`kp=0.3` 时误差 30 只输出 9（满量程 100）。

**调参过程**：

| kp | ki | 结果 |
|---|---|---|
| 0.30 | 0.02 | 70 mm/s（推不动） |
| 2.00 | 0.20 | 161 mm/s + 反向振荡 ❌ |
| **0.80** | **0.05** | **98~105 mm/s 稳定** ✅ |

### 4. 雷达板串口完全无响应

**原因**：雷达板在 **run 模式**下串口不响应配置命令，也不打日志。

**修复**：切到 **flash&config** 模式才能配置，配完**必须切回 run**，
否则雷达数据不转发（这正是"能连上 TCP 但没数据"的原因）。

### 5. `$command=read_config` 第一次总是 `error parse`

**原因**：串口缓冲区有残留数据。

**修复**：发命令前先 `reset_input_buffer()`，并 drain 一次。

### 6. 雷达容器跑一段时间后 `/scan` 掉到 0.02 Hz

**原因**：humble 容器 + jazzy agent + lyrical 虚拟机在**同一个 ROS_DOMAIN_ID**，
三个版本互相冲突，刷屏 `ParticipantEntitiesInfo` 反序列化错误，CPU 100%，驱动被拖死。

**修复**：**不用容器**，把源码（纯 Python，只依赖 rclpy）拷出来用 lyrical 原生编译。

```bash
docker cp fishbot_laser:/workspace/src/ydlidar_ros2 ~/ydlidar_ws/src/
cd ~/ydlidar_ws && source /opt/ros/lyrical/setup.bash
colcon build --packages-select ydlidar
```

效果：CPU 104%→40%，`/scan` 0.02Hz→10Hz。

### 7. 虚拟机重启后 USB 串口丢失

**原因**：VMware 的 USB 透传不会自动恢复。

**修复**：虚拟机 → 设置 → USB 控制器 → 勾选「自动连接新的 USB 设备」。

### 8. ESP32-S3 的特殊性

- **没有蓝牙经典**（无 SPP），`BluetoothSerial` 用不了
- GPIO34 **没有 ADC**，电池电压不能接那里
- arduino-esp32 3.x 与 `micro_ros_platformio` 不兼容 → 必须 `platform = espressif32@6.8.1`
- 板子 flash 是 4MB，必须配 `board_build.flash_size = 4MB` + 4MB 分区表

### 9. PlatformIO 的 penv 抢 PATH

如果脚本里 `export PATH="$HOME/.platformio/penv/bin:$PATH"`，
之后 `python3` 会解析成 penv 的 Python（没有 numpy），rclpy 导入失败。

**修复**：ROS 脚本用绝对路径 `/usr/bin/python3`。

---

## 七、固件代码地图

```
~/fishbot4wd_v2/
├── src/
│   ├── main.cpp           程序入口（双任务：控制 + 通信）
│   ├── fishbot.cpp        核心逻辑（已加注释）
│   └── fishbot_config.cpp 配置读写（NVS）
├── lib/
│   ├── Kinematics/        运动学正逆解 + 里程计（已加注释）
│   ├── PidController/     速度闭环（已加注释）
│   ├── MicroRosRwm/       WiFi/串口传输
│   ├── Displays/          OLED
│   └── Imu/               IMU（当前用 MPU6050 驱动，板载是 LSM6DS3，待换）
└── backup_orig/           加注释前的原始文件备份
```

### 关键函数位置（`src/fishbot.cpp`）

| 行 | 函数 | 作用 |
|---|---|---|
| 146 | `setup_fishbot()` | 硬件初始化（电机/编码器引脚、PID、运动学） |
| 376 | `loop_fishbot_control()` | 主循环：编码器 → PID → PWM |
| 414 | `loop_fishbot_transport()` | micro-ROS 状态机 |
| 581 | `callback_sensor_publisher_timer_()` | 发布 /odom /imu |
| 641 | `callback_twist_subscription_()` | 收 /cmd_vel → 逆解 |
| 653 | `callback_config_service_()` | 配置服务 |

### 运动学公式（`lib/Kinematics/Kinematics.cpp`）

**逆解**（差速）：

```
左轮 = v - ω·L/2
右轮 = v + ω·L/2
```

**正解**：

```
v = (四轮之和)/4
ω = (右轮和 - 左轮和)/(2L)
```

其中 `L = wheel_dist = 170mm`。

### 引脚定义

```
电机：  (0) IN1=5  IN2=4     (1) IN1=15 IN2=16
        (2) IN1=3  IN2=8     (3) IN1=46 IN2=9
编码器：(0) A=6  B=7   (1) A=18 B=17
        (2) A=20 B=19  (3) A=11 B=10
OLED：  I2C SDA=12 SCL=13
IMU：   I2C SDA=12 SCL=13（与 OLED 共用）
LED：   GPIO48
```

---

## 八、下一步 TODO（按优先级）

### 1. 地面 1 米标定（最优先）

**为什么**：odom 尺度错了建图就会整体缩放错。

**怎么做**：

1. 车放地上，前方留 1.5m
2. 发 `vx=0.1 m/s` 持续 5 秒（理论 0.5m）
3. 用尺子量实际距离，对比 `/odom` 的 `x`

**修正**：如果实际 0.43m 而 odom 报 0.5m，则
`calib_dx = 1.24 × (0.43/0.50) ≈ 1.07`

配置命令：

```bash
ros2 service call /fishbot_config fishbot_interfaces/srv/FishBotConfig \
  "{key: 'calib_dx', value: '1.07'}"
```

> 注意：服务改完需要重启板子（`system=restart`）才全部生效。

### 2. 建 TF 树 + URDF

需要 `robot_state_publisher` + 一个简单 URDF：

```
map → odom → base_footprint → base_link → laser_frame
```

激光雷达装在车体中心偏前，需要实测安装位置（x, y, z）。

### 3. 跑 SLAM（slam_toolbox）

```bash
ros2 launch slam_toolbox online_async_launch.py
```

然后用键盘遥控（`teleop_twist_keyboard`）走一圈，看 rviz2 里的地图。

### 4. 简单避障（可选，先跑通）

写一个节点：订阅 `/scan`，前方 60° 内有障碍就转向，否则直行。

### 5. Nav2 + 自主探索（最终目标）

---

## 九、已知待修问题

| 问题 | 说明 |
|---|---|
| IMU 不工作 | 板载是 **LSM6DS3TR-C**，固件用的是 `MPU6050_light` 驱动，需要换驱动 |
| `calib_dx=1.24` 存疑 | 这个值让 odom 报的速度偏大 24%，需要用地面标定确认 |
| 转角精度 | 手转 360° 只测出 4.3°，说明轮胎打滑严重，靠 SLAM 纠正 |
| 雷达驱动无自启 | 目前是 `nohup` 后台进程，虚拟机关机后消失，可做 systemd --user |

---

## 十、给 AI 助手的注意事项

1. **改配置前先读**：`$command=read_config` 看当前值，不要盲改
2. **一次只改一个变量**，改完立刻验证（这个项目踩过同时改多处的坑）
3. **虚拟机 IP 会变**，每次先确认，两个板子的 `server_ip`/`udpserver_ip` 都要跟着改
4. **ros2 CLI 不可靠**，优先用 Python rclpy 脚本验证数据
5. **USB 每次虚拟机关机都会掉**，需要手动重连
6. **雷达板 run/flash 模式**必须分清：配配置用 flash，跑数据用 run
7. 编译固件前记得 `export PATH="$HOME/.platformio/penv/bin:$PATH"`，
   但跑 ROS 脚本时要**去掉**它（或直接用 `/usr/bin/python3`）

- 2026-11-16 calibration: vx=0.1 m/s for 5 s; odom=0.59995 m, measured actual distance approximately 0.705 m. NVS calib_dx changed from 1.24 to 1.46 and board restarted. Repeat three marked-floor trials before claiming <5% accuracy.
