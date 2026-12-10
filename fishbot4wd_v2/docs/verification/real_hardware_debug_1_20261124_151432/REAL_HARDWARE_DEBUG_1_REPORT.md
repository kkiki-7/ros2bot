# REAL-HARDWARE-DEBUG-1 真机联调报告

- RUN_ID：real_hardware_debug_1_20261124_151432
- 时间：2026-11-24 15:14 Asia/Shanghai
- 工程：E:/ROS2开发/fishbot4wd_v2
- Ubuntu：192.168.1.126，kiki-VMware-Virtual-Platform
- 总状态：BLOCKED
- 阻塞原因：当前未检测到 ESP32-S3 或 YDLIDAR 的真实 USB/串口设备，ROS 图只有基础 /parameter_events 与 /rosout，因此无法取得 micro-ROS、/scan、/odom、TF、SLAM、Nav2 或底盘运动的真机证据。

## 1. 承接上一阶段

用户点名的 software_feature_optimization_2A_audit_report.md、software_feature_optimization_2A_task_matrix.csv、software_feature_optimization_2A_deployment_preflight.md、software_feature_optimization_2A_manifest.json 在工程中未找到。实际承接报告为：

docs/verification/software_feature_optimization_2_20261124_141629/

该报告的有效主机端改动仍存在，且未发现 ESP32 固件源、F03/F10 安全状态、速度阈值或固件依赖被本轮修改。

## 2. 本轮实际执行

1. 通过 SSH 只读确认 Ubuntu 主机、时间、内核、ROS 基础环境。
2. 读取 ROS 图、Agent 容器状态、Ubuntu 串口节点。
3. 读取 Windows USB/串口设备清单。
4. 在 Ubuntu /tmp/real_hardware_debug_1_backup_20261124_1510/ 保存 fishbot_bringup、fishbot_autonomy 的 source/install 回滚包。
5. 将上一轮已审计的主机端文件同步到 /home/kiki/fishbot_ws/src/。
6. 仅构建 fishbot_autonomy、fishbot_bringup；未 clean 全工作空间。
7. 验证安装导入路径、安装文件哈希和 ros2 launch ... --show-args。
8. 对 PlatformIO 进行版本和 platformio.ini 配置解析；未下载依赖、未构建固件。

## 3. 环境与设备证据

### Ubuntu/ROS

- SSH：PASS，hostname 为 kiki-VMware-Virtual-Platform。
- ROS：/opt/ros/lyrical/setup.bash 可用，ROS_DOMAIN_ID=0。
- Agent：容器 micro_ros 为 Up，镜像 microros/micro-ros-agent:jazzy。
- 当前节点：/parameter_events、/rosout 之外无业务节点。
- 当前话题：仅 /parameter_events、/rosout。
- Ubuntu 串口：未发现 /dev/ttyUSB* 或 /dev/ttyACM*。
- YDLIDAR 安装文件存在，但安装存在不等于雷达已连接或正在发布。

### Windows

只读 PnP/串口查询未发现 CH340、CP210x、ESP32 或其他目标 USB 串口；列出的 COM 设备为蓝牙串口。不能据此认定 ESP32 已连接。

## 4. 主机端部署与构建

备份：

- /tmp/real_hardware_debug_1_backup_20261124_1510/fishbot_ws_packages.tgz
- /tmp/real_hardware_debug_1_backup_20261124_1510/fishbot_ws_install_packages.tgz

首次执行普通 colcon build --packages-select ... 因 backups/speed_chain_20261119_221409 与 src/fishbot_autonomy 重复包而失败；未删除或移动该备份目录。随后执行：

    source /opt/ros/lyrical/setup.bash
    cd /home/kiki/fishbot_ws
    colcon build --base-paths src --packages-select fishbot_bringup fishbot_autonomy --symlink-install --event-handlers console_direct+

结果：2 packages finished，PASS。

部署后验证：

    source /opt/ros/lyrical/setup.bash
    source /home/kiki/fishbot_ws/install/setup.bash
    python3 -c 'import fishbot_bringup.map_validation'
    ros2 launch fishbot_autonomy exploration.launch.py --show-args

结果：Python 导入 PASS；launch 参数解析 PASS；没有创建业务节点。PlatformIO 只读配置解析时出现 telemetry 状态文件权限警告；未因此写入工程或下载依赖。

## 5. 阶段结果

| 阶段 | 结果 | 证据边界 |
|---|---|---|
| 0 承接上一阶段 | PASS（文件名有差异） | 实际报告和修改文件已核对 |
| 1 设备识别 | BLOCKED | 未发现目标串口/USB 设备 |
| 2 主机部署 | PASS | 两个 ROS 包按源码基路径构建并安装 |
| 2 ESP32 固件构建 | BLOCKED | PlatformIO 依赖缓存缺失，未执行联网下载或构建 |
| 3 micro-ROS 通信 | BLOCKED | Agent 存在，但无客户端/底盘节点 |
| 4 雷达、里程计、TF | BLOCKED | 无 /scan、/odom、业务 TF 运行证据 |
| 5 SLAM/地图 | NOT_RUN | 前置真实传感器链路缺失 |
| 6 Nav2 | NOT_RUN | 未启动导航业务节点 |
| 7 底盘运动 | NOT_RUN | 未发送运动命令，未给车上电 |
| 8 整体验收 | BLOCKED | 缺少真实设备和完整数据链 |

## 6. 安全边界记录

本轮没有：

- 给整车上电；
- 烧录或连接真实串口；
- 启动雷达、SLAM、Nav2、Gate、Explorer；
- 发布 /cmd_vel 或调用运动服务；
- 改动固件、F03/F10、运动阈值、allow_reversing 或硬件接线；
- 停止或重启已有 Agent。

软件安装包的部署和构建不等于真机运行通过。

## 7. 继续推进所需条件

下一次只在现场确认安全观察、设备已接入且 Ubuntu/VMware 已完成 USB 透传后，重新执行设备识别。必须先取得：

1. ESP32-S3 实际串口路径、VID/PID 和固件版本；
2. YDLIDAR 实际串口/网络路径、驱动配置和数据链路；
3. 运控板与雷达板供电状态及现场观察人员确认；
4. micro-ROS 客户端出现后，再进行节点、话题、QoS、频率和时间戳检查；
5. /scan、/odom、TF 真实数据连续后，才评估 SLAM；Nav2 和运动测试仍需单独授权和现场观察。

在取得上述证据前，当前状态保持 BLOCKED，不允许把主机部署 PASS、Agent 容器运行或历史报告当作真机 PASS。

## 9. 19:38 只读复核

- Ubuntu 时间：2026-11-24T19:38:39+08:00。
- CH340：1a86:7523，设备为 /dev/ttyUSB0，并存在 /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0。
- Agent：micro_ros 持续运行。
- ROS 节点：/fishbot_motion_control。
- 话题：/cmd_vel、/imu、/odom、/wheel_speeds；没有 /scan、/tf 或 /tf_static。
- /cmd_vel：发布者 0，底盘订阅者 1。
- /odom：约 19.97 Hz；样本线速度和角速度为 0。
- /wheel_speeds：样本四路均为 0。
- 本轮没有打开串口会话、调用配置服务或发送控制消息。

该复核仍属于只读运行证据，不等同于电气禁动、编码器可信、IMU 校准或底盘运动验收。

## 10. 19:46 虚拟机重启后复核

- SSH、Ubuntu IP 和 ROS 环境恢复：`192.168.1.126`。
- USB 透传恢复：`1a86:7523 CH340`，`/dev/ttyUSB0`。
- Agent 容器自动恢复运行；Agent 日志显示底盘客户端来自 `192.168.1.124`，并重新建立 session。
- `/fishbot_motion_control` 重新出现；`/odom` 和 `/wheel_speeds` 端点恢复。
- 重启后 `/odom` 样本 `linear.x=0.0`、`angular.z=0.0`；轮速四路为 `0.0`。
- `/cmd_vel` 发布者仍为 0。
- `/scan`、`/tf`、`/tf_static` 仍不存在；8889 雷达链路未建立。

虚拟机重启恢复了 Agent 与底盘客户端通信，但没有改变雷达、TF 或运动验收状态。

## 8. 19:27 追加只读设备证据

- Ubuntu lsusb：1a86:7523 QinHeng Electronics CH340 serial converter。
- 串口：/dev/ttyUSB0，/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0；用户 kiki 属于 dialout。
- ROS 节点：/fishbot_motion_control。
- 真实发布者：/odom、/imu、/wheel_speeds。
- /odom 观测频率约 20 Hz；样本 twist.linear.x=0.0、twist.angular.z=0.0。
- /wheel_speeds 单帧四路均为 0.0。
- /cmd_vel 发布者数量为 0，/fishbot_motion_control 只有一个订阅者。
- /scan 仍未出现，YDLIDAR 数据链未建立。
- /imu 有数据，但静止样本仍有非零角速度读数；尚未进行静态偏置基线，不能判定 IMU 通过或故障。
- 未打开串口会话、未读取板端串口日志、未调用配置服务、未发送控制消息。

本追加证据将阶段 1 标记为 PARTIAL，阶段 3 标记为 PARTIAL，阶段 4 标记为 PARTIAL；总体仍为 BLOCKED，因为雷达、TF、SLAM、Nav2 和运动验收尚无证据。
