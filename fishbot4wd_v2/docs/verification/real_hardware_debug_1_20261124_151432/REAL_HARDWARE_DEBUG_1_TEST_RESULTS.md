# REAL-HARDWARE-DEBUG-1 测试结果

| 检查 | 当前结果 | 证据 |
|---|---|---|
| SSH 到 Ubuntu | PASS | 192.168.1.126，hostname 和时间读取成功 |
| Agent 容器状态 | PASS（仅进程状态） | micro_ros 为 Up；不等于客户端连接 |
| ROS 节点/话题快照 | PASS（空业务图，早期快照） | 只有 /parameter_events、/rosout |
| Ubuntu 目标串口发现（早期） | BLOCKED | 早期无 /dev/ttyUSB*、/dev/ttyACM* |
| Windows 目标 USB 串口发现 | BLOCKED | 无 CH340/CP210x/ESP32 目标设备；仅蓝牙 COM |
| 主机端文件同步 | PASS | source 文件哈希与 Windows 上一轮改动一致 |
| ROS 包构建 | PASS | fishbot_autonomy、fishbot_bringup 各完成 |
| Python 安装导入 | PASS | 导入路径为 /home/kiki/fishbot_ws/install/.../fishbot_bringup/map_validation.py |
| exploration launch 参数解析 | PASS | ros2 launch ... --show-args 返回参数列表；未启动节点 |
| PlatformIO 版本/配置解析 | PASS（有环境警告） | Core 6.2.0，espressif32@6.8.1 配置可解析；telemetry 状态文件权限警告；未下载依赖 |
| ESP32 固件构建 | BLOCKED | 平台/库缓存不存在；未联网下载 |
| 固件烧录 | NOT_RUN | 明确禁止 |
| 主机端业务 ROS 启动 | NOT_RUN | 未启动 SLAM/Nav2/Gate/Explorer |
| 运动 | NOT_RUN | 未发布 /cmd_vel，未调用运动服务 |

## 19:27 真机只读追加

| 检查 | 结果 | 证据边界 |
|---|---|---|
| USB 串口识别 | PASS（设备类型仍待确认） | 1a86:7523 CH340，/dev/ttyUSB0 |
| micro-ROS 节点注册 | PASS（本项） | /fishbot_motion_control 出现 |
| /odom 频率 | PASS（频率观测） | 约 20 Hz；不等于里程计精度通过 |
| /odom 静止速度 | PASS（当前样本） | 线速度和角速度为 0；不等于电气禁动 |
| 四轮速度静止样本 | PASS（当前样本） | 四路均为 0；不等于编码器可信 |
| /cmd_vel 控制入口 | PASS（未有发布者） | 发布者 0；底盘订阅者 1 |
| /imu 数据 | PARTIAL | 有数据；静态角速度偏置未分析 |
| /scan | BLOCKED | 话题不存在 |
| TF | BLOCKED | 当前无业务 TF 证据 |

## 19:38 复核

| 检查 | 结果 | 边界 |
|---|---|---|
| CH340 与 ttyUSB0 | PASS | 设备被 Ubuntu 识别，板型仍未由串口身份确认 |
| Agent/底盘节点 | PASS | Agent 与 /fishbot_motion_control 在线 |
| /odom 频率 | PASS（观测） | 约 19.97 Hz |
| /odom 静止样本 | PASS（样本） | linear.x=0、angular.z=0；不等于硬件急停 |
| /wheel_speeds | PASS（样本） | 四路为 0；不等于 PCNT trusted |
| /cmd_vel | PASS（无发布者） | 发布者数量为 0 |
| /scan | BLOCKED | 话题不存在 |
| /tf 与 /tf_static | BLOCKED | 话题不存在 |

## 19:46 虚拟机重启后复核

| 检查 | 结果 | 证据边界 |
|---|---|---|
| SSH/Ubuntu 恢复 | PASS | IP 仍为 192.168.1.126 |
| USB 透传恢复 | PASS | CH340 1a86:7523，/dev/ttyUSB0 |
| Agent 自动恢复 | PASS（进程） | 容器运行，日志显示重新建立客户端 session |
| micro-ROS 客户端 | PASS（本项） | /fishbot_motion_control 重新出现 |
| 重启后 /odom 样本 | PASS（样本） | linear.x=0、angular.z=0 |
| 重启后轮速样本 | PASS（样本） | 四路为 0 |
| /cmd_vel | PASS（无发布者） | 发布者数量为 0 |
| /scan、/tf、/tf_static | BLOCKED | 话题不存在 |
