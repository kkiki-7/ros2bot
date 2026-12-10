# 机器人通信与导航检查 — 2026-11-19

结论：**运控板、雷达和车体 TF 的静止通信检查通过；保存地图的隔离路径规划和速度门控检查通过。实车导航当前未启动，缺少地图与定位，尚不能直接下达目标运动。**

检查时间约北京时间 21:37—21:50，Ubuntu 为 `192.168.1.126`。本轮未发布生产域速度、导航目标或启用运动服务；未重启 Agent、运控板或雷达板，未修改固件和标定。

## 初始发现及恢复

- 虚拟机 uptime 约 10 分钟；安全启动器返回 `READY_LOCAL: REUSED`，Agent 本机取证正常。
- 开始检查时只有 Agent 进程，没有机器人可见节点、雷达 TCP 8889 监听或导航组件。
- 用户确认运控板 OLED 本机地址 `.124`；随后 Agent 日志实际出现 `.124:47138` 会话建立及 DDS 实体创建。这里以实际接收数据确认通信，不只依赖 OLED ping 或 IP 响应。
- 发现雷达驱动、description/odom TF 进程尚未启动，启动各一个实例。雷达启动脚本已与主机工程核对 SHA 相同，未覆盖工作空间源码。
- 运行的感知组件：雷达 supervisor PID5507，description launch PID5510，其 robot_state_publisher PID5570、odom TF PID5571。PID 为本次记录，后续应重新发现，不硬编码。
- `.123` 雷达板与 `.126:8889` 建立 TCP；当前运控板为 `.124`，不是此前历史采样的 `.122`。

启动日志：`~/health_laser_20261119_214044.log`、`~/health_description_20261119_214044.log`；雷达数据日志继续在 `~/laser.log`。

## 真机被动数据检查

直接使用 rclpy 订阅，避免将 CLI 的短暂发现结果当作实际通信状态。全部数据来自生产域 `ROS_DOMAIN_ID=0`。初次观察 35 秒，隔离测试完成后再复核 15 秒。

| 项目 | 初次 35 秒 | 最终 15 秒 |
|---|---|---|
| `/odom` | 699 条，20.00 Hz | 292 条，19.87 Hz |
| `/wheel_speeds` | 699 条，20.00 Hz | 292 条，19.93 Hz |
| `/scan` | 372 条，10.65 Hz | 144 条，11.11 Hz |
| 扫描时间戳对应 `odom→laser_frame` | 369 次成功，0 失败 | 141 次成功，0 失败 |
| 四轮速度 | 全部为零 | 全部为零 |
| `/cmd_vel` 实际接收 | 0 条 | 0 条 |
| `/cmd_vel` 发布者 | 无 | 无 |

最终复核详细 JSON 为 `communication_result.json`。有效点约 213/718，最近回波约 0.535 m；不能由扫描数据推断雷达平面以下无障碍。

TF 链正常：`odom→base_footprint→base_link→laser_frame`，雷达相对 base_footprint 为 `[-0.09, 0, 0.145] m`，符合现有配置。`map→odom` 不存在，因为生产域无 AMCL 或 SLAM。

最终 15 秒内 odom 最大接收间隔约 0.358 秒，scan 最大间隔约 0.101 秒；当次最新数据新鲜。该结果证明短时静止通信正常，不等同于长时间 Wi-Fi 连续性或动态停车验收。

`/imu` 有约 20 Hz 数据，四元数范数约 1；但硬件与单位尚未验收。静止加速度 Z 约 1.009，工程 `ImuDriver.cpp` 直接使用 `getAcc*`、`getGyro*`，没有看到 SI 单位转换，需后续核对 g→m/s²、°/s→rad/s 及实际传感器型号。当前 Nav2 未使用 IMU 融合，不将“话题有数据”写成 IMU 功能验收成功。

## 保存地图与隔离规划检查

所有测试在 `ROS_DOMAIN_ID=92`、`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 进行，未启动 controller、navigator、探索器或速度发布者；全部子进程已退出。

地图为 `/home/kiki/fishbot_maps/exploration_attempt_20261117_2038.yaml`，配套 PGM 可被原生 Nav2 map_server 正常读取：294×336，0.05 m/格，34174 个已知格。

使用当前 install 中的 Navfn/A* 规划器参数，在已知空闲区域选取相距约 1 m 的起终点。测试中的全局代价地图仅启用静态层与膨胀层，移除无真实扫描源的障碍层；测试 TF 仅在隔离域用于提供固定 fixture，不作为实车定位结果。

首次测试在全局代价地图发布前立即发出请求，返回 208。检查日志后给诊断程序增加“等待代价地图完成初始化”的条件，再次测试成功。该启动时序属于本次测试夹具修正，未据此声称生产规划参数有故障，也未改生产参数。

最终：map_server/planner_server 均 active，ComputePathToPose 状态 SUCCEEDED（4），错误码 0，39 个路径点，路径长度约 1.035 m。详见 `planner_result.json`。

此结果验证保存地图能加载、规划插件能运行；未验证此旧地图与机器人当前房间/位置一致，也未验收定位、动态避障或底盘轨迹跟踪。

## 速度保护隔离检查

在隔离域 91、LOCALHOST 运行现有 `verify_velocity_gate.py`，调用实际安装的 gate 模块。14 项全部通过：默认禁用、限速、双向角速度限幅、直行/旋转减速遇障碍、指令超时、前方障碍、odom/scan/TF 超时、旧时间戳、禁止倒车、显式关闭及独立运行时限。

测试限速为 0.07 m/s、0.25 rad/s；没有提升当前实车速度，也没有在生产域启用门控。详见 `gate_result.json`。这些是软件隔离结果，不替代真机停车试验。

## 当前导航缺口及顺序

生产域没有 map_server、AMCL、SLAM、planner_server、controller_server 或 bt_navigator；`/map` 无发布者、无实际消息，`map→odom` 缺失，NavigateToPose 等导航 action 不存在。诊断订阅会使 `/map` 临时出现在话题列表，不能据此认为地图已加载。

若要在已有地图上导航，下一步顺序是：

1. 确认所选地图对应当前环境，启动 map_server 与 AMCL。
2. 在 RViz 设置 `2D Pose Estimate`，确认扫描与地图吻合且 `map→odom` 稳定。
3. 启动 Nav2 并保持运动门控关闭，核对代价地图、目标路径和速度接口类型/重映射。
4. 结合现场条件进行有人看护的低速短程运动与遇障停车验收。

当前未自动加载旧地图、假设初始位姿或启用实车 Nav2。低于约 14.5 cm 雷达平面的横杆/底座仍属已知盲区，不因本轮软件检查通过而消失。未重复用户取消的距离标定。

机器人保持静止；已恢复的雷达、description/odom TF 留作后续监测。Agent ID、PID2462 和 UDP inode39551 与本轮开始时一致。
