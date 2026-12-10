# REAL-HARDWARE-DEBUG-4：静止 SLAM 启动观察

- RUN_ID：`real_hardware_debug_4_20261124_203253`
- 时间：2026-11-24 20:32（Asia/Shanghai）
- 状态：**PARTIAL**

## 已完成

- 使用既有 `tools/start_mapping.sh publish_description:=false rviz:=false` 启动单独 SLAM。
- 未重复启动 description；保留现有 YDLIDAR 和 TF 发布者。
- `/slam_toolbox` 生命周期为 `active [3]`。
- SLAM 已注册 `laser_frame` 传感器。
- `/map` 正在发布，样本地图 `256x182`，观测到 1541 个已知栅格，其中 1370 个 free、171 个 occupied。
- 8 秒时间戳探针收到 89 帧 `/scan`，最后扫描年龄约 0.09 s，`odom -> laser_frame` 在扫描时间戳可查询。
- `/cmd_vel` 发布者数量为 0；未启动 Nav2、Explorer、velocity_gate，未发送运动指令。

## 后续静止观察

- 复核时 `/slam_toolbox` 仍为 `active [3]`，`/map` 仍有 1 个发布者。
- `tf2_echo map odom` 在等待期间先报告一次 `Invalid frame ID "map"`，随后输出了连续的 `map -> odom` 变换样本；这证明该变换在观察窗口内出现，但尚未证明长期稳定。
- SLAM 日志累计 `queue is full` 约 61 条，并有 2 条“timestamp earlier than all the data in the transform cache”记录。
- `/scan` QoS 为发布端 RELIABLE/深度 10、SLAM 订阅端 BEST_EFFORT/深度 5；本轮只记录，不修改 QoS 或队列参数。
- 运行时 `scan_queue_size=1`、`minimum_time_interval=0.1`；`/scan` 实测约 11.2 Hz（帧间隔约 0.066–0.114 s），两者存在明确节拍冲突证据。
- 工程配置未显式设置 `scan_queue_size`；本轮未改配置、未重启 SLAM。

## 尚未通过

- SLAM 日志持续出现 `Message Filter dropping ... queue is full`，专项诊断时累计约 172 条；另有约 4 条 TF 缓存时间戳过旧记录。
- `map -> odom` 在后续观察窗口出现过，但首次查询仍有 `Invalid frame ID map`，尚未证明稳定形成。
- 静止状态无法证明地图质量、回环或真实建图效果。

因此本轮仅证明 SLAM 节点可启动、产生初始地图消息，并在观察窗口内出现过 `map -> odom`；队列与时序问题仍为 PARTIAL，不能标记 SLAM 数据链路完全通过，也不能进入导航或运动测试。
