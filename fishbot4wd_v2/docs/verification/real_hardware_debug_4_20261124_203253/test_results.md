# 测试结果

| 测试 | 状态 | 证据 |
|---|---|---|
| SLAM 进程启动 | PASS | `async_slam_toolbox_node` 在线 |
| SLAM lifecycle | PASS | `active [3]` |
| `/map` 发布 | PASS（初始样本） | `256x182`，1541 known cells |
| `/scan` 输入 | PASS（外部端点） | 8 秒收到 89 帧 |
| scan 时间戳到 odom TF | PASS（探针） | `scan_tf_at_stamp=true` |
| SLAM message filter | PARTIAL | 日志统计 30 次 queue full |
| `map -> odom` | BLOCKED | frame `map` 尚未出现在 TF 查询中 |
| `/cmd_vel` | PASS（无发布者） | publisher count 0 |
| 真实运动/建图质量 | NOT_RUN | 保持禁动 |
## 后续静止观察（只读）

| 检查 | 结果 | 证据 |
|---|---|---|
| `/slam_toolbox` 生命周期 | PASS | `active [3]` |
| `/map` 发布 | PASS | `nav_msgs/msg/OccupancyGrid`，发布者 1、订阅者 1 |
| `/scan` 订阅关系 | PASS | 驱动 RELIABLE/10，SLAM BEST_EFFORT/5 |
| `map -> odom` | PARTIAL | `tf2_echo` 先报无 map，随后输出变换样本 |
| Message Filter | PARTIAL | `queue is full` 约 61 条，TF 缓存过旧 2 条 |
| 禁动回归 | PASS | `/cmd_vel` 发布者 0；未启动 Nav2/Explorer/velocity_gate |
| SLAM 运行参数读取 | PASS | `scan_queue_size=1`、`minimum_time_interval=0.1`、`transform_timeout=0.3`、`use_sim_time=false` |
| `/scan` 频率观察 | PASS | 约 11.2 Hz，帧间隔约 0.066–0.114 s |
| 日志时序错误 | PARTIAL | `queue is full` 约 172，TF 缓存过旧约 4 |
| 配置修改 | NOT_RUN | 未修改 `slam.yaml`，未重启 SLAM |
