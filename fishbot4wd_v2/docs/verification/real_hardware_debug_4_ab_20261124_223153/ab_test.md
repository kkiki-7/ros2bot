# A/B 方法与证据

## 控制变量

- 同一 Ubuntu 主机、ROS Domain、雷达、description、odom TF 和 SLAM 启动脚本。
- 唯一配置变量：`scan_queue_size`。
- A：`scan_queue_size=1`（原运行时默认值）。
- B：`scan_queue_size=5`（与当前 SLAM `/scan` subscription depth 5 对齐）。
- `minimum_time_interval=0.1`、`transform_timeout=0.3`、`throttle_scans=1`、`use_sim_time=false` 均未修改。
- 每个正式观察窗口 60 秒，只统计 SLAM 日志中的 queue-full 与旧 TF 缓存时间戳信息。

## 结果

| 组别 | 配置 | 观察窗口 | queue-full | TF cache 过旧 | 说明 |
|---|---:|---:|---:|---:|---|
| B1 | 5 | 60 秒 | 0 | 0（窗口结束读数） | 窗口后该实例最终日志累计出现 4 条旧 TF 时间戳记录；未出现 queue-full |
| A | 1 | 约 60 秒 | +3（窗口前 2，结束 5） | 0 | 之后继续运行至切换时 queue-full 总数达到 7 |
| B2 | 5 | 60 秒 | 0 | 0 | map `237x172`，SLAM active |
| B2-clean | 5 | 60 秒 | 0 | 0 | 清理只读频率探针后，无新增 ROS 订阅者 |

## 判读

在相同现场条件下，队列深度 5 的多个窗口没有出现 queue-full，而深度 1 的窗口新增 3 条。该 A/B 结果支持增大 message-filter 队列消除短时队列溢出的判断。它仍是有限时段、静止状态的运行证据，不能证明移动过程中不会积压，也不能解释首个 B 实例窗口之后出现的 4 条旧 TF 时间戳记录。

另一次临时 `/scan` 频率探针曾读到约 9.4 Hz、最大间隔约 0.376 秒；事后发现频率探针进程仍留在 Ubuntu，因此不把该读数作为干净传感器性能结论。探针已清理，最终 `/scan` 端点为 1 个发布者、1 个订阅者。

没有保存地图，也没有用静止栅格证明地图质量。
