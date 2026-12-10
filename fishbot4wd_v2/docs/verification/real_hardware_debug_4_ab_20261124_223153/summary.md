# REAL-HARDWARE-DEBUG-4 SLAM 队列 A/B 验证

- RUN_ID：`real_hardware_debug_4_ab_20261124_223153`
- 结果：`PARTIAL`
- 范围：保持禁动，只对 SLAM `scan_queue_size` 做 A/B；没有启动导航或控制链。

## 结果

将运行时默认队列深度 1 与候选深度 5 比较。A=1 的 60 秒窗口内，日志从 2 条 `queue is full` 增至 5 条（新增 3 条）；B=5 的两个 60 秒窗口和一次清理探针后的 60 秒窗口均为 0 条。B2 与清理探针后的窗口也均未出现 TF 缓存时间戳过旧日志。

该结果支持队列深度是本次 message-filter 队列满的主要因素。它不能证明其它时段、运动建图或地图质量已通过。首个 B 实例在其测量窗口之后曾累计 4 条旧 TF 时间戳记录，B2 及干净窗口未复现。

| 检查 | 结果 |
|---|---|
| 当前 `slam_toolbox` | `active [3]` |
| 当前 `scan_queue_size` | 5 |
| 当前 `/scan` | 驱动 1 个发布者，SLAM 1 个订阅者 |
| 当前 `/map` | 1 个发布者；静止地图样本 `237x172`，分辨率 `0.05 m` |
| `map -> odom` | B2 启动后曾短暂等待，随后连续可查询；长期稳定性尚未验收 |
| `/cmd_vel` | 发布者 0，订阅者 1 |
| Nav2 / Explorer / velocity_gate | 未启动 |
| 运动服务 / 运动指令 | 未调用 / 未发送 |

## 改动与安全

只修改了工程配置 `extra_packages/fishbot_bringup/config/slam.yaml`，增加 `scan_queue_size: 5`。Windows 工程与 Ubuntu 实际工作空间配置 SHA256 均为 `789aa77ae1838d8b20bf1d6f9cb6e6516ab84704256f96f5b27197aecc7ebfe0`。运行时只重启了 SLAM；雷达驱动、运控板通信、description 和 odom TF 保持运行。

未烧录固件、未改 ESP32-S3、未启动 Nav2/Explorer/velocity_gate、未调用运动服务、未发布运动指令。两个遗留的只读 `/scan` 频率探针已按精确 PID 清理；最终 `/scan` 订阅者数量回到 1。

结论：保留 `scan_queue_size: 5` 作为当前静止观察配置，SLAM 队列问题在本轮观察条件下显著改善；整体仍为 `PARTIAL`，不代表地图质量、移动建图或导航通过。
