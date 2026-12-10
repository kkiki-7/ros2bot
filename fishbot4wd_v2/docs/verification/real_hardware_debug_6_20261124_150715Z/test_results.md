# 测试结果

| 检查 | 状态 | 实际证据 |
|---|---|---|
| Windows/Ubuntu 配置 SHA256 | PASS | 两端均为 `789aa77ae1838d8b20bf1d6f9cb6e6516ab84704256f96f5b27197aecc7ebfe0` |
| `scan_queue_size` | PASS | 主窗口前后运行值均为 5 |
| SLAM 生命周期/进程 | PASS | `active [3]`，PID 14112 保持不变 |
| 300 秒 `/scan` | PASS | 2842 帧，约 9.47 Hz；无时间戳倒退 |
| 300 秒 `/odom` | PASS | 5988 帧，约 19.96 Hz；无时间戳倒退 |
| 300 秒 `/map` | PASS | 151 帧，约 0.50 Hz，尺寸与数据合法 |
| 300 秒 queue-full 新增 | PASS | 0 |
| 300 秒旧 TF 错误新增 | PASS（经时间戳校正） | 0；首采集器输出的 5 条为窗口前历史记录 |
| 邻近时段旧 TF 错误 | PARTIAL | 归档日志累计 14 条：5 条在主窗口前、9 条在主窗口后；最新一条 scan stamp 比日志时间早约 0.905 秒 |
| 主窗口 `map -> odom` | PARTIAL | 1140/1143 次成功，3 次初始 TF buffer 预热失败 |
| 补充 60 秒五条 TF 边 | PARTIAL | 每边 226/227，除 odom->base_footprint 为 227/227；失败均为首次缓冲预热 |
| TF 时间戳一致性 | PARTIAL | `map -> odom` 时间差均值 -0.282 秒、最大值 -0.241 秒；平均领先 282 ms，至少领先 241 ms；最大领先量未确定 |
| CPU/RSS | PASS（静止负载） | 60 秒 CPU 均值约 1.52%、峰值 2.00%；RSS 保持 63108 KiB |
| 地图值域与尺寸连续性 | PASS | 无非法数据、无尺寸/原点/已知格数变化 |
| 移动地图质量 | NOT_RUN | 本轮保持静止，没有保存地图或进行运动 |
| Nav2/自主导航/运动 | NOT_RUN | 禁止范围内未执行 |

采集器说明：300 秒 probe 输出了完整计数与结束汇总，但 shell 在最终 JSON 后将 here-document 终止符额外交给 Python，故命令最终退出码为 1。Python 在该语句前已执行 executor shutdown、节点销毁和 `rclpy.shutdown()`；终态 ROS 图确认没有残留 probe。60 秒补充采集同样在输出最终汇总和清理后退出码为 1。结果只采用终端中明确输出的汇总字段，不将该退出码伪装成 PASS。
