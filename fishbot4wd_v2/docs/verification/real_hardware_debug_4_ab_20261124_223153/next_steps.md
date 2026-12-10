# 下一步

1. 保持当前 `scan_queue_size: 5`，继续只做静止观察；不要启动 Nav2、Explorer 或 velocity_gate。
2. 观察期间不并行运行未受控的 `ros2 topic hz` 探针。若需要重新测量 `/scan` 频率，使用单个限时探针并确认退出后订阅数恢复为 1。
3. 继续记录 SLAM queue-full、旧 TF timestamp、`map -> odom` 可查询情况以及 `/scan` 时间戳；若旧 TF 错误重现，比较 scan 与 odom TF 时间戳和系统时钟，不继续增加队列值掩盖时序错误。
4. 只有在较长静止窗口中队列丢弃停止、TF 稳定且 `/map` 持续更新后，才考虑静止地图保存验证。
5. 保存地图通过不等于运动许可。真实移动建图、Nav2 与运动验收仍需独立安全阶段和明确授权。
