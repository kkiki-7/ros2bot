# 已知问题

1. SLAM message filter 队列持续满（专项诊断时日志约 172 条），当前运行时 `scan_queue_size=1`，输入约 11.2 Hz、`minimum_time_interval=0.1 s`；该节拍关系高度可疑，但尚未通过参数 A/B 试验完全归因；另有约 4 条 TF 缓存时间戳过旧记录。
2. `map -> odom` 在后续观察窗口出现过，但首次查询仍报告 `Invalid frame ID map`，稳定性尚未证明，不能进入保存地图或 Nav2 定位验收。
3. 当前地图只是在静止状态的初始栅格，不代表环境地图质量。
4. 本轮没有调大队列、修改 `slam.yaml` 或重启任何已运行节点；只清理了本轮留下的 `tf2_echo` 只读探针进程。
