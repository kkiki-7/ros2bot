# map→odom 与时间审计

- description 提供 `odom -> base_footprint -> base_link -> laser_frame`。
- `/scan` 最后帧：`frame_id=laser_frame`，年龄约 0.09 s。
- 外部 TF buffer 可在扫描时间戳查询 `odom -> laser_frame`。
- `tf2_echo map odom` 仍提示 `map` frame 不存在；本轮没有可确认的 `map -> odom`。
- SLAM `/tf` publisher 已存在，但尚未观察到有效 map frame 变换。

`map -> odom` 结果为 **BLOCKED/PARTIAL**，不能用 `/map` 消息存在替代。
## 后续只读复核

- 命令：`ros2 run tf2_ros tf2_echo map odom`
- 结果：首次等待输出 `Invalid frame ID "map"`；随后在同一观察窗口输出连续 `At time ...` 变换样本，平移接近 0、旋转接近单位四元数。
- 判定：`map -> odom` 在该窗口内曾可查询（PARTIAL）；尚未证明启动后始终可用，也未进行运动或回环验证。
- 同期日志：`queue is full` 约 61 条，TF 缓存时间戳过旧 2 条。
