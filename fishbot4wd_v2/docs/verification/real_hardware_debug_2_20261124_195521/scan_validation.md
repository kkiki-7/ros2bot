# `/scan` 验收

## 实际观测

- 节点：`/fishbot_laser_driver_node`。
- publisher count：1。
- 15 秒诊断：`scan_count=167`。
- `ros2 topic hz /scan`：约 `11.1 Hz`，窗口内约 `0.065–0.291 s` 间隔。
- 样本点数：707。
- `frame_id`：`laser_frame`。
- `angle_min`/`angle_max`：约 `-3.10` 到 `3.06 rad`。
- `range_min=0.01 m`、`range_max=8.0 m`。
- `ranges` 同时含有限距离值和无穷远值；示例有限值约 `0.45–3.4 m`，不是全零或全无穷。
- 驱动日志 bytes/3s 约 `20.8 kB`，valid packets/3s 约 `264–268`，`last_data_age` 多数小于 `0.03 s`。

## 判定

| 条件 | 状态 |
|---|---|
| `/scan` 存在 | PASS |
| 持续发布 | PASS |
| 频率稳定在约 11 Hz | PASS（本轮窗口） |
| 时间戳存在 | PASS（样本） |
| frame_id 与驱动配置一致 | PASS |
| 测距值有效 | PASS（样本与统计日志） |

雷达数据链路本轮标记 **PASS**。这不包含 TF、地图质量或导航验收。
