# `/scan` 与 TF 一致性

- `/scan` publisher：`fishbot_laser_driver_node`。
- `/scan.header.frame_id`：`laser_frame`。
- URDF link：存在 `laser_frame`。
- `base_link -> laser_frame`：`(-0.09, 0, 0.07)`（运行时 URDF 关系）。
- `base_footprint -> laser_frame`：`(-0.09, 0, 0.145)`。
- 15 秒内 `/scan` 收到 168 帧，最后一帧 707 点。
- 最后一帧时间戳可通过 `odom -> laser_frame` 查询。

一致性判定：**PASS（本轮静止观察窗口）**。外参仍属于历史近似值，未由本轮机械测量重新确认。
