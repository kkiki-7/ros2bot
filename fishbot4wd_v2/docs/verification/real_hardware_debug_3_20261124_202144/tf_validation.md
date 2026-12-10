# TF 验证

现有 `verify_tf.py` 15 秒结果：

```json
{
  "odom_count": 253,
  "scan_count": 168,
  "dynamic_tf_counts": {"odom->base_footprint": 299},
  "tf_publishers": ["robot_state_publisher", "fishbot_odom_tf_broadcaster"],
  "scan_frames": ["laser_frame"],
  "last_scan_points": 707,
  "last_scan_stamp_transformable": true,
  "passed_tf": true
}
```

进程退出码为 `0`。运行时可查询：

- `odom -> base_footprint`
- `base_footprint -> base_link`
- `base_link -> laser_frame`
- `base_footprint -> laser_frame`
- `odom -> laser_frame`

`map -> odom` 未查询，因本轮未启动定位或 SLAM。
