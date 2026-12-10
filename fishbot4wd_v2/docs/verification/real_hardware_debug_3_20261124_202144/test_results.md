# 测试结果

| 检查 | 状态 | 结果 |
|---|---|---|
| fishbot_description 包存在 | PASS | source/install 均存在 |
| launch/install 一致 | PASS | symlink 与 SHA256 一致 |
| robot_state_publisher | PASS | 节点在线 |
| `/tf_static` 发布者 | PASS | 1 个 robot_state_publisher |
| `/tf` 发布者 | PASS | 2 个预期发布者 |
| base_link | PASS | TF 可查询 |
| laser_frame | PASS | URDF 与 `/scan` 一致 |
| base_link -> laser_frame | PASS | 运行时可查询 |
| odom -> base_footprint | PASS | 动态 TF 可查询 |
| scan 时间戳变换 | PASS | `last_scan_stamp_transformable=true` |
| `/joint_states` | NOT_REQUIRED | 无发布者；车轮关节均 fixed |
| map -> odom | NOT_RUN | 等待 SLAM/AMCL |
| 运动安全回归 | PASS | 无 `/cmd_vel` 发布者，未启动运动节点 |
