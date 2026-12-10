# TF 发布者审计

| 关系 | 负责节点 | 结果 |
|---|---|---|
| `map -> odom` | SLAM/AMCL | NOT_RUN；本轮不应存在 |
| `odom -> base_footprint` | `fishbot_odom_tf_broadcaster` | PASS；动态发布 |
| `base_footprint -> base_link` | `robot_state_publisher` | PASS；`/tf_static` |
| `base_link -> laser_frame` | `robot_state_publisher` | PASS；`/tf_static` |
| `base_link -> 各车轮` | `robot_state_publisher` | PASS；fixed 关节 |

当前 `/tf` 发布者为两个预期节点，`/tf_static` 发布者为一个 `robot_state_publisher`；未发现重复的同职责发布者。
