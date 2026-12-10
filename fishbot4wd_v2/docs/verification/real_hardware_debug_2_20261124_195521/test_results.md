# 测试结果

| 项目 | 状态 | 证据 |
|---|---|---|
| 雷达板 TCP 对端身份 | PASS | 当前 ESTABLISHED peer `192.168.1.123` |
| Ubuntu `8889` 监听 | PASS | `ss -lntp` |
| TCP 连续收包 | PASS | `laser.log` bytes/packets/last_data_age |
| YDLIDAR 驱动启动 | PASS | `/fishbot_laser_driver_node` 在线 |
| `/scan` 话题存在 | PASS | 1 个真实 publisher |
| `/scan` 频率 | PASS（本轮观察窗口） | 约 11.1 Hz |
| `/scan` 数据质量 | PASS（样本） | 707 点、有限距离值、frame_id 正确 |
| TF（启动 description 前） | BLOCKED | 无 `/tf`、`/tf_static` 发布者 |
| SLAM/Nav2/Explorer | NOT_RUN | 本轮禁止启动 |
| 运动与 `/cmd_vel` | NOT_RUN | 未发送命令 |

状态含义严格区分：`PASS` 仅表示该项取得本轮对应证据；不代表整车或导航通过。

## 20:12 TF 复测

| 项目 | 状态 | 证据 |
|---|---|---|
| description 组件 | PASS | `robot_state_publisher` 与 `fishbot_odom_tf_broadcaster` 在线 |
| TF 拓扑 | PASS | 五条目标变换均可查询 |
| 动态 odom TF | PASS | 15 秒内 299 条 `odom->base_footprint` |
| scan 时间戳变换 | PASS | `last_scan_stamp_transformable=true` |
| verify_tf.py | PASS | 退出码 0，`passed_tf=true` |
