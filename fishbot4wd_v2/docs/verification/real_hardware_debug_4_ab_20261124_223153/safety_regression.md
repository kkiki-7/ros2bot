# 禁动回归

| 项目 | 结果 | 证据 |
|---|---|---|
| `/cmd_vel` 发布者 | PASS | 0；运控板仅为订阅者 |
| YDLIDAR | PASS | `/scan` 1 个发布者，`laser_frame` |
| SLAM | PASS（运行状态） | `active [3]`，`scan_queue_size=5` |
| description / odom TF | 保持运行 | 未重启或修改 |
| Nav2 / Explorer / velocity_gate | NOT_RUN | 节点未出现 |
| 运动服务 | NOT_RUN | 未调用 |
| 运动命令 | NOT_RUN | 未发布 |
| 固件烧录 | NOT_RUN | 无烧录操作 |
| 探针清理 | PASS | 仅终止本轮发现的两个 `ros2 topic hz /scan --window 20` 只读探针 PID；最终无残留探针 |

本表只证明本轮没有通过 ROS 发布运动命令。它不是电气急停或硬件禁动装置验收。
