# 安全回归

| 项目 | 状态 | 证据 |
|---|---|---|
| `/cmd_vel` 发布者 | PASS | 0；底盘仅保留订阅者 |
| Nav2 | NOT_RUN | 未启动 |
| Explorer | NOT_RUN | 未启动 |
| SLAM | NOT_RUN | 未启动 |
| velocity_gate | NOT_RUN | 未启动 |
| 运动服务 | NOT_RUN | 未调用 |
| 运动指令 | NOT_RUN | 未发布 |
| YDLIDAR | PASS | `/scan` 持续发布，未关闭 |
