# 安全回归

| 项目 | 结果 |
|---|---|
| `/cmd_vel` 发布者 | PASS：0 |
| 底盘节点 | 仅订阅 `/cmd_vel`，未收到本轮控制消息 |
| YDLIDAR | PASS：保持 `/scan` 发布 |
| description/TF | 已运行 |
| SLAM | 已运行，active |
| Nav2 | NOT_RUN |
| Explorer | NOT_RUN |
| velocity_gate | NOT_RUN |
| 运动服务 | NOT_RUN |
| 运动指令 | NOT_RUN |

软件静止观察不等同于电气急停或运动安全验收。
