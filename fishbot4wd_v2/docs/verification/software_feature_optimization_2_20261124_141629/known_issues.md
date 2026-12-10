# 已知问题

1. /home/kiki/fishbot_ws/install 与本轮源码不一致，不能使用本轮新的地图校验和 exploration guard；需要用户决策后在 Ubuntu 备份并构建部署。
2. 当前只读 ROS 图没有业务节点；scan/odom/TF/SLAM/Nav2 运行健康未测量。
3. Agent 已运行，但没有把 Agent client、板端 IP、会话和 ROS endpoint 关联起来。
4. 没有独立电机电气禁动路径；禁止以软件零速替代硬件急停。
5. F10 PCNT exactly-once、四路 coherent、F03 独立人工授权仍无硬件证据。
6. Ubuntu Python 3.14 与历史 Lyrical/安装包组合虽能完成本轮临时构建，但不应据此假定完整实车栈兼容。
7. PGM/PNG 解析器是地图文件结构校验，不代表地图语义、分辨率正确性或 SLAM 质量已验证。
8. 任务状态与系统健康仍分散在多个 topic/脚本，没有统一持久化诊断 manifest。

