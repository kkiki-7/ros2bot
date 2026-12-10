# 安全回归

| 约束 | 结果 |
|---|---|
| Gate 默认禁用 | PASS；velocity_gate.py 未修改，self.enabled=False |
| Explorer 默认禁用 | PASS；frontier_explorer.py 未修改，self.enabled=False |
| allow_reversing=false | PASS；navigation.yaml 未修改 |
| F10 trusted/coherent | PASS；checked_control_io.cpp 未修改，仍为 false |
| F03 授权条件 | PASS；control_faults.h 未修改 |
| 运动路径 | PASS；本轮没有新增 /cmd_vel 发布者或运动服务 |
| Agent/ROS | PASS（边界）；只读检查和 /tmp 构建，未启动/停止 Agent 或业务节点 |
| 电气禁动 | BLOCKED_HARDWARE；软件不能证明电机断电或急停 |

本轮未发送运动命令，未启用 Gate/Explorer。

