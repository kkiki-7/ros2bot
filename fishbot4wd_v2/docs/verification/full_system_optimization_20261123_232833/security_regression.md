# 安全回归

| 安全约束 | 检查 | 结果 |
|---|---|---|
| Gate 默认禁用 | velocity_gate.py 仍为 self.enabled = False | PASS（静态） |
| Explorer 默认禁用 | frontier_explorer.py 仍为 self.enabled = False | PASS（静态） |
| 不允许倒车 | navigation.yaml 仍为 allow_reversing: false | PASS（静态） |
| F10 可信状态 | checked_control_io.cpp 仍固定 coherent=false; trusted=false | PASS（静态） |
| F03/F02 锁定 | control_faults.h 的不可信计数和授权前置条件未改动 | PASS（文件未在本轮修改） |
| 运动命令路径 | exploration 仍将 controller 输出 remap 到 /autonomy/cmd_vel_raw，Gate 仍负责 /cmd_vel | PASS（静态） |
| 自动倒车/速度放宽 | 本轮无相关修改；未新增运动服务调用 | PASS（静态） |
| 电气禁动 | 软件修改不能证明电气禁动 | BLOCKED_HARDWARE |

本轮不启动 ROS、不启用 Gate/Explorer、不发送运动命令、不接触真实串口、不上电、不烧录。
