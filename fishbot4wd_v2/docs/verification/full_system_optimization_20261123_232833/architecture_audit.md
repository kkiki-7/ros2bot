# 全系统架构审查

## 分层

| 层 | 主要组件 | 本轮观察 |
|---|---|---|
| 硬件/固件 | ESP32-S3、四路 MCPWM、四路 legacy PCNT、PID、micro-ROS UDP、IMU/OLED/ADC | F10 计数可信性和独立电机禁动仍无硬件证明；本轮不改固件。 |
| 传输 | micro-ROS Agent UDP 8888、ROS 2 图、YDLIDAR TCP 8889 | Ubuntu 实时图和 install parity 在 Windows 不可见；启动脚本错误提示不足，已补预检。 |
| 感知/TF | /scan、/odom、robot description、TF、SLAM Toolbox | 依赖现场数据的新鲜度/TF 结论仍不能由静态源码得出。 |
| 导航 | Nav2 controller/planner/BT/lifecycle、costmap、Gate、Explorer | exploration launch 原先没有重复图保护，已加启动前拒绝。 |
| 地图 | map_saver、YAML/PGM、SLAM posegraph/data | 保存后原先没有明确元数据/路径校验，已补独立校验入口。 |
| 诊断/记录 | tools、verification 目录、阶段报告 | 本轮新增可审计实现日志、测试结果和哈希记录。 |

## 关键问题

1. 地图保存链在 map_saver 成功后可能留下格式正确性、字段合法性或路径逃逸问题，且失败信息不够集中。
2. exploration 启动可以与已有 Nav2/Gate/Explorer 同名节点并存，造成重复端点或多个控制链。
3. 固定 ROS workspace 缺失时脚本只依赖 source 的底层错误，难以区分 ROS 安装、workspace install 和雷达可执行文件缺失。
4. F10 legacy PCNT 的 limit/reset/重复事件/四路一致快照没有证据，不能通过软件重构宣称已解决。
5. 独立电机电气禁动路径、板端授权行为、Ubuntu 源/install 一致性仍需要现场或台架证据。

本轮只实施前三项可离线验证的改进，没有触碰后两项安全阻塞。
