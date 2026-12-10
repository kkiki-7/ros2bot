# ROS 审计

## 本轮源码核对

- exploration.launch.py 创建 controller、planner、BT navigator、lifecycle manager、Gate 和 Explorer；新增 OpaqueFunction 只在创建这些节点前读取现有 ROS 图。
- 冲突名单：controller_server、planner_server、bt_navigator、lifecycle_manager_autonomy、fishbot_velocity_gate、fishbot_frontier_explorer。
- 冲突时抛出明确 RuntimeError；不会自动停止已有节点，也不会尝试重启或清理。
- tools/start_* 仍使用 Ubuntu 实际路径和 domain 0；新增预检只读取文件、不会启动业务节点。
- 雷达 supervisor 仍使用 TCP 8889 的既有参数；本轮没有改变端口或重启策略。

## 未验证

Windows 无 ROS 运行时；未执行 launch、节点发现、QoS、TF、生命周期、Agent、YDLIDAR 或真实图核验。Ubuntu 的 src/install 一致性、ROS_DOMAIN_ID 和实际容器状态必须现场回传。
