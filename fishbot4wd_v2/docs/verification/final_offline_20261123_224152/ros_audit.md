# ROS 软件侧源码审计

## 范围与限制

本次只读 Windows 工程中的 ROS 源码、启动脚本和 YAML，没有启动 ROS CLI、节点、Agent、Docker 或传感器。`/home/kiki/fishbot4wd_v2/`、`/home/kiki/fishbot_ws/`、`/home/kiki/ydlidar_ws/` 在 Windows 主机不可见；WSL 无已注册发行版。因此无法核实 Ubuntu 实际源代码、`install/` 内容、ROS_DOMAIN_ID 现场值或运行时图。

## 本地源码观察

| 检查点 | 代码证据 | 结论 |
|---|---|---|
| Gate 默认状态 | `extra_packages/fishbot_autonomy/fishbot_autonomy/velocity_gate.py` 初始化 `self.enabled = False` | 源码默认禁动；不能据此证明当前部署进程状态 |
| Explorer 默认状态 | `extra_packages/fishbot_autonomy/fishbot_autonomy/frontier_explorer.py` 初始化 `self.enabled = False` | 源码默认禁用；不能据此证明运行时状态 |
| 启动链 | `tools/start_autonomy.sh` source Lyrical 与 `$HOME/fishbot_ws/install/setup.bash`，导出 domain 0 后启动 `fishbot_autonomy exploration.launch.py` | 若用户运行该脚本，会创建 Nav2 controller/planner/BT navigator、lifecycle manager、Gate、Explorer；本次未执行 |
| 速度参数链 | `exploration.launch.py` 从 `navigation.yaml` 取默认线速度并同时传入 controller 与 Gate | 静态源码匹配，不是运行时参数快照 |
| 倒车与 RPP | `navigation.yaml` 有 `allow_reversing: false`；当前 YAML 将 regulated/cost-regulated linear velocity scaling 关闭 | 配置事实；未验证安装空间是否一致 |
| micro-ROS Agent | `tools/agent_guard` 代码/文档描述 host network、UDP 8888 约束；安装后的 `/home/kiki/start_agent.sh` 并非 Windows 工程可见的权威部署文件 | 可审查守护器逻辑，不能确认远端实际 Agent 镜像、命令或进程 |
| YDLIDAR | `tools/start_laser.sh` 使用已安装的 `~/ydlidar_ws/install/.../ydlidar_node`，参数 `protocol:=net`、`socket_port:=8889` | 源码预期 TCP 8889；运行服务与工作空间版本未知 |
| ROS 源与 install 对照 | Windows 可见 `extra_packages/` 源；Ubuntu install 前缀不可访问 | `BLOCKED_NOT_VERIFIABLE`，不报告 parity 通过 |

## 需要现场/Ubuntu 证据

- 对 `extra_packages` 与 Ubuntu `src/`、`install/` 的关键 Python、launch、YAML 文件逐文件 SHA256 比较。
- 核对 VM 当前 `ROS_DOMAIN_ID`、启动命令、实际 Agent 容器/镜像/UDP 8888 参数、YDLIDAR TCP 8889 参数。
- 在门控禁用和物理禁动确认后，另行授权只读运行时 ROS 图/生命周期/端点检查。本轮没有该授权，也没有执行。

不得把本文件中的源码默认值称为实际 ROS 图状态。
