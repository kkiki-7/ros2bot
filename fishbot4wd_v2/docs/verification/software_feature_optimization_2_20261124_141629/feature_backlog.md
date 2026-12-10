# 第二轮功能清单

| ID | 优先级 | 问题 | 证据 | 处理 |
|---|---|---|---|---|
| P0-S1 | P0 | 电气禁动、PCNT exactly-once、F03 独立授权仍无硬件证据 | PRE-HARDWARE-SAFETY/F10/F03 报告 | BLOCKED；保持原安全锁 |
| P1-S1 | P1 | 地图加载校验弱于保存校验 | localization.launch.py 原始 image-only 检查 | DONE；共享严格校验 |
| P1-S2 | P1 | 非空但损坏的 PGM/PNG 可进入 map_server | mapping_checkpoint.py 原始 size-only 检查 | DONE；栅格结构校验 |
| P1-S3 | P1 | 探索启动发现窗口短于其他 bringup guard | exploration.launch.py 原 0.3 s | DONE；统一 1.5 s |
| P1-S4 | P1 | bringup 共享 Python 模块未进入 install | fishbot_bringup 原无 Python 安装配置 | DONE；ament_cmake_python |
| P1-S5 | P1 | Ubuntu install 与 Windows 新源码不一致 | Ubuntu 现有 install SHA 等于旧 Windows 基线；缺 validate_map.py | BLOCKED_DEPLOYMENT；仅临时 install 验证 |
| P2-S1 | P2 | 没有统一只读系统健康报告 | 现有 observe_autonomy.py 等工具分散 | PLANNED |
| P2-S2 | P2 | 定位初始位姿与定位质量没有统一任务记录 | localization 仅加载 map/AMCL，无初始 pose 服务流程 | PLANNED |
| P2-S3 | P2 | 任务进度/失败原因虽有 exploration_status，但没有持久化 manifest | frontier_explorer.report 仅发布 String | PLANNED |
| P3-S1 | P3 | 固件构建依赖和 Ubuntu 部署复现仍不完整 | FINAL-OFFLINE | BLOCKED |

本轮重点清单 10 项，完成 4 项，1 项部署阻塞，3 项 P2 计划，3 项 P0 继承阻塞。

