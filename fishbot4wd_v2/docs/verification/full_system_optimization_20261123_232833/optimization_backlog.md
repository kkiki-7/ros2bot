# 优化清单

评分按影响、风险、可测试性和硬件依赖综合判断；完成状态不等于系统整体放行。

| ID | 优先级 | 模块 | 问题/证据 | 方案 | 状态 |
|---|---|---|---|---|---|
| P0-01 | P0 | 电机安全 | 没有经验证的独立电机禁动路径；PRE-HARDWARE-SAFETY 报告 | 取得驱动器原理图并建立失电安全隔离/急停台架 | BLOCKED_HARDWARE |
| P0-02 | P0 | 编码器/F10 | PCNT exactly-once 和四路 coherent 未证明；f10_decision.md | 先补芯片 revision/TRM/errata，再做台架波形验证 | BLOCKED_HARDWARE |
| P0-03 | P0 | F03 | 独立人工授权来源和真实操作者输入未验证 | 保持故障锁存，完成硬件/身份来源设计后再接入 | BLOCKED_HARDWARE |
| P1-01 | P1 | 地图 | map YAML/image 字段和归档路径缺少最终校验 | 新增严格校验并接入保存脚本 | DONE（本轮） |
| P1-02 | P1 | ROS 启动 | exploration 可与已有 Nav2/Gate/Explorer 重复 | OpaqueFunction 启动前图冲突检查 | DONE（本轮） |
| P1-03 | P1 | ROS 启动 | 缺失 setup/install/雷达 executable 的报错不清晰 | 统一只读 preflight | DONE（本轮） |
| P1-04 | P1 | ROS 部署 | Windows 无法确认 Ubuntu src/install parity | Ubuntu 侧逐文件 SHA256 核对 | BLOCKED_NOT_VERIFIABLE |
| P1-05 | P1 | 感知/TF | scan/odom/TF freshness 只能由现场数据确认 | 禁动条件下单独运行时审计 | NOT_RUN |
| P1-06 | P1 | Agent/雷达 | 重连、超时和容器/原生版本一致性仍需现场日志 | 采集 socket、Agent、YDLIDAR 日志并建恢复验收 | NOT_RUN |
| P2-01 | P2 | 诊断 | 缺少统一只读状态汇总（节点、Agent、雷达、Gate、地图） | 复用现有工具设计只读报告，不伪造指标 | PLANNED |
| P2-02 | P2 | 地图/定位 | SLAM 与 AMCL/map_server 切换需独立门禁 | 增加静态地图加载前检查和记录模板 | PLANNED |
| P2-03 | P2 | 任务管理 | 导航失败分类、取消和恢复记录需统一 | 扩展现有 Explorer/Gate 状态记录 | PLANNED |
| P3-01 | P3 | 工程质量 | 依赖版本、构建输入和文档需要长期可复现 | 等待固定依赖归档后完善 manifest | BLOCKED |

本轮共记录 13 项重点问题，其中 3 项已直接实施。
