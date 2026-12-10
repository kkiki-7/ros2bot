# 阶段门禁

门禁顺序固定为：

`PRE-HARDWARE-SAFETY → HARDWARE-SAFETY-READY → PCNT-BENCH-VERIFICATION → STATIC-LINK-DIAGNOSTICS → CONTROLLED-HARDWARE-VALIDATION → MOTION-ACCEPTANCE`

| 阶段 | 进入条件 | 退出条件 | 当前 |
|---|---|---|---|
| PRE-HARDWARE-SAFETY | 整车断电；只读资料可审计；安全边界已声明 | 驱动器/供电资料齐全；独立禁动方案评审通过；外部急停/台架可验证 | **当前阶段** |
| HARDWARE-SAFETY-READY | 有独立电机隔离和保留逻辑/传感器供电的台架；器件额定值、接线和失电状态有记录 | 断动力、MCU 复位、通信断开、GPIO 浮空和急停反馈测试均证明禁动；用户现场确认 | 未满足 |
| PCNT-BENCH-VERIFICATION | 上一阶段通过；芯片 revision/TRM/Errata、编码器规格和参考仪器齐全 | E01-E10 通过；事件、回绕、延迟、skew、reset 和累计误差有原始数据 | 未满足 |
| STATIC-LINK-DIAGNOSTICS | PCNT 台架不放行运动；固件输入和安全版本可复现 | 仅在禁动台架上验证供电、串口/通信、初始化、故障锁存和只读传感器链路 | 未满足 |
| CONTROLLED-HARDWARE-VALIDATION | 静态链路通过；外部急停看护；测试场地和电池/负载记录齐全 | 用户批准的低风险、限速、可随时断动力验证通过；不自动导航 | 未满足 |
| MOTION-ACCEPTANCE | 前述阶段独立记录均通过，Gate/Explorer/ROS 版本和参数冻结 | A/B、恢复、地图和停止判据按独立 RUN 完成 | 未满足 |

## 强制区分

- 安全方案设计完成 ≠ 硬件禁动已验证。
- 固件构建成功 ≠ 板端已烧录/运行。
- 编码器波形通过 ≠ 四轮同步快照通过。
- ROS 节点存在 ≠ 控制链正常。
- 软件归零 ≠ 电机端电气无能量。
- 静止链路通过 ≠ 允许运动。

任何阶段退出条件缺一项，保持当前阶段并记录 `BLOCKED`；不跳级、不连续重启、不通过软件标志绕过。
