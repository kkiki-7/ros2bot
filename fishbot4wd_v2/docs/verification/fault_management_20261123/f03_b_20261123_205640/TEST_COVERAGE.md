# F03-B 测试覆盖与验证状态

## 当前测试设计

`test/native_faults/test_faults.cpp` 有 59 个命名测试组；目前仅静态读取计数，没有执行。通过 `tools/verify_fault_management.py` 编译实际 `FaultManager`、实际控制/故障函数和真实 `DiagnosticPcnt` 适配器，外设、时钟与 RTOS 使用 host stub。授权正向路径以显式测试宏和合成证据运行。

新增/扩展覆盖：

- 14 类单独前置条件缺失，包括 `encoders_valid/coherent/trusted`、approved timing、无 pending faults、完整快照、无活动运动任务、epoch 已失效及 baseline 已重建。
- 缺失 authority、未批准 policy、request ID 为零或不匹配、过期/未来 timestamp、wrap-safe timestamp、pending 过期和新 generation 重试。
- pending 事务中过期通过实际提取的 `process_control_safety_events()` 验证锁定、命令 epoch 变化和 `motion_allowed=false`。
- 无测试宏的 `test/native_faults/test_rearm_production_lock.cpp` 通过 `verify_fault_management.py` 单独编译/运行；将正向证据和批准 policy 全设为 true，生产 authority 仍拒绝并保持锁定。
- 既有用例覆盖普通 Twist/配置不可解锁、旧 epoch、reboot 到 BOOT_LOCKED、新故障和 stop 取消 pending、并发命令/通知、只读快照及 F02 PCNT untrusted。

## 验证执行结果

| 验证项 | 状态 | 证据/限制 |
|---|---|---|
| 源码与输入路径审查 | PASS（离线静态审查） | 本轮文件定位见 `rearm_input_audit.md`；不代表运行态或硬件行为 |
| JSON/归档哈希检查 | PASS（本轮收尾校验） | `summary.json`、`changes.json`、`consistency.json` 可解析；`manifest.json` 列出的 SHA256/大小逐项复核，不含 manifest 自身 |
| Python runner 语法解析 | PASS | `verify_fault_management.py`、`verify_control_boundary.py` 通过 `ast.parse`；没有执行 runner |
| 59 组原生状态机/故障测试 | NOT RUN | 当前 Windows 环境找不到 `g++`、`clang++`、`cl`；不把 F02/F03-A 既有 124 组通过算入本轮 |
| ASan/UBSan/float-cast-overflow | NOT RUN | 依赖 C++ 编译器；无本轮 sanitizer 结果 |
| 并发/竞态压力测试 | NOT RUN | 同上；即使 host sanitizer 通过也不证明 ESP32/FreeRTOS 时序 |
| F01/F02/F03/F07/F09/F10/F12/F14/F19 回归 | NOT RUN | 没有本地 C++/PIO toolchain；既有归档仅作基线参考 |
| PlatformIO 固件完整构建 | NOT RUN | `pio`/`platformio` 命令与本地 `.platformio` 包目录不存在；未联网安装依赖或连接 Ubuntu |
| RAM/Flash/ELF/MAP/固件 SHA | NOT PRODUCED | 未构建；基线 SHA 仍是父阶段 `886d9d88aabbfb40dc7c1fca340b0bbdcc68c23493218bbd9f338461fe049143`，不是本轮固件 |
| Windows/Ubuntu 输入一致性 | NOT CHECKED | 本轮只在当前 Windows 工作区修改，未连接或同步 Ubuntu |

因此不得报告原生测试 PASS、固件构建 PASS 或新固件已生成。完成验证需要在获准的离线 C++ 与锁定版 PlatformIO 环境中运行记录的 runner，并复核部署源哈希；不需要也不应给机器人上电或连接串口。
