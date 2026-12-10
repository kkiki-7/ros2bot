# F10 后续测试计划（方案，仅离线设计）

本文件不表示以下测试已执行。真实硬件步骤必须另行授权，并先具备独立、可靠的电机禁动/台架条件；本轮不要求上电、拆线、接串口或运行测试板。

## 1. 离线 C/C++ 故障注入

- 用实际 Esp32PcntEncoder ISR/getTicks 函数及实际 DiagnosticPcnt/候选函数，Mock 当前 IDF API；分别在 raw 读取前后注入 H/L event、ISR 进入/退出、API error、reset、clear。
- 注入同一 event pending 时 2、N 次越限并验证候选明确报告 ambiguity 或禁止声称 exact count；测试双方向和 event 状态同时置位。
- 执行 event 读与 clear/ISR、pause/resume、重新 init 并发；每次失败不得沿用前一批数据或向 Kinematics/PID 传部分有效四轮值。
- 覆盖 16-bit raw 模差边界、半范围歧义、reset epoch 跳变、64-bit 加减边界/饱和、32-bit timestamp wrap、batch sequence wrap。
- 将读 API 返回失败但输出参数未写的情形注入，保证状态 invalid 且不折算成零速/旧值。
- 使用 ASan、UBSan、signed-integer-overflow 和并发工具（TSan 在宿主支持范围内）；准确记录仿真边界，不作为硬件计数通过。

## 2. 静态与构建验证

- 编译固定依赖 PlatformIO 环境，不升级 SDK；检查当前实际 header/API、链接符号与实现路径。
- 证明控制路径不调用旧 `getTicks()`，不将诊断 raw 误标 trusted；所有 PCNT/MCPWM API 结果都有明确传播。
- 检查 ISR 常驻代码/栈、critical section、原子宽度、控制周期调用次数；静态检查不是 WCET 证据。
- 保持四轮整组验证先于 Kinematics/PID；验证 any-wheel-invalid 都触发整组无效及 F03 锁存。
- 构建仅能证明可链接，不证明 limit event 不丢、API 真实成功或物理轮速准确。

## 3. 未来板端脉冲台架（当前 BLOCKED）

先有独立可靠的电机禁动台架。由有校准依据的脉冲源或编码器模拟器逐路注入，参考计数器独立记录；测试低/高 limit 邻域、正反连续限值、事件在屏蔽/延迟期间重复、API read/reset/init/error、四路同时及错相边沿。记录 pulse 波形、参考总数、PCNT raw/event、ISR进入/退出时间、任务/中断/flash负载、错误统计和固件/SDK SHA。

根据编码器规格与应用工作负载先建立输入上界和测量方法，不在本计划写入频率/间隔/延迟数值。超出受验证域应可判 invalid/latch，不能 wrap 后继续运行。

## 4. 未来机械/实车验证（不在 A1）

只有单轮台架证明通过、独立电机急停有效、恢复流程与授权已审核后，才另行评估低速无障碍实测。对比已知转数/位移/方向、静止噪声、四轮同步采样偏差、长期计数、停机和异常锁定；现场结果必须与编码器标准及运动学误差验收值匹配。触碰、撞击或轮胎堵转不作为编码器累计的初级测试手段。

## 必须记录

固件/源码/依赖 SHA、芯片 revision、硬件接线、PCNT unit/channel、参考仪器校准、pulse 频率和方向、测试窗口、IRQ/service 延迟、四轮 skew、温度/供电/负载、原始 wave/log、每轮期望与观测 count、error/status、重置 epoch、判据和无法确认项。未测项目填 `null` 并说明，不能填 0。
