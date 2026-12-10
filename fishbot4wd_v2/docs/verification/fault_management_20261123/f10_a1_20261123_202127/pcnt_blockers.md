# F10 阻塞项与进入 A2 准入

| 阻塞项 | 当前证据 | 解阻所需证据/条件 |
|---|---|---|
| 限值到达后具体计数复位/事件 latch 语义 | IDF headers 描述 count/status/limit registers；预编译 driver 可反汇编；当前包没有 PCNT C driver source | ESP32-S3 对应 revision 的 TRM/errata，且用当前板与 framework 版本验证正向/反向跨限值波形 |
| 同 unit IRQ pending 多次越限的计数性 | ISR pending 为 unit 位图、event status 为位；没有每事件硬件累计寄存器 | 脉冲发生器实验 + 最大边沿率/最坏服务时延测量；证明测试范围内每事件 exactly-once，否则换方案 |
| 最大脉冲频率/编码定义 | 未在当前归档找到可靠电机编码器电气/每转脉冲规格 | 用户提供编码器型号、每通道边沿定义、减速比/最高轮速；示波器/计数器测最高实际边沿率 |
| task/ISR 最大延迟 | 离线 ELF/Mock 不能反映 FreeRTOS、Wi-Fi、flash/cache 与中断屏蔽 | 独立台架在既定工作负载下测 max latency/WCET；来源、工具、CPU/flash 条件可复现 |
| 四轮最大采样偏差 | 硬件没有 4-unit 同时锁存，读取依次进行 | 评估偏差对应的里程计误差并在负载下测最大读窗；经审查批准阈值 |
| 重置与初始化窗口 | 旧库 `start()` resume 后 clear；重初始化不重置 software accumulator；F02 新候选仍需板级初始化/故障语义验证 | 先建立断电、明确独立电机禁动的台架；测 start/stop/reset/故障恢复期间的脉冲遗漏 |
| 长期累计算术 | 普通 int 会溢出；checked int64 可预防软件 UB，但不能恢复漏事件 | 数学容量证明 + 饱和故障测试 + 明确 uptime/最大 tick rate |
| API 成功与物理真值 | API 只报告驱动操作结果 | pulse generator/reference encoder 对比，涵盖方向、负载、噪声、过滤与长时数据 |
| 电气安全隔离 | 本项目现无已验证独立的电机禁动路径；用户要求整车断电、不拆线 | 未来板端阶段先有独立认证的禁动装置/安全测试台并经用户明确授权；当前不试电机 |

## F10-A2 判定

**不具备进入生产实现型 F10-A2 的条件。** 现有源码能解释旧代码的应用缺陷，但没有证明 PCNT 硬件 limit-reset semantics，也没有最大输入速率和中断服务界限，因此暂不能宣布任何路径不会多次越限漏计。

允许的下一步仍可离线进行：取得匹配硬件 revision 的 TRM/errata、编码器规格、系统 sched/interrupt 预算；据此定义一个可证伪的候选和纯软件 mock 边界测试。设计候选不能解除目前 `trusted=false`、默认时序策略未批准和 F03 锁存。只有这些证据闭环后，才讨论实现和单独的硬件台架准入。
