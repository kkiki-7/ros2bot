# PCNT 机制与关键问题

## 当前两个“使用状态”要分开

F01 历史基线通过 Esp32PcntEncoder `getTicks()` 使用“16-bit PCNT 硬件当前值 + ISR 软件 `accumu_count`”。F02/F03-A 候选固件已用 `DiagnosticPcnt` 替代该生产入口；其仍调用 ESP-IDF legacy PCNT API读取原始寄存器/事件，但不安装 overflow ISR，返回样本固定为 `coherent=false/trusted=false`，因此不会将 PCNT 原始值作为轮速控制输入。`libdriver.a` 被链接，不等于旧 Esp32PcntEncoder 累计路径仍在运行。

## 逐项结论

| 问题 | 结论与证据级别 |
|---|---|
| 1. 计数范围/限值 | `pcnt_caps.h` 定义 4 个 unit；公共配置 `counter_h_lim/l_lim` 为 `int16_t`；硬件 count register field 为 16-bit RO。**SOURCE**。有效物理范围及限值命中时的确切边沿转移语义需要芯片 TRM核对，不能从 C 类型完全推断。**UNPROVEN**。 |
| 2. 限值后是否自动清零 | 旧库在 H/L 事件各加上 `+100/-100`，其逻辑预期硬件在限制点回绕/重置；但本版本随包源码中缺少 `pcnt.c`，PCNT LL 只写/读寄存器，没有叙述限值后的完整硬件行为。需要 ESP32-S3 TRM及板端脉冲验证。**UNPROVEN**。 |
| 3. 溢出事件机制 | 头文件定义 H/L event enum 为位 5/4；结构体 status 是每 unit event latch；legacy ISR service 从 unit interrupt status 位图取待处理中断、清对应 interrupt 位后调用 unit handler。**API/SOURCE/BINARY**。此位图不是事件次数计数器。 |
| 4. 多次越限会否丢失 | 同一 unit pending interrupt 只是一位；同一位未被服务前多次事件无法从位图还原次数。用户 ISR 另只读事件状态位并 `if/else if` 加一次。没有最大边沿率与最坏 IRQ 延迟，无法证明每次越限恰好服务一次。具体硬件再次触发/清状态竞争还须 TRM/板端试验。**BINARY/SOURCE；BOARD/UNPROVEN**。 |
| 5. ISR 延迟期间硬件如何变化 | 头文件声明 count register 当前值、pause/clear 控制位和事件 latch；没有源码线程模型会冻结脉冲输入。旧库依赖限值行为继续计数/复位，但 exact 顺序和再次命中行为没有随包 C driver 源码。中断延迟期间的精确 count/事件演化不能仅凭当前 C 源码证明。**SOURCE/UNPROVEN**。 |
| 6. raw 与 ISR 累计一致快照 | `getTicks()` 先 `pcnt_get_counter_value`，再加普通 `int accumu_count`；应用读取与 ISR 之间无共享临界区、序列号或 pending-event 校验。两个单独读操作无共同线性化点。**SOURCE**。 |
| 7. 读取失败是否返回旧值 | 当前二进制 `pcnt_get_counter_value` 在未初始化/参数错误时返回错误且不写输出参数；一般调用者若复用未初始化输出会保留旧值。旧库局部 `int16_t val=0`，故本具体路径失败后不是复用旧 raw，而是将零与现存 `accumu_count` 合成，并忽略错误，仍返回貌似有效 tick。F02 Diagnostic 初始化 raw 并检查返回码/标 invalid。**BINARY/SOURCE**。 |
| 8. 清零/重初始化竞争 | 旧库 `start()` 顺序是 resume 后 clear；可能在 resume 与 clear 之间累计并被清掉。`stop()` pause 后 clear；`reset()` 只将 `_ticks=0`，没有清硬件或 `accumu_count`。`init()` 没有重置 `accumu_count`；多次 init 与 ISR 状态的关系未定义。**SOURCE**。硬件边沿与 reset 写入的精确竞争还需 TRM/板测。 |
| 9. signed int 风险 | ESP32-S3 Xtensa GCC 上 `int` 为 32-bit；ISR 每越限加 ±100，长时间 signed overflow 属未定义行为，已由 F02 原生 sanitizer red 测试复现。`int64_t` 加 checked/saturating overflow 可扩大范围，但 64-bit 共享读取需同步，且上限仍须处理；类型更宽不修复漏事件。**SOURCE/编译目标及已有测试**。 |
| 10. 四路完整快照 | SoC 有 4 units，每 unit 2 channels；当前每轮依次读四个 unit，而非同时锁存。只能附每轮采样时刻/开始结束时间并以已批准最大偏差判断组样本，不能宣称同一硬件瞬间。**SOURCE**。 |
| 11. 长时间累计 | 任何有限宽度的软件累计最终有界。采用显式 `int64_t` /结构化 epoch、checked add/sub并在饱和前置严重故障；64-bit 状态由单写者维护，并用受控快照协议跨线程交接。若可能在一生运行内达到边界，则必须分段持久化/更换架构；不可 wrap 静默继续。最大累计范围依脉冲规格待核。 |
| 12. API 成功是否证明真实计数有效 | `ESP_OK` 仅表示驱动调用完成；不能证明编码器线接对、无丢边沿、未超过过滤/输入能力、计数未在 ISR 前多次回绕、机械轮确实转动。**API不等于物理真实性**；必须板端测量。 |

### 精确返回行为补充

旧 `getTicks()` 第 119-122 行的 `val` 在调用前置零；驱动读取失败时输出参数保持 0，累加变量仍读取。故障路径不是“返回最后一次硬件 raw”，但仍会产生没有错误标志的累计结果，调用方无法区分它与正常读数。旧 ISR 第 21 行也忽略 `pcnt_get_event_status()` 错误，可能在 `status=0` 时静默少累计。`pcnt_overflow_handler()` 对共享普通 `int` 做未同步 `+=`。

## 判定矩阵

- 当前源码能完整解释**应用软件缺陷**：错误未传播、raw/ISR 两次读取撕裂、signed 累计溢出、reset/start 顺序和单 event 状态解释不具备事件计数语义。
- 当前证据不能完整解释**芯片限值硬件行为**、硬件自动复位边沿时刻、极端 IRQ 延迟内重复事件行为、真机每轮最大脉冲率/中断延迟和 4 路真实采样偏差。
- 所以已知软件 defect 足以拒用旧值；但不能据此宣称任何候选算法在实际轮速范围内可靠。
