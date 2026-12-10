# F10-B 编码器累计技术决策

## 决策

**方案三：以当前锁定的 ESP32-S3 / ESP-IDF 4.4.7 legacy PCNT 证据，无法证明累计可信。** `F10-A2` 生产实现不准入。当前候选必须保持 `coherent=false`、`trusted=false`；不得以主机测试、API 返回成功或原始寄存器读取把它们改为 true。

## 当前机制与已知事实

- F10-A1 证据定位到 ESP32-S3、PlatformIO Espressif32 6.8.1、Arduino Core 2.0.17、ESP-IDF 4.4.7 和 legacy `driver/pcnt.h`。实际本轮没有相应平台包，未重新构建。
- 当前候选 `src/checked_control_io.cpp` 为 4 个 `DiagnosticPcnt` 配置 PCNT unit；每个 unit 配置 A/B channel，limit 为 `+100/-100`，filter 为 1000。没有安装 overflow ISR。
- `DiagnosticPcnt::read()` 顺序读取 raw count/event status；成功读值仍不构成累计快照，代码固定将 `coherent`、`trusted` 置为 false。
- `src/fishbot.cpp` 逐轮读取四个适配器；这不是硬件同时锁存。`include/control_faults.h` 在编码器不 coherent/trusted 时加入 `COUNTER_UNTRUSTED`，授权证据也要求完整、可信编码器和批准的时序策略。
- F10-A1 报告指出：旧库的 raw count + ISR signed `int` accumulator 无共同线性化点；事件 pending/status 是位标志而不是事件计数队列；随包缺 legacy PCNT C 源码，既有结论部分来自 header/API 与二进制反汇编。

## 关键问题判定

| 问题 | 结论 |
|---|---|
| 当前限值 hit 后芯片是否按预期自动复位 | 未由当前包源码充分证明；须核对匹配芯片 revision 的 TRM/errata，并做台架波形验证 |
| 同一 unit ISR 服务前多次越限是否 exactly-once | 不能证明；pending 位不能表达事件重数 |
| raw 与软件累计之间是否有一致性快照 | 当前旧方案没有；当前诊断代码也不构造累计 |
| 读取寄存器成功是否证明脉冲未丢 | 否，只表示 API 操作成功 |
| 四路计数是否同时采样 | 否；按序读取且四路最大偏差无测量数据 |
| 64-bit 软件累计能否单独解决可信问题 | 否；可以缓解算术溢出，不能恢复已丢/合并的硬件事件 |
| 当前是否能进入 F10-A2 生产实现 | 否 |

## 候选方案

- 限值中断 + ISR 软件扩展：暂不推荐。事件合并、ISR 最坏延迟以及 raw/event/accumulator 的一致性协议没有证据。
- 周期性 raw 快照 + 模差 + checked `int64_t` 单写者累计：仅作为未来可证伪的研究候选。前提是证明每个采样窗口内计数变化小于无歧义界限，且限值复位语义已确认。
- pause/read/clear/resume：不适合运动闭环累计；暂停区间可能漏输入脉冲，四 unit 顺序暂停也不等于同步快照。
- 新硬件累计机制：当前依赖未证明存在可用的扩展/锁存 API；外部计数器是硬件变更，不属于本轮。

## 解阻证据

1. 精确芯片型号/revision 对应的 TRM 和 errata，确认 high/low limit、计数复位、event latch/清除的真实语义。
2. 编码器型号、每轮每转脉冲定义、方向接线和最大边沿率；用有可追溯基准的脉冲源/参考计数器测量。
3. 在明确安全隔离的台架和目标负载下测量最坏 PCNT 服务延迟、采样周期、读取 WCET、四轮最大时间偏差。
4. 覆盖正反方向、重复越限、长窗口、初始化/暂停/清零、噪声和故障路径的 exactly-once 对照实验。
5. 审核容量/溢出策略、采样 freshness、四轮批次完整性和可接受的 odometry 误差界。

当前用户设备没有经过验证的独立电机禁动路径，不能进行上述板端实验。F02/F03 安全锁和 F10 `trusted=false` 继续保留。
