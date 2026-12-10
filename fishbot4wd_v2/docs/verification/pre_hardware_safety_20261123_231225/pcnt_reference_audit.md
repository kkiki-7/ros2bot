# ESP32-S3 PCNT 参考资料审查

## 当前可确认的工程事实

- `boards/fishbot_motion_control_four_driver_v2.json` 只标出 `mcu: esp32s3`，没有精确芯片 revision/eFuse/模组批次。
- `platformio.ini` 要求 `espressif32@6.8.1`；历史依赖证据对应 Arduino Core 2.0.17、ESP-IDF 4.4.7 和 legacy `driver/pcnt.h`。
- `src/checked_control_io.cpp:4-26` 为四个 unit 配置 A/B channel，`counter_h_lim=100`、`counter_l_lim=-100`，filter=1000，启用 H/L limit event，但调用 `pcnt_intr_disable()`，没有安装 ISR。
- `src/checked_control_io.cpp:29-43` 依次读取 `pcnt_get_counter_value()` 和 `pcnt_get_event_status()`；API 成功只说明调用返回成功，代码仍固定 `coherent=false`、`trusted=false`。
- `src/fishbot.cpp:784` 逐轮调用 `encoders[i].read()`；没有硬件四路同时锁存证据。
- F10-A1 归档保存了当前头文件、PCNT LL 头文件、预编译 `libdriver.a` 符号/反汇编和历史包版本。随工程没有完整匹配的 legacy PCNT C 源码。

## 官方资料状态

本阶段没有取得可核验的精确芯片 revision，因此不能选择某一版 TRM/Errata 作为最终 silicon 证据。项目板定义中的 URL 是 DevKitC-1 用户指南，不是实际定制运控板原理图，也不包含该板 revision 的 PCNT 限值实验结论。

需要用户/后续环境提供并记录：

1. 芯片完整标识和 revision/eFuse 读数；
2. 对应 ESP32-S3 TRM 文档版本、发布日期、PCNT 章节和页码；
3. 对应 Errata 文档版本、发布日期、涉及 PCNT 的条目和页码；
4. 与 ESP-IDF 4.4.7 配套的 `driver/pcnt.h`、实现二进制及构建输入哈希。

在上述资料缺失时，下表只标记证据等级，不延伸为芯片保证：

| 问题 | 当前证据 | 状态 |
|---|---|---|
| 4 unit、16-bit 风格 raw/limit 字段 | 当前头文件和 F10-A1 依赖归档 | `SOURCE/API`，但不能由 C 类型独推导硅行为 |
| H/L event 通过状态位报告 | legacy API/header 与历史反汇编 | `API/BINARY`；未证明事件计数而非合并位 |
| limit 命中后是否自动清零/回绕 | 旧库逻辑假设，当前包缺完整 C 源 | `UNPROVEN` |
| 同一 unit 连续多次越限是否逐次保留 | 没有事件计数寄存器证据 | `UNPROVEN`，必须台架 |
| raw、event、软件累计有共同线性化点 | 当前适配器没有软件累计，旧方案也无证明 | `NOT_ESTABLISHED` |
| 四轮同时快照 | 代码按序读取 | `DISPROVEN_FOR_CURRENT_IMPLEMENTATION` |
| 64-bit 累计消除丢事件 | 算术宽度只能减少溢出风险 | `FALSE` |

## PCNT-BENCH 前置风险

- 必须先知道最大编码器边沿率、采样窗口、最坏 ISR/任务延迟和四轮可接受 skew；目前均为 `null`。
- `pause/read/clear/resume` 可能在暂停窗口丢脉冲，不得直接用于运动累计。
- 清零、重新初始化、事件清除和计数读取的相互顺序必须在匹配芯片上验证。
- 在证据闭环前，生产 F02/F03 必须拒绝不可信计数；不得修改 `trusted`/`coherent` 语义。
