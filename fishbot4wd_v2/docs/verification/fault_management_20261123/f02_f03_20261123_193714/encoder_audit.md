# F10 实际 PCNT 审查

## 使用版本和真实实现

- ESP32-S3，Platform espressif32 6.8.1，Arduino 2.0.17（包 `3.20017.241212+sha.dcc1105b`），Xtensa GCC 8.4.0。
- 实际接口是该包 IDF legacy `driver/pcnt.h`，不是 IDF 新 `pulse_cnt` 累加器 API。
- 继承库 Esp32PcntEncoder `0.1.0+sha.7cce8d0`，MCPWM 库 `0.1.0+sha.145c06d`；未升级或修改下载依赖。
- 原始实现、PCNT/MCPWM/LL 头、sdkconfig 和包列表见 `dependency_evidence/`；最终 `.d` 记录实际构建用头文件路径。

## 九项审查结果

| 项目 | 事实与判定 |
|---|---|
| API/计数模式 | 硬件原始计数+ISR 软件 signed int 累计；getTicks 组合两部分。 |
| 高低限/事件 | ±100，硬件到限自动复位；ISR 基于 H/L 事件累加 ±100。实际 H_LIM 位 1<<5，L_LIM 位 1<<4。事件位不是可计数队列。 |
| 快照一致性 | 先读 raw，再读 ISR 累计，没有统一快照；控制任务与中断能插入，读值撕裂可复现。 |
| 并发修改 | ISR 修改软件累计；缺少可证明的同步及多越限处理。volatile 本身也不能建立该协议。 |
| 错误传播 | 原 getTicks 忽略 pcnt_get_counter_value 返回值，未写输出时仍继续返回组合值；真实函数故障注入已复现。 |
| 整数范围 | ISR signed int 加 ±100 能溢出，UBSan 已捕获；Kinematics 原窄化依赖实现，现改为显式无符号模差与可表示 int64 范围转换。模差算法不证明物理计数正确。 |
| 清零/方向/回绕 | 限值清零、ISR 延迟/积压、多次事件及方向变化不能仅凭两个寄存器读值还原累计；禁止凭经验补偿。 |
| 四轮一致性 | unit0—3 使用相同通道规则；GPIO 保持 (6,7)/(18,17)/(20,19)/(11,10)。顺序采集不是硬件同时采样，时间偏差需策略批准。 |
| 失效路径 | 新诊断后端检查初始化及读取返回值，返回单轮错误、present、limit_event、采集戳，并固定 coherent/trusted=false；整组验证拒绝进入 PID。 |

PCNT filter 值 1000 是 APB 时钟周期单位，不是 1000 微秒；本轮仅沿用原配置，不据此设速度/堵转门槛。

## 可重复的缺陷证据

`tests/pcnt_red_corrected_masks/` 直接提取实际库 getTicks/ISR，用确定的 IDF 读取失败和 ISR 插入执行顺序。三个预期失败：`ignored_read_error`、`torn_count`、`signed_accumulator_overflow`。它证明代码机制缺陷，不证明实车某次故障就是此原因。

初版 `pcnt_red/` 测试 stub 的事件位错用 16/8；已修正为真实 32/16 并重跑，旧日志保留，最终只引用 corrected_masks。

## 当前最小封闭与未完成

新增 DiagnosticPcnt 不安装 ISR、不生成假累计，不用潜在不一致值闭环控制；到限事件和原始值仅为诊断。没有宣称原子读取或原始值差能解决多次回绕。默认时序策略未批准：min/max dt、max skew 不填物理猜测值；明确返回无效并锁定。

微秒差按 uint32 模运算；半范围判据用于识别算术先后歧义，不是物理安全时限。首次有效批次仅 rebase，不发布“实测零速”；完整有效批次才调用真实运动学。锁定期间如存在可信测量仍维护采样基线，防止未来解锁后使用陈旧基线。

后续必须选定有证明依据的累计方案，取得最大脉冲率、最大中断/采样间隔、正反多次越限/清零/方向切换及四轮偏差证据。硬件回绕/ISR 原子性、真实速度准确度、停距与传感器新鲜度全部 `BLOCKED_HARDWARE`。不能通过把 trusted 改 true 或随意扩大 PCNT 限值宣布完成。
