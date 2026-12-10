# 四轮编码器采样契约（设计，不是生产实现）

## 数据结构语义

每批应具有唯一 `boot/session_epoch`、`batch_sequence`、`batch_started_us` 与 `batch_finished_us`。每个 wheel 项包含：

| 字段 | 含义 |
|---|---|
| `wheel_id / pcnt_unit / channel_map` | 固定轮序和实际硬件映射；配置 hash 属于启动快照 |
| `raw_count:int16` | 一次明确读取到的 PCNT 原始寄存器值；错误时无效，不能伪造 0 |
| `extended_count:int64` | 只在连续、明确的同一 reset epoch 内扩展的有符号累计计数；checked add/sub；未证明时无效 |
| `read_started_us / read_completed_us / sample_time_us` | 单调 micros 时间；`sample_time` 必须对应后端定义的线性化点，无法定义则 `coherent=false` |
| `batch_sequence / reset_epoch` | 把四轮样本关联到一次采集及同一硬件累计代际 |
| `read_status` | 每个 PCNT API 的 `esp_err_t`；一个失败即 invalid |
| `overflow_status` | H/L event bits、软件累计代际/事件序号、pending/overrun/ambiguity；只有硬件/API语义能支持时才报告“无事件” |
| `freshness` | `now_us - sample_time_us` 对已验证 `max_age_us` policy 的结果；没有批准 max age 时为 unknown/invalid |
| `error_mask` | 全局 reason mask + 单轮 bit；保留具体 API/status/source，不把错误折成速度 0 |
| `coherent / trusted` | 算法不变量证据状态，默认 false；不能由 API `ESP_OK` 单独置 true |
| `group_valid` | 四轮 all-or-nothing 的最终判定；任何一路无效则整批 false |

64-bit batch/total counter 在 ESP32 上不假定原子。控制单写者持有权；跨线程仍通过 F01 固定大小、单次 try-lock 快照交接。不能在 ISR 中假定 64-bit 普通变量天然原子。

## 单轮有效条件

1. unit/channel 与经过核对的硬件映射相符，初始化/配置/reset epoch 确认。
2. 每个用于该轮的 PCNT API 均 `ESP_OK`；失败时输出数据无效，即使调用方有旧变量也不得复用。
3. raw 与 software extension 在可证明的同一个样本时刻一致；没有未处理 event、重复合并可能、reset race 或序列代际变化。
4. 累计 delta 满足后端的已证明唯一性约束，64-bit add/sub 不溢出。
5. sample 时间有效且新鲜；所有使用到的边界阈值有实测/规格来源并已审批。无策略值 => invalid。

## 四轮整组有效条件

- 四轮 ID 一次且仅一次，无缺样；四轮均满足单轮条件。
- `boot/session_epoch`、`reset_epoch`、配置映射一致；`batch_sequence` 同批。
- 四次读取有完整 start/end timestamp；用 wrap-safe monotonic 差计算 `max(sample_time)-min(sample_time)` 和整个批次跨度。只有跨度/偏差不超过经运动学误差分析批准的 `max_skew_us` 才组有效；没有已批准值即 invalid。
- 所有轮新鲜度均满足经审查的 `max_age_us`；无来源值即 invalid。
- 任何错误、limit ambiguity、event overrun、sequence change、计数饱和、方向/配置不确定，整组失效，不让三轮或部分时间数据进入 Kinematics/PID。
- 时间计算使用 `uint32_t` micros 模数；只有差值符合无歧义的模时间顺序契约才比较。半范围约束是计时算术条件，不是新设物理 dt 限值。

## 重置、失败与重建

软件可见的 pause/clear/reconfigure/reinitialize 或错误恢复必须递增 reset epoch，并使当前 group invalid。若任何一个 unit 被单独重置，整个四轮里程计基线失效；重新建立一批四轮 raw baseline，期间不生成速度值，随后必须有下一批有效样本才能计算 delta。不得把 baseline sample 解释成 measured zero speed。

若硬件发生未通知的 reset/clear，单看 raw 变化无法与真实快速反转或多次回绕可靠区分。没有外部 index/reset 原因信号及物理变化界限时，无法宣称 reset 被检测。API 返回失败、事件不明确、counter arithmetic 将溢出、某轮过期或批次偏差超限，都置 `group_valid=false`，报告 reason/wheel mask，接入当前 F02/F03 serious fault/lock；普通命令不解除锁存。

## `coherent` 与 `trusted` 的严格区别

- `coherent=true`：该次单轮 `raw + extension/event epoch + status` 具有经论证的线性化快照；整个四轮 group 的同批时间偏差也在已批准范围内。没有原子/重试/事件协议证明时保持 false。
- `trusted=true`：后端在给定但**已测且已审批**的脉冲频率、最大中断/采样间隔、reset 及时间偏差边界内能唯一还原每个编码器边沿，所有错误能传播，累计不会静默溢出，实测与参考计数符合验收误差。
- `group_valid=true`：四轮都 trusted/coherent，新鲜、同 epoch、同批且无 error/overflow ambiguity。

这些是待建立的证明义务。本轮和 F02-A 当前生产后端都不得置 trusted/coherent。
