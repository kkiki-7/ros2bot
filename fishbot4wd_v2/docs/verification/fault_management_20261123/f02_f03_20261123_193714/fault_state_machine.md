# 故障状态、分级与授权

## 状态与输出语义

| 状态 | 行为 | 可否自行变 READY |
|---|---|---|
| BOOT_LOCKED | 启动默认禁止；数据正常不足以解锁 | 否 |
| READY | 完整有效测量、有效新命令及输出前检查均通过才可写输出 | 不适用 |
| TRANSIENT_STOP | 清旧命令、PID 复位、全轮软件写零 | 后续健康周期可恢复状态，但还需新的有效命令 |
| FAULT_LATCHED | 严重故障锁存，普通命令/配置/重连无效 | 否 |
| REARM_PENDING | 内部授权第一阶段，仍禁输出 | 否；必须第二阶段重新校验 |
| REARM_REJECTED | 授权失败/授权期间停止，继续锁定 | 否 |

生产没有 `begin_rearm/commit_rearm` 调用者。诊断样本始终不可信，采样策略未批准；因此当前生产不存在正常进入 READY 的路径。测试中 READY 来源是明确的合成授权，不能描述为真实人工认证通过。

## 原因分级（以 control_faults.h 为准）

| 级别 | 原因 | 处理 |
|---|---|---|
| 短暂 | DEADLINE、COMMAND_STALE、COMMAND_BUSY、INVALID_COMMAND、DT_ZERO、DT_SHORT、DT_LONG | 软件归零、复位 PID、废弃旧命令；不能清除既有严重锁存 |
| 严重 | INIT、ENCODER_READ、MISSING_WHEEL、COUNTER_UNTRUSTED、COUNTER_LIMIT、SAMPLE_SKEW、TIMING_UNAPPROVED、TIME_ORDER | 锁存并废弃命令；全轮写零 |
| 严重 | NONFINITE_TARGET、NONFINITE_WHEEL、NONFINITE_ODOM、NONFINITE_OUTPUT、DRIVER_WRITE、REARM_DENIED | 同上；写零失败也保留故障，不能声称已经物理停车 |

任何停止在 REARM_PENDING 期间均撤销本次授权，包含原本短暂的原因。代际递增使旧授权失效；代际饱和后禁止重新授权。状态历史原因不因授权而清空；它是历史，不是“当前原因已消失”的证明。

## 写入所有权、旧命令与四轮

初始化/控制线程为状态唯一写入者。通信只用固定 32 位原子 pending mask 通知，控制侧 exchange 处理；不是多线程共用可变状态。故障状态快照使用单次 try-lock；锁忙跳过读取/发布，不等待。读端需检查快照年龄，不能把旧快照当最新健康证明。

严重故障令 motion_allowed=false 并使 F01 epoch 失效。所有停止路径复位四个 PID、目标归零、尝试四轮写零。输出前整组数据/目标/PID 有限值及 epoch/pending 再检查。PWM 顺序写不具硬件原子性；失败后不继续写后续非零轮，尝试包括失败轮在内的四轮零值。

## 内部人工授权契约（尚未接入生产）

必须同时具备独立可靠来源断言、当前 generation、可靠诊断原因消失、编码器完整/有效/新鲜、已批准时序、驱动初始化、全部零写成功、无旧命令、PID 已复位。begin 与 commit 之间的新故障/停止可撤销授权；重复/过期授权被拒绝。

`Authority::VERIFIED_LOCAL` 不是密码、签名或现场按钮验证。未来适配器必须单独审查来源、身份、权限和重放，不能把无认证 UDP 字符串、普通配置/速度命令当作该断言。当前未增加 ROS/串口 rearm 接口。重启返回 BOOT_LOCKED，不代表人工授权；RAM 故障历史不跨掉电保存，不在控制周期写 NVS。

## 诊断时间与计数

记录原因掩码、每原因轮掩码、首次及最近 uptime_ms、每原因首次时间和饱和累计观察数。时间不是 UTC，32 位会回绕；首次存在性另有标志。累计是“控制处理的观察数”，持续故障会重复累计，原子通知可合并；不是精准物理事故次数。故障代际饱和保持禁动。F01 32 位命令 epoch 的长时回绕边界未被本轮改为完整网络重放保护。
