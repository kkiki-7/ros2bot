# F03-B 重新授权前置条件

## 必须逐项成立

| 条件 | 状态机字段/依据 | 当前结论 |
|---|---|---|
| 当前故障原因已清除且有可审计证据 | `cause_cleared`；历史 reason bit 本身不表示原因已消失 | 无生产诊断提供者，未满足 |
| 没有未处理故障通知 | `no_pending_faults` 与控制线程 pending mask | 控制循环可消费通知；没有授权流程可证明两阶段间无并发新通知 |
| 四轮完整、有效、coherent、trusted | `encoders_valid/coherent/trusted`；F10 采样契约 | 当前 `DiagnosticPcnt` 固定不可信，未满足 |
| timing policy 已批准且样本新鲜 | `timing_approved`、请求 `issued_ms` 与 `RearmPolicy` | 生产 policy 默认 unapproved，未满足 |
| 驱动初始化有效且四轮零写成功 | `driver_initialized/zero_writes_succeeded` | 仅返回值检查，真实硬件行为未测 |
| 四轮控制快照完整，无活动运动任务 | `control_snapshot_complete/no_active_motion_task` | 无授权适配器产生这些证据，未满足 |
| 旧命令失效、epoch 已更新、当前无旧命令 | `no_old_command/command_epoch_invalidated` | 严重故障路径会递增 epoch；授权流程未接入 |
| PID 已复位 | `pid_reset`；故障停止路径复位四轮 PID | 离线逻辑存在，板端行为未验证 |
| 控制测量基线已重建 | `control_baseline_rebuilt`；需新批次作为 baseline，不生成伪零速 | PCNT 不可信，未满足 |
| 请求来源/操作者/意图真实可信 | test-only `Authority` 不可用于生产 | 当前无真实生产授权来源 |
| 请求非零、未过期、唯一并匹配 generation | `request_id`、`issued_ms`、generation、pending transaction | 离线状态机已实现；生产无请求调用者，跨重启防重放未证明 |

全部字段由 `RearmEvidence` 表达不代表它们在现场为真。只有经过审核的生产 adapter 才能为条件提供证据；当前没有这种 adapter。测试夹具全部合成，不能复制到生产。

## 失效策略

- 任一条件缺失、API 错误、请求不新鲜、request ID 不匹配、generation 变化、pending 超时或授权期间出现新故障/停止：拒绝授权，进入锁定状态。
- F10 未提供可信四轮累计前，`encoders_trusted=false` 必须导致整组拒绝；不把 PCNT raw 解释为速度，不用三轮有效样本降级。
- 成功状态转换只清除安全锁存，不生成运动命令。必须以新 epoch、新命令和后续有效采样恢复工作。
- 软件全轮 PWM 写零不是电气断电，也不替代独立急停。
