# F03-B 故障与重新授权状态机

## 当前状态

六个状态仍为 `BOOT_LOCKED`、`READY`、`TRANSIENT_STOP`、`FAULT_LATCHED`、`REARM_PENDING`、`REARM_REJECTED`。生产没有授权调用者；`VERIFIED_LOCAL` 现仅在同时定义 `FISHBOT_NATIVE_TEST` 与 `FISHBOT_TEST_REARM_SEAM` 的原生测试构建中可见。正常生产构建只包含 `Authority::ABSENT`，任何 rearm 尝试都会进入拒绝并锁定。

```text
BOOT_LOCKED --正常输入/重连/健康数据--> BOOT_LOCKED
BOOT_LOCKED or FAULT_LATCHED --严重故障--> FAULT_LATCHED
FAULT_LATCHED --有效测试授权请求--> REARM_PENDING
REARM_PENDING --前置条件持续满足且事务未过期--> READY
REARM_PENDING --停止/故障/超时/证据不一致--> REARM_REJECTED
任意状态 --重启--> BOOT_LOCKED
TRANSIENT_STOP --健康周期--> READY（仍需新鲜命令）
```

生产路径因 F10 不可信 PCNT 与未批准 timing policy 持续报错并锁定；`healthy_cycle()` 不会清除 boot lock 或严重故障。重新授权不会自身发出运动命令；恢复后仍要求新的命令 epoch 和新的有效命令。

## 本轮离线状态机调整

- 授权测试断言 `VERIFIED_LOCAL` 从默认生产枚举中移除；若只定义测试授权宏而没有 `FISHBOT_NATIVE_TEST`，头文件编译直接报错。
- 两阶段请求增加非零 `request_id`、设备单调时钟 `issued_ms`、当前故障 `generation` 和经批准的 `RearmPolicy.max_request_age_ms`。默认 policy 未批准且年龄为零，不能授权。
- `begin_rearm` 保存 generation、request ID 和开始时刻；`commit_rearm` 必须匹配同一事务、同一代际并仍在 freshness 与 pending age 窗口内。
- `process_control_safety_events()` 在控制线程检查 pending 事务是否过期。过期会记录 `REARM_DENIED`、废弃命令 epoch、保持锁定。控制周期单写者约束不变。
- begin/commit 必须重新满足完整证据：严重原因已清除、无 pending fault、四轮数据 valid/coherent/trusted、批准 timing、驱动初始化及全轮零写成功、无旧命令、epoch 已失效、PID 已复位、快照完整、无活动运动任务且控制基线已重建。
- 生产构建即使 policy 和所有布尔字段被误置为 true，也因缺少 test-only authority 仍不能重新授权。

## 并发与命令隔离

`FaultManager` 的可变状态仍由控制线程拥有。通信线程只能用 `pending_control_faults.fetch_or` 通知；控制线程在 `process_control_safety_events()` 取走通知并更新状态。两阶段期间出现严重或短暂停止都会撤销 generation 并使 pending 无效。输出路径对 pending bit、当前 phase、命令 epoch 再检查；普通 Twist 在锁定期间不写入有效命令。

故障通知为原因位掩码而不是事件队列。重复同原因通知可以合并，状态计数代表处理观察而非精确物理事故数。此既有语义本轮没有改为事件计数。

## 缺陷逐项审查（源码静态证据）

| 检查项 | 源码边界/调用链 | 离线用例 | 静态结论与证据限制 |
|---|---|---|---|
| 普通命令意外解除严重故障 | `callback_twist_subscription_` 只写命令邮箱；故障锁定由 `FaultManager::locked()`、`accepts_command()` 控制（`src/fishbot.cpp:1083-1112`、`include/control_faults.h:145-150`） | `normal_command_cannot_unlock`、`reconnect_config_cannot_unlock`、`healthy_data_not_authorization` | 未发现普通命令、配置或健康周期清锁路径；本轮未编译/运行用例 |
| 旧 epoch 命令在授权后重放 | 严重故障使 `motion_allowed=false` 并递增 epoch；输出前比较命令 epoch（`src/fishbot.cpp:72-77,140-145,762-768`） | `old_new_commands`、`epoch_pid_reset`、`mock_authorization_new_command` | 软件边界拒绝旧 epoch；32 位回绕及网络身份/抗重放不构成密码学保证 |
| 重复授权请求 | 单一 `REARM_PENDING`、非零 request ID、generation 和 commit 匹配（`include/control_faults.h:173-195`） | `rearm_duplicate_stale`、`rearm_request_id_required`、`rearm_request_id_mismatch` | 状态机防止重复/错配事务；请求 ID 的生产生成和跨重启唯一性未实现 |
| 授权期间并发严重故障 | 通知线程仅置 `pending_control_faults`；控制线程 exchange、report 并推进 generation；pending 期间 report 撤销事务（`src/fishbot.cpp:151-169`、`include/control_faults.h:151-168`） | `rearm_new_fault_between_phases`、`rearm_pending_fault`、`concurrent_notifications_20000` | 顺序注入可拒绝；没有真实 adapter，原生并发通知压力不证明 ESP32 调度/中断竞态 |
| 停止请求被授权覆盖 | pending 阶段任何 `report()` 都清 pending 并锁存；停止路径废弃命令、复位 PID、尝试四轮零写（`include/control_faults.h:151-168`、`src/fishbot.cpp:643-654`） | `stop_cancels_pending_grant`、`rearm_pending_fault` | 软件状态路径拒绝覆盖；零 PWM 不等于电气断电，硬件急停未在本阶段验证 |
| 故障快照与状态竞争 | 控制线程 try-lock 发布只读快照；查询 try-lock 失败时报告 unavailable（`src/fishbot.cpp:130-137,172-190`） | `status_read_only`、`state_lock_never_waits` | 有限等待边界由源码设计；本轮测试未运行，快照可能陈旧或 unavailable |
| 重启后误恢复 READY | `FaultStatus` 默认 `BOOT_LOCKED`，`FaultManager` 默认锁存状态（`include/control_faults.h:25-35,106-110`） | `boot_restart_not_authorization` | 源码初始化回到锁定；未证明掉电/看门狗/真实启动时序 |
| 授权失败后仍接受运动命令 | 拒绝记录 `REARM_DENIED` 并锁存；`accepts_command()` 在 locked 状态为 false（`include/control_faults.h:119-123,145-150`） | `rearm_missing_authority`、`rearm_each_precondition`、`rearm_fresh_retry` | 失败路径保留锁定；新 generation 仅在测试授权 seam 下验证 |
| 来源不明/身份失败仍授权 | 生产 enum 只有 `ABSENT`；正向 authority 和验证分支受测试宏保护（`include/control_faults.h:86-92,132-144`） | 无测试宏 `test_rearm_production_lock.cpp` | 静态条件为拒绝；生产锁编译与运行支架尚未执行 |
| 请求中断或超时遗留半完成状态 | `expire_pending_rearm()` 拒绝过期事务；控制线程处理超时后失效 epoch（`include/control_faults.h:197-205`、`src/fishbot.cpp:159-169`） | `rearm_expiry_during_pending`、`rearm_timeout_invalidates_epoch` | 软件超时路径已编写；未运行测试，实际循环调度上限未知；控制任务挂起时没有独立超时执行者 |

上述用例名称来自测试源静态检查，不代表本轮测试已通过。授权状态仅由控制线程写入是并发分析前提；任何未来调用者必须遵守该单写者边界，并以新鲜故障通知和可信 PCNT 条件重新构造证据。

## 证据边界

原生测试中的 `VERIFIED_LOCAL`、四轮可信样本、已批准 policy 和全部恢复证据均是合成测试夹具。它们验证状态机分支，不认证本地按键、网络用户、操作者身份、ESP32 中断时序或编码器真实计数。当前没有生产状态能满足可信 PCNT 前置项，生产锁定不变。
