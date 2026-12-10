# F03-B 威胁与竞争分析

| 风险/问题 | 当前代码边界 | 本轮处理或证据 | 残余限制 |
|---|---|---|---|
| 普通运动/配置命令解除严重故障 | Twist 只更新 motion mailbox；配置服务不触碰 FaultManager 锁存；健康周期不解锁 fault/boot | 继承 F02/F03-A 回归用例；生产无 rearm 调用点 | 本轮 C++ 测试未执行，既有证据不能替代变更后回归 |
| 旧命令在授权后恢复 | 严重故障递增 `motion_command_epoch`，输出前比对 command epoch | 保留旧 epoch 失效边界，前置证据增加 `command_epoch_invalidated` | 32-bit epoch 回绕与敌对网络重放不是密码学证明 |
| 重复 begin/commit 或旧请求重放 | 单 pending phase、request ID 与 generation 配对；成功/拒绝推进 generation | 增加 request-ID 匹配与失败重试新 generation 的离线用例 | request ID 由 adapter 提供；没有身份认证、随机挑战或 boot/session nonce |
| 请求过期/未来时间 | 单调 `issued_ms` wrap-safe age；默认 policy 未批准；有效跨度必须小于半个 32-bit 时间域 | 增加过期、未来 timestamp、回绕、pending 超时用例；控制循环调用过期检查 | 生产没有 policy 或 adapter；测试 `10 ms` 仅为合成边界，不是产品阈值 |
| 并发严重故障在两阶段间发生 | 控制线程拥有 FaultManager；pending 期间任何故障/停止递增 generation 并取消事务；输出还检查 pending faults | 继承新故障与停止竞争用例；新增控制循环超时失效用例 | 原生线程并发不证明 ESP32/FreeRTOS 中断和调度上界 |
| stop 被授权覆盖 | 停止路径令命令 epoch 失效、复位 PID、尝试全轮零写；pending 期间停止置锁 | 原有 transient-stop cancel 用例继续存在 | 无硬件独立急停；零 PWM 不是电气隔离 |
| 故障快照读写竞争 | 只读发布快照用 try-lock；繁忙时不等待，读取端报告 unavailable/age | 继承状态锁不等待测试 | 快照是最近发布副本，不证明设备物理状态，也可能因锁忙未更新 |
| 重启后误入 READY | FaultManager 默认 `BOOT_LOCKED`；RAM 故障历史不持久，但 boot 未授权不放行 | 原有 reboot-to-boot-lock 用例 | 无跨重启持久审计；未来网络请求需绑定新 boot/session，否则可能受重放 |
| 授权失败后仍接受运动命令 | 拒绝路径为严重 `REARM_DENIED` 并进入 `REARM_REJECTED` | 普通命令锁定测试；新增全新 generation/request 重试测试 | 合法重试仍只在测试 seam 有效；生产 credential 不存在 |
| 来源未知或身份失败仍授权 | 生产 `Authority` 只有 `ABSENT`；`VERIFIED_LOCAL` 由两个测试宏保护 | 新增无测试宏的 production-lock 编译/执行支架 | 若构建脚本错误地同时启用两个测试宏，必须由构建配置检查阻止；当前 PIO 配置无该宏但全构建未执行 |
| F10 未可信却重新授权 | 恢复条件同时要求四轮 valid/coherent/trusted 和 timing approved | 增加每个编码器信任字段 false 的拒绝测试 | 所有正向测试输入是合成值；当前生产后端不能满足条件 |
| 中断/重复故障通知 | 原子 bitmask 合并同一 pending reason；exchange 后新通知在下一周期处理 | 明确增加重复通知合并测试 | 不适用于精确事故计数；任务长期不调度时通知等待，F01 独立停车未闭环 |

## 安全判定

当前没有可攻击/认证的生产 rearm 接口，所以不声称实现了网络认证或抗恶意重放。离线改动仅强化状态机事务和生产编译边界，并让所有未经可信来源验证的请求维持锁定。需要硬件授权输入、可信身份与生产会话设计后，才可讨论任何真实人工授权行为。
