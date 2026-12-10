# 障碍受阻自动恢复（2026-11-20）

恢复代码先在整车断电期间完成修改。之后用户确认测试区域安全并现场看护；2026-11-20 完成一轮 60 秒、0.15 m/s 上限的低速自主建图冒烟验证。原 B 轮加速测试仍未执行。

## 已实现的行为

1. 雷达门控持续报告 `obstacle_in_front_envelope` 或 `obstacle_in_turn_envelope` 约 3 秒，或者当前导航目标失败/拒绝/超时，触发自动恢复。
2. 请求 `/autonomy/hold_motion`（SetBool，true），门控立即保持零速、丢弃运动指令；暂停期间仍计算原来的运行总时限。
3. 保持成功后才取消旧导航目标。必须等到旧 action 的终态结果，才允许选择下一目标；仅收到取消请求的响应不算结束。取消等待超过 5 秒则关闭运动。
4. 把失败目标附近加入既有目标黑名单。在可达前沿中，优先选择相对旧目标方向差至少 45° 的目标；若没有此方向的候选，只能选择现有算法确认可达的其他目标。无候选就停止，不强行转向。
5. 解除保持必须通过当前传感器/TF/总时限检查：保持至少 0.5 秒，并收到保持之后连续约 0.3 秒的静止里程计（线速度 < 0.01 m/s、角速度 < 0.03 rad/s）。探索器至少等待 0.6 秒再申请解除；不满足时停止并记录拒绝，不强行继续。解除后要求新产生的速度指令，随后由 Nav2 规划和执行转向、前进；速度仍经过同一个门控。恢复没有单独的 `/cmd_vel` 发布者。
6. 一轮运行最多自动恢复 3 次（成功到达目标也不清零）。达到上限、无可达前沿、保持服务失败/超时、取消未完成、状态过期或用户停车时结束运行。不会自动延长本轮时间、自动解除用户停车。

默认参数在 `extra_packages/fishbot_autonomy/fishbot_autonomy/frontier_explorer.py`：

| 参数 | 默认 | 范围 |
| --- | --- | --- |
| `obstacle_retry_seconds` | 3.0 秒 | 1–10 秒，启动时只读 |
| `max_recovery_attempts` | 3 次/轮 | 0–5，启动时只读；0 表示不自动重试 |

`/autonomy/exploration_status` 新增 `recovery_stage`、`recovery_attempts`、`recovery_reason`。状态序列通常为 `recovery_holding → recovery_cancelling → goal_finished → recovery_reselected → navigating`。目标已自行结束时可以跳过 cancelling。`/autonomy/gate_status` 新增 `paused` 和 `fault_reason`；保持期间 `stop_reason=recovery_hold`，这是有意暂停，不能直接当作传感器故障。

## 运动无进展保护

门控新增编码器里程计观察：有足够的前进/转向输出，但约 4 秒内位置变化小于 1.5 cm，或朝向变化小于 0.035 rad，会锁定 `motion_stall_suspected`，立即输出零并关闭运动。恢复保持不能解除该故障；只有另一次显式启动且健康检查通过才清除。它不是紧急碰撞开关，检测可能延迟，也不能识别所有物理接触。

轮胎打滑时，编码器可能仍报告车身运动，因此此保护可能漏检此次发生的低矮横杆碰撞。短暂数据缺失会重置观察窗口，仍由原有新鲜度保护停车；不得把此状态解释为已可靠检测接触。

## 自动倒退尚未开放

本车没有已验证的接触开关/电流堵转输入，也没有覆盖后方近地障碍的传感器。雷达扫描平面约离地 14.5 cm，无法保证前后低横杆可见。

因此本次保留 RPP `allow_reversing: false`、门控非负线速度限制、`reverse_disabled` 和原转向包络。**本次解决的是“已观测障碍受阻后自动换目标”，不是“真实接触后自动倒退脱困”。** 不会通过盲退、强行原地转动或放宽障碍阈值处理未知接触。

要完成后者，仍需接入并验证接触/堵转的可靠信号，以及后方、转向扫掠区的近地障碍覆盖，再实现相应的低速、限距、限次恢复。当前没有安装这些硬件，不预设任何安全输入为真。小车继续断电；后续先做静止检查及有人看护的短程验收，不能用真实撞击验证自动恢复。

## 修改范围与验证

- 修改 `frontier_explorer.py`、`velocity_gate.py`；新增纯逻辑 `recovery.py` 及测试。
- `launch/exploration.launch.py`、`navigation.yaml`、SLAM 配置、几何包络 `safety.py` 和底盘固件未修改；Agent 未启动、停止或重启。
- 原测试工具 `tools/verify_velocity_gate.py` 的模拟 odom 改为跟随输出积分，避免用固定编码器位置冒充正常运动。
- 新增 `tools/verify_exploration_recovery.py`：仅在 `ROS_DOMAIN_ID=91` 且 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 时运行；使用模拟 Nav2 action、扫描、里程计与 TF，绝不在机器人域运行。
- Python/ROS 节点测试最终 46 项通过，另有 9 个子测试通过。完整传输测试 8 项通过，覆盖保持、取消终态等待、换目标后转向、慢前沿搜索期间状态回调、总时限与卡住锁定；门控回归 14 项通过。最终部署、回归证据见同目录 `verification/blocked_recovery_20261120/`。
- 现场第一次启动在 3.86 秒因 `gate_status_stale` 安全停止，记录在 `resume_preflight/low_speed_first_attempt.json`；非零 `/cmd_vel` 数为 0，停止与关闭服务均成功。根因是单线程探索器同步计算前沿耗时约 2.017 秒，导致状态回调饥饿。前沿搜索已移到单线程后台工作池，探索 ROS 回调保持响应；加入故意延迟 3 秒的隔离传输回归。
- 修复后完整 60 秒低速冒烟验证通过：`resume_preflight/recovery_smoke_20261120_retry.json`。收到 `/scan` 720 帧、`/odom` 1271 帧；三个 Nav2 lifecycle 节点 active；最大线速度 0.15 m/s、角速度 0.25 rad/s；运行段最大里程计位移约 0.604 m；已知地图格从 23,239 增至 24,078（增加 839 格，约 2.10 m²）；无 gate fault。用户现场确认“移动正常，无接触或异常”。停止探索和关闭门控服务均成功，最后速度命令为零。
- 本轮自动恢复计数为 0，因为路线未受阻；本次只验证正常低速运行和安全停止，没有实车触发自动换方向恢复。结束后 `/autonomy/enable_motion` 为 false，Nav2 保持运行但无目标；再次运动需显式启动探索。
- Ubuntu 构建限定源码目录：`cd /home/kiki/fishbot_ws && colcon build --base-paths /home/kiki/fishbot_ws/src --packages-select fishbot_autonomy`。不限定时会扫描工作空间已有的 `backups/speed_chain_20261119_221409`，报同名包重复；该备份未删除。

### 配置来源核对

实际运行以 `/home/kiki/fishbot_ws/src` 与其 `install` 为准：launch、navigation.yaml、slam.yaml 的 SHA 与 Windows 当前版本一致，RPP 默认 0.25、曲率调节 false、SLAM HuberLoss/restamp_tf true。此次没有修改这些文件。

Ubuntu `/home/kiki/fishbot4wd_v2/extra_packages` 中的 launch/YAML 是已有的旧副本，默认 0.07、曲率调节 true 等；此次保留其原值，并与修改前快照逐字节确认未变。**不要从这个旧副本整包覆盖工作空间或以它判断运行参数。** 本次仅同步恢复功能相关 Python 文件与测试，版本核对见 `verification/blocked_recovery_20261120/config_sources.json`。

## 本轮实车证据与回滚

两轮低速 A 均发生低矮障碍接触，B 轮未启动，不能标记为 A/B 验收通过。第二轮在用户停车时结束，非正常超时；`no_reachable_frontiers` 也不是碰撞检测证据。

已保存原日志与地图至主机 `docs/verification/field_validation_20261119_2319/`。不要删除这两轮数据或覆盖已保存地图。

Windows 原文件备份：`backups/blocked_recovery_20261119/`；Ubuntu 修改前的完整包分别位于 `/home/kiki/fishbot4wd_v2/backups/blocked_recovery_20261119/project_before` 与 `workspace_before`。

回滚必须在运动程序关闭时进行：从上述备份恢复各自包中的 `frontier_explorer.py`、`velocity_gate.py`，移走新增的 `recovery.py`，再在 `/home/kiki/fishbot_ws` 重新构建 `fishbot_autonomy`。原启动器和配置未改；不要启动整车验证回滚，也不要操作生产 Agent。移走/恢复测试和文档不影响运动链路。
