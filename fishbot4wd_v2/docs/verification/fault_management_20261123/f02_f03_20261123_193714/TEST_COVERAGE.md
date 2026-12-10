# 原生测试覆盖和证据边界

## 最终唯一组数

| 最终目录 | 通过 | 新增 | 受影响回归 |
|---|---:|---:|---:|
| faults_06 | 49 | 49 | 0 |
| control_03 | 11 | 1 | 10 |
| f01_04 | 11 | 0 | 11 |
| sensor_02 | 9 | 1 | 8 |
| config_02 | 26 | 0 | 26 |
| startup_02 | 8 | 0 | 8 |
| kinematics_01 | 10 | 0 | 10 |
| 合计 | 124 | 51 | 73 |

最终 0 组失败，静态 6 项另列。Kinematics 四组边界原已存在于 F01，不算新增。三组 PCNT 旧缺陷红色证据不加入 PASS 总数。中间运行重复次数不累计。`tests/final_selection.json` 保存精确选择与报告 SHA。

## 编译与矩阵

真实 checked_control_io.cpp、Kinematics.cpp、PidController.cpp、状态头及从 fishbot.cpp 提取的控制/Twist/故障函数参与 C++ 测试。仅 IDF/RTOS/时间/外设被替代；测试中的可信批次、批准时间界限与授权均是合成输入，生产无设置入口。ASan/UBSan；控制、运动学、故障专项增加 float-cast-overflow。沿用既有告警规则，未降低等级。

| 要求 | 测试证据 | 限制 |
|---|---|---|
| 四轮正常、单轮缺失、多轮失败、撕裂、不可信、限值事件 | faults_06 对应 normal/single_missing/multiple_read_failures/inconsistent/limit 等 | 正常运动分支用合成可信后端；真实 PCNT 不被信任 |
| 正反方向/越限及回绕 | diagnostic_limits、diagnostic_direction_wrap_untrusted；真实 Kinematics 正反 int32 回绕 | 验证诊断拒绝和算术，不证明物理脉冲累计无丢失 |
| dt 0/短/长、旧采样、微秒回绕、反向时间、四轮偏差/批次跨度 | faults_06 dt/time/stale/skew/span；kinematics_01 | 使用合成策略，不是生产物理阈值 |
| 非有限目标/轮速/odom/输出、零目标下坏轮速 | faults_06、control_03 | 不量化实际轮速精度 |
| MCPWM 每阶段/初始化/写零失败 | faults_06 motor_init_write_errors、driver_failure、zero_failure | IDF 返回注入，不是电机物理失效注入 |
| 锁存、旧 epoch、PID复位、普通命令/重连/配置不可解锁 | faults_06、control_03、config_02 | 当前真实生产无解锁路径，不证明未来适配器权限 |
| 授权各前置条件/重复/过期/新故障/停止竞争 | faults_06 rearm_*、stop_cancels_pending_grant、saturation_generation | “合法”仅合成内部证据，不等于真实人身份验证 |
| 原子通知/普通命令并发、持锁、重复转换/计数溢出 | 20000 次并发通知及命令、1000 次状态转换、f01_04、sensor_02 | std::mutex/主机线程，不是 ESP32 ISR/FreeRTOS 时序证明；未运行 TSan |
| 锁定期间测量基线维护、首次 rebase | faults_06 encoder_rebase/locked_samples_keep_baseline | 避免软件陈旧基线，不证明后端可信 |
| 故障期间旧快照/慢IMU后失效 | sensor_02 fault epoch 用例 | 不验证 I2C 真实成功及 ROS TF |
| F01/F07/F12/F19/启动边界 | f01_04/config_02/sensor_02/startup_02 | 保留实际函数测试；硬件层仍 BLOCKED |
| F14 UDP/未变解析器/IMU SI历史 | evidence_reuse.json 的文件/函数 SHA | 历史检查不算本轮新增；dispatcher 增加 read_fault，已通过配置支架回归 |

## 所有失败和修复经过

- faults_01：新支架未使用对象/符号触发 Werror；修正支架，不降告警。
- faults_02：初始化失败注入按 11 次预期，但实际 checked PCNT 初始化调用为 10 次；改正测试调用计数，生产逐次返回检查保留。
- f01_01：旧支架固定采样戳，触发新 dt=0 保护；让合成时钟按控制步推进，未放宽 dt 校验。后续重复控制也需新样本。
- build_01.log：Arduino 宏 `bit` 与新增函数名冲突；改名 `reason_bit`，未更改 SDK。
- pcnt_red/：早期 mock 事件位不符真实 API；改为 H=32/L=16，保留并重跑 corrected_masks。
- 原累计 signed overflow、忽略读错误和撕裂的三个预期失败见 corrected_masks；生产不再信任该后端，而不是宣称累计算法已修复。
- 中间 faults/control/f01/sensor/build 日志全部保留。测试通过数量仅按最终选择计算。
- 证据审查脚本初版按逐轮调用文本寻找引脚，未识别当前数组循环，得到 false；旧输出保留为 `review/static_review_initial.json`，修正为解析数组并与真实基线逐轮比较。此项不计为原生测试组。

F01 静态 6 项：控制无慢 I/O、控制无无界应用锁、UART 有界、显示/WiFi 所有权、同步已校验 PWM、无新增任务/队列。SDK 内部锁日志仍存在，静态 PASS 不代表全系统无阻塞。
