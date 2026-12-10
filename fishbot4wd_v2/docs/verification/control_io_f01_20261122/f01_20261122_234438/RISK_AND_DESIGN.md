# F01 实时路径、风险与最小隔离设计

状态：应用层控制/I/O隔离离线 PASS；整体 PARTIAL；真实板端 BLOCKED_HARDWARE。
引用位置针对本轮 sources/ 和 before/ 固定副本，不指向未冻结的未来版本。

## 真实调用关系

```mermaid
flowchart TD
  Setup[setup_fishbot：一次硬件初始化] --> Loop[Arduino loopTask：core1 / priority1 / 8192字节]
  Setup --> Transport[transport_task：core0 / priority1 / 10240字节]
  Loop --> Tick[vTaskDelayUntil：保留名义10ms；迟到归零并重新锚定]
  Tick --> PID[尝试取PID快照：忙则沿用上次整组参数]
  PID --> Cmd[尝试取最新命令：忙则归零并废弃旧epoch]
  Cmd --> PCNT[4路本地PCNT读取和运动学]
  PCNT --> Compute[4轮PID、有限值检查和PWM百分比限幅]
  Compute --> PWM[同步MCPWM：无异步输出队列]
  PWM --> Snap[尝试提交完整odom/轮速快照：忙则丢弃遥测]
  Transport --> Slow[ADC / OLED / 按键 / String / 配置NVS和日志]
  Transport --> UART[每批最多128字节；仍可在命令处理里等待]
  UART --> ROS[UDP / Agent状态机 / executor / 配置服务]
  ROS --> Stage[完整PID快照和命令邮箱]
  Stage --> PID
  Stage --> Cmd
  Snap --> Read[通信任务复制快照；500ms过期或未同步不发布]
  Read --> IMU[通信任务独占IMU采样；独立时间戳与有限值检查]
  IMU --> Publish[wheel / odom / imu 发布]
  Event[ESP WiFi事件任务] --> Atomic[原子状态和原因；不改显示String]
  Atomic --> Slow
```

稳态是两个应用任务，另有ESP SDK/WiFi/ISR；原配置服务的延迟重启任务保持原样。没有新建任务、队列、动态消息缓冲或异步电机输出任务；配置接口与四轮差速模型不变。控制与通信都为优先级1，旧注释“控制优先”不符合SDK实际配置，已改正。8192/10240是配置栈，不是实测高水位。

## 逐路径审查与风险

| 项 | 原始位置 | 实现证据及阻塞类型 | 本轮处置 / 剩余风险 |
|---|---|---|---|
| R01 高 | before/src/fishbot.cpp:590附近，loop_fishbot_control | ADC、display.updateDisplay、button.tick、imu.update；显示用String/动态内存并通过Wire发送；按键回调可日志/NVS/重启 | 慢工作转至通信任务service_slow_io和发布读快照；控制不再调用这些函数 |
| R02 高 | before/src/fishbot.cpp:168/539，apply_pending_pid_configuration / loop_fishbot_control | portENTER_CRITICAL跨核无限自旋；正常持锁只是固定复制，没有I/O或嵌套锁，但异常持锁仍阻塞控制 | 控制只用SDK实际支持的portTRY_ENTER_CRITICAL(...,portMUX_TRY_LOCK)；参数忙推迟，命令忙归零 |
| R03 高 | before/src/fishbot.cpp:68，invalidate_motion_command / stop_fishbot_motion | 归零前等待命令锁，会使“异常处理”本身卡住 | 原子epoch废弃旧命令，无须命令锁；callback开始时取epoch，输出前再核对。后续新命令仍能恢复，不冒充F03人工重新授权 |
| R04 中 | before/src/main.cpp:71，loop | 相对delay(10)后执行工作，实际周期=延时+工作，慢I/O导致漂移 | 绝对tick调度，仍10ms名义预算；迟到次数可调试读取，迟到先清旧命令再重锚，不追赶积压周期；真实抖动未测 |
| R05 中 | before/src/fishbot.cpp:617，loop_fishbot_transport | while(Serial.available())可能在持续流量下耗尽不了；解析/NVS/串口输出仍不确定耗时 | 每轮最多128字节，促使状态机获得机会；不是通信总时长保证，不改变串口协议/波特率 |
| R06 中 | before/src/fishbot.cpp:188，WiFiEventCB | ESP事件任务与控制/通信同时改display String，动态内存所有权不清 | 事件只存原子枚举/原因，显示String在setup完成后由通信任务独占；WiFi事件日志改为最新状态显示，不保留逐事件队列 |
| R07 高，未闭环 | dependency_evidence/Esp32McpwmMotor.cpp及mcpwm_*.disassembly.txt | 同步PWM封装内部调用IDF；mcpwm_critical_enter反汇编可见-1超时参数；无效参数/未初始化路径有esp_log_write。stopMotor为空，本项目没有使用它 | 保留同步输出避免旧输出积压；应用层无通信侧MCPWM写者，但不能声称底层无锁/无日志/确定WCET。未修改依赖库或驱动接口 |
| R08 高，未闭环 | dependency_evidence/Esp32PcntEncoder.cpp，getTicks/pcnt_overflow_handler | getTicks是本地寄存器读+ISR累计值；IDF错误分支会日志；累计值与硬件计数配对不是原子一致快照，返回错误未上抛 | 记录F02/F06依赖缺口，不把主机Gate当成板端保护；未改.pio依赖或虚构脉冲物理阈值 |
| R09 高，未闭环 | src/fishbot_config.cpp / Flash NVS实现 | 通信任务写Flash仍可能经ESP SDK暂停另一核/cache；双核分任务不能隔离全芯片停顿 | 不能证明存储时持续按时输出；需后续板端时延/故障锁存与独立健康保护，不给出硬实时PASS |
| R10 中，部分 | before/src/fishbot.cpp:122，update_sensor_snapshot | 控制访问rmw时间状态，通信同步与控制跨核共享；通信可重复发布旧快照 | 控制只存millis；通信在当前已同步epoch下减年龄，旧快照保留采集时刻；超过现有500ms软件预算不发布，IMU采样单独打戳。时间跳变/49天整圈/scan和TF主机重戳尚未闭环 |
| R11 高，未闭环 | lib/Imu/ImuDriver.cpp / dependency_evidence/MPU6050_light.cpp | update/fetchData无I2C成功结果；Wire默认50ms每次事务；有限值不能证明真实新数据 | 本轮仅隔离控制，不谎报I2C健康。IMU移至发布读取，采样跟随通信/发布，可能低于原频率；量程、滤波/角度积分效果与错误传播待板端验收 |
| R12 高，未闭环 | loop任务/PWM保持行为 | 控制任务彻底挂起或全芯片停顿时，同任务超时和deadline检查不能运行；PWM可能保持旧输出 | 本轮没有设计或宣称独立硬件/安全任务制动；无真实失速/急停保护证明，禁止据此放行运动 |

## 控制周期中的每一步

| 步骤 | 等待锁/队列 | 网络/串口/存储 | 动态分配/无界循环 | 剩余时间风险 |
|---|---|---|---|---|
| wait_control_period | 明确等待到下一tick；无消息队列 | 无 | 无 | 调度、Flash、ISR；不是独立看门狗 |
| apply_pending_pid_configuration | 单次try-lock，忙返回 | 无 | 四轮固定循环；无 | 原有PID设置不变；非法快照丢弃并保留上一组 |
| 命令复制/epoch/年龄 | 单次try-lock，忙归零；原子epoch | 无 | 固定复制；无队列积压 | 原子lock-free不等于全平台硬实时；Twist无源序号 |
| PCNT / Kinematics / PID | SDK PCNT读；PWM内部临界区见R07/08 | 应用无；SDK错误分支可日志 | 固定四轮/数学计算 | 编码器异常/数值/时间/外部准确度仍部分 |
| 输出前校验/同步PWM | 无软件输出队列；驱动内部锁 | 无应用网络等 | 固定四轮；无 | 不是硬件零输出/制动时延证明 |
| update_sensor_snapshot | 单次try-lock，忙丢遥测 | 无 | 固定大小struct复制，IMU占位字段仍固定；无分配 | 快照完成时刻不等于各编码器同时采样 |

## 数据和失败语义

- F07仍为一个最新值邮箱。空邮箱无操作；消费者停顿时覆盖旧待处理快照，恢复后四轮一致应用最新值。无队列创建/满队列故障；不承诺中间每个配置都生效。服务仍只确认保存/提交，不是控制任务已应用回执。
- 命令邮箱只保留本地最后一次接收；500ms超时保留。非法值、命令锁失败、数值异常及调度迟到均可废弃旧epoch并写四轮零；未实现严重故障人工重新授权锁存。
- Twist不携带源序号/采样时间，无法拒绝网络中语义重复/乱序的有效指令；本轮只能拒绝本地失效epoch，不能声称防重放完成。epoch为uint32，回绕限制不隐瞒。
- 不采用异步输出队列，避免排队执行旧PWM；电机写入顺序与原接口保留，四轮非有限值检查及硬限幅仍在所有正常非零写入前完成。
- odom与轮速跨核完整快照；IMU由通信线程在本地快照副本中更新，独立采样戳。断开时间同步时抑制发布，过期遥测不伪装成新数据；实际I2C读成功无法由当前驱动确认。
- OLED/ADC/按键可能因网络等待而反应变慢；按钮不是硬急停，不能依赖它保证立即制动。ADC只在最近完整快照四轮输出都为零时读取，不据此证明车身物理静止。

## 不做的扩展

不改PID公式/增益/标定/频率目标/优先级，不新增任务，不更换SDK，不改ROS链路、Agent、Gate、Explorer、launch或YAML。不把取消任务或关闭通信当成电机输出安全证明。
