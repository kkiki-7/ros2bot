# F03-B 输入路径审查

## 审查基线

- RUN_ID：`f03_b_20261123_205640`。
- 继承：F01 `f01_20261122_234438`、F02/F03-A `f02_f03_20261123_193714`、F10-A1 `f10_a1_20261123_202127`。
- 代码范围：当前 Windows 工程 `E:/ROS2开发/fishbot4wd_v2/`；不连接 Ubuntu、板端、串口或 ROS。
- 当前 F02/F03 候选固件 SHA256：`886d9d88aabbfb40dc7c1fca340b0bbdcc68c23493218bbd9f338461fe049143`。

## 输入通道清单

| 输入来源 | 当前用途及源码链路 | 人工身份依据 | 能否授权 |
|---|---|---|---|
| 普通 Twist | micro-ROS executor 注册订阅，`src/fishbot.cpp:590`；`callback_twist_subscription_` 只在 `motion_allowed` 时写四轮命令邮箱，`src/fishbot.cpp:1083-1112` | 消息无应用层用户身份、授权序号、会话挑战或可信时间字段；本地接收时间由设备生成 | 禁止。故障锁定时拒收；仅是普通运动命令 |
| UART | `loop_fishbot_transport` 每轮最多解析 128 字节，进入 `deal_command`，`src/fishbot.cpp:843-856` | UART 物理接入不等于操作者身份验证；没有挑战、权限或重放验证 | 禁止。`read_fault` 只读；`restart` 只重启；其他 key 走配置校验/保存 |
| UDP/Wi-Fi | 当前 micro-ROS UDP client transport，再由 ROS executor 分发 Twist 和 `/fishbot_config`；`src/fishbot.cpp:488-510, 565-594` | 未发现应用层认证、签名、请求序号或来源身份校验 | 禁止。网络来源不可作为授权证据 |
| `/fishbot_config` | ROS service callback 校验字符串/配置范围并存储，`src/fishbot.cpp:577-594, 1118-1209` | 服务请求没有授权字段或身份验证 | 禁止。`system=restart` 也不清除 RAM 故障状态；配置服务不是授权接口 |
| 本地按键 | GPIO 0 的 `OneButton`：单击切显示、双击切传输模式并重启、长按切运动模型并重启；`src/fishbot.cpp:340-379, 395-403, 829` | 物理输入可证明存在本地按键事件，但目前无授权专用动作、操作意图确认或安全输入电气验证 | 当前禁止。不能把现有点击/重启动作提升为 rearm |
| 故障查询 | UART `command=read_fault` 打印锁存快照，`src/fishbot.cpp:454-457` | 只读，无身份含义 | 禁止授权 |
| Wi-Fi 状态/Agent 重连 | Wi-Fi 事件及 Agent 状态机维护通信，`src/fishbot.cpp:296-333, 831-958` | 仅连接状态，不代表用户或安全恢复条件 | 禁止授权 |
| 其他 ROS 接口 | 当前 transport 仅注册 Twist、timer 和 `/fishbot_config`，`src/fishbot.cpp:565-594` | 未发现故障清除/rearm service、action 或 topic | 不存在 |

## 命令元数据与状态写入

- `MotionCommand` 保存四轮目标、设备端 `received_ms`、设备端 `epoch` 和 `valid`；没有来自发送端的序号/时间戳/会话身份，`src/fishbot.cpp:63-70`。
- 普通 Twist 不能携带 F03 授权证据。严重故障使 `motion_allowed=false` 并递增命令 epoch，`src/fishbot.cpp:138-147`；控制输出前再次核对 pending faults 与 epoch，`src/fishbot.cpp:763-768`。
- 生产 `control_faults` 是 `src/fishbot.cpp` 内部静态对象。控制路径调用 `report`/`healthy_cycle`；全工程生产源码没有 `begin_rearm` 或 `commit_rearm` 调用点。只有原生测试合成证据并调用它们。
- `FaultStatus` 生产读取路径复制到 try-lock 保护的只读快照；UART 命令只打印快照，不写状态。
- `pending_control_faults` 是按原因合并的原子位掩码。相同原因在一次 `exchange` 前重复通知会合并，不可解释为精确故障次数；`exchange` 之后到达的新位留待下一个控制周期。

## 判定

当前工程没有能证明“输入来源可信、操作者身份可信、意图明确、故障条件已清除、请求新鲜且唯一”的生产授权来源。按键是现有输入中唯一现场物理输入，但当前功能不是授权并且缺少硬件/操作验证。保留生产锁定；不把 UART、UDP、配置服务、Twist 或 `VERIFIED_LOCAL` 测试断言改作生产凭据。
