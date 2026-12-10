# F19 配置服务应答离线修补记录

- RUN_ID：`f19_20261122_224112`。
- 开始：2026-11-22T22:41:12+08:00；结束及归档时间见 `summary.json`。
- 实际执行机器时区：Asia/Shanghai（UTC+08:00）。客户端环境提示时区为 America/Phoenix，与机器时间不同；本记录保留实际输出的偏移，不换算或猜测。
- Windows 工程：`E:/ROS2开发/fishbot4wd_v2/`；Ubuntu 固件工程：`/home/kiki/fishbot4wd_v2/`。
- 无可用 Git 元数据，以修改前后 SHA256 与备份留证。
- 现场：用户确认整车断电，无可独立断开电机驱动的已验证硬件急停，不能分供电或断开电机动力线。没有本轮电量、传感器频率、ROS 端点、TF、CPU 实测，均为 null。

## 修改与保留边界

1. `src/fishbot.cpp` 仅修改配置服务回调及增加 `<cstring>`：修正 value 回显；验证请求 data/size/capacity、终止符和内嵌 NUL；预检响应容量；维护响应字符串 size；存储失败时不执行 PID 更新或安排重启；检查重启任务创建结果；失败清空 key 并输出有界原因，避免回传旧请求结果。
2. `src/fishbot_config.cpp` 仅将配置写入日志由明文 value 改成字节数，服务回调不再输出全配置。显式串口 `read_config` 的既有行为不属于本次修改。
3. 新增 `tools/verify_config_service.py`、`test/native_config_service/test_config_service.cpp`：从真实生产源码提取函数体，替代 Arduino String、NVS、RTOS、PID 依赖并原生编译。替代件不执行重启任务，不连接串口、ROS 或控制板。
4. 未修改 `.srv`、launch、navigation.yaml、slam.yaml、Gate/Explorer、PID 算法、标定或 NVS。未改变 ROS 工作空间/install。

## 原接口的应答约定

| 情况 | response.key | response.value | 不能据此宣称的内容 |
|---|---|---|---|
| 非空值存储成功、所需任务成功入队 | 原 request.key | 原 request.value | 实际执行重启、四轮统一生效、运行时参数读回 |
| 非法 ROS 字符串 | 空字符串 | `error:invalid_request` | 任何配置已写入 |
| 空 key、key 超过 NVS 15 字节、空 value | 空字符串 | `error:unsupported_length` | 空值清除已成功；本次写入前拒绝 |
| 响应内存不足或不可用 | 空 key（缓冲可用时） | 有界 `error:response_capacity`（缓冲可用时） | 可保证错误消息完整传到主机；不可用缓冲可能导致服务发送失败 |
| Arduino String 分配失败 | 空字符串 | `error:allocation_failed` | 配置已写入 |
| NVS 保存失败 | 空字符串 | `error:storage_failed` | NVS 原值一定不变；commit 失败可能存在不确定性，不声称事务回滚 |
| NVS 已保存，但重启任务创建失败 | 空字符串 | `error:restart_schedule_failed` | 板子已重启；此错误不回滚已保存值 |

接口仍只有 key/value，调用方应核对非空返回 key 与请求 key 一致、value 与请求一致；不能把收到任意 response 当成功。响应缓冲极小时原因可能截短，但 key 为空仍表示失败。尚未交付主机配置管理客户端。

实际 `micro_ros_string_utilities_init_with_size(100)` 分配 101 字节；本回调不扩容。NVS key 最多 15 字节，来自已安装 Preferences/ESP-IDF 限制。Preferences::putString 对成功保存空值与失败均返回 0，故本服务保守拒绝空值。没有凭空设定速度、PID 或硬件参数上限；也没有增加参数读取操作。

## 验证证据

| 层级 | 结果 | 证据 |
|---|---|---|
| 修改前回归 | 原回调的响应字段/长度断言失败，符合预期 | `red/report.json`、`red/tests.log` |
| 原生回归 | 15 组 PASS，ASan/UBSan 无错误 | `green/report.json`、`green/tests.log`、`green/build.log` |
| ESP32-S3 完整构建 | PASS，15.46 s；RAM 113624/327680，Flash 897009/2097152 | `platformio_build.log` |
| 固件烧录 | NOT_TESTED，未执行 upload | `summary.json` |
| 真实服务/NVS/RTOS/控制板 | NOT_TESTED | 板端实测为 null |
| 真实静止链路 | BLOCKED，当前供电/禁动条件不满足既定现场门槛 | 用户现场反馈；未采集真实 ROS |
| V01—V10 | 本批未测试，不继承为通过 | 不存在本批运动记录 |

15 组覆盖：正确回显、非法字符串元数据/空请求、响应容量、NVS 失败不应用 PID、不安排重启、连续长短请求及失败清旧响应、空值拒绝、NVS key 长度边界、100 字节值与精确响应容量、空响应、分配失败、重启任务失败、PID 既有应用路径、重启入队、日志不泄露测试密码。

未重跑历史恢复、SLAM、定位等已通过且未受影响的隔离测试。此原生测试不经过 DDS 序列化，也不证明 ESP32 NVS、实际调度或真实参数生效。

## 未闭环项与下一步

- F19 仅完成应答与边界修补；完整键注册表、数值语义与物理范围、空值写入支持、配置客户端错误处理和实际读回仍未完成。非法数值尚可能经既有转换写入，不放行在线调参或运动。
- F07：ROS 成功路径仍只更新 PID 0/1，且通信/控制核之间没有统一应用边界；未把该已知缺口当成 F19 成功证据。下一项可离线审查四轮配置快照及控制周期应用方案。
- F01/F02/F03、真实时间链、硬件保护、真实链路和后续实车验收仍按既有门槛推进；软件 Gate 不代替硬件禁动。
- 未重新采样正常 Domain 0；用户短暂上电可能改变旧 Agent 会话，不引用上批的“ROS 图为空”作为现状。

## 回滚

本地与 Ubuntu 的 `before/src/` 保留两个生产文件，`before_windows.json` / `before_ubuntu.json` 记录修改前哈希；Ubuntu 中的旧构建产物及新固件哈希见归档。若需回滚候选源码，仅恢复这两个文件并 `pio run` 重建；不要整包覆盖，不删除地图、日志或证据。新测试工具可停用。由于没有烧录，不需回刷板子。架构进度文档修改前版本也已备份。
