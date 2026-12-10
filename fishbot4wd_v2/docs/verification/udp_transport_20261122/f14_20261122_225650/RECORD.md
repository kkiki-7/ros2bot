# F14 UDP 回调错误与长度边界离线修补记录

- RUN_ID：`f14_20261122_225650`。
- 开始：2026-11-22T22:56:50+08:00；结束见 `summary.json`。执行机器时区 Asia/Shanghai。
- 基线继承 F19 与 F07 候选源码；前两批归档分别 30、33 份文件已逐一校验 SHA256，不改历史归档。
- 无可用 Git 元数据，修改前后哈希及备份见本目录。
- 现场仍按用户最后确认记录为整车断电；不能独立给传感器供电或断开电机动力连接，也没有经验证的独立硬件禁动急停。本批未读真实 ROS 图，未测量参数/端点/TF/CPU/电量，字段均为 null。

## 已核实接口

- 实际 PlatformIO 解析到 espressif32 6.8.1、Arduino 框架包 `3.20017.241212+sha.dcc1105b`（Arduino 2.0.17），不是根据目录名猜测。包清单见 `platformio_packages.log`。
- 在版本化框架目录核实 WiFiUDP::read 返回 int；上层 XRCE `recv_custom_msg` 只检查读返回值大于零，并在失败时读取回调 errcode。项目原回调把 int 直接赋 size_t 且从不设置 errcode，存在边界缺口；没有声称实车已经出现负数返回或内存破坏。
- `wifi_api_excerpt.txt`、`xrce_custom_transport.c` 保留接口依据。另保存 `actual_preferences_api_excerpt.txt`，确认实际被构建的 Arduino 2.0.17 中 putString 返回值语义与 F19 依据一致。F19 最初读取的无版本目录属于另一份已安装框架，不能仅凭该目录认定构建依赖；本次已按实际解析包补核，没有因此更换依赖或修改配置。

## 最小修改

1. 仅修改 `lib/MicroRosRwm/micro_ros_transport_wifi_udp.cpp` 两个读写回调。
2. 所有返回路径初始化可用的 errcode；正常读取超时为零字节、错误码 0；发送失败、短写、非法缓冲及异常读取返回值为零字节、非零错误码。
3. WiFiUDP::read 返回值保留 int，验证大于零且不超过调用者缓冲长度后才转换为 size_t。
4. 对空写 transport/args、空缓冲与零长度写/读在调用底层前返回失败。可选 errcode 指针为空时仍有正确返回值，不解引用空指针。
5. 不改变超时值、等待循环、MTU、flush、UDP 包处理机制、重连逻辑、Agent 或 ROS 配置。

新增 `tools/verify_udp_transport.py` 与 `test/native_udp_transport/test_udp_transport.cpp`，直接提取实际回调编译，使用假 UDP 和假时钟。提取工具复用 `verify_config_service.function_source`，其哈希已记录；未复制生产回调实现。

## 测试和构建

| 层级 | 结果 | 证据 |
|---|---|---|
| 修改前回归 | 传入已知非零错误码，原超时路径不能设置为预期值，断言按预期失败 | `red/report.json`、`red/tests.log` |
| 最终原生回归 | 9 组 PASS，ASan/UBSan 无错误 | `green/report.json`、`green/tests.log`、`green/build.log` |
| 完整固件构建 | PASS，19.49 s；RAM 113640/327680，Flash 897077/2097152 | `platformio_build.log` |
| 真机 UDP/Wi-Fi/板端重连 | NOT_TESTED | 实测为 null |
| 固件烧录 | NOT_TESTED，未执行 upload | `summary.json` |
| 真实静止链路 | BLOCKED | 现场既定禁动前提不满足；未上电联调 |

9 组覆盖：正常超时、正常接收、负接收返回值、超过缓冲长度的底层返回值、有数据但读取零字节、正常发送、begin/write/end 失败与短写、非法参数、可选错误码指针。异常返回来自故障注入，不能当成真机已复现的驱动异常。

没有修改 F19/F07 路径，继承其最后 20 组原生回归，不重复执行。本次最终完整固件同时包含 F09/F12 局部算术修补、F19、F07 和本批 F14 候选修改；均未因编译成功变成板端部署完成。

## 未完成边界

- 未实现完整数据报过长丢弃/排空、远端地址过滤、错误计数/诊断、发送路径 flush 导致接收缓冲变化的验证、MTU 端到端与网络长期丢包验收。
- 不声称真实网络连续性、Agent 会话残留、micro-ROS 重连或 F14 整体问题已解决。
- F01 控制任务阻塞、F02 板端故障保护、F03 重新授权及其他工程项仍按原记录开放；F07/F19 的完整参数语义/物理范围和实际读回仍未交付。
- 本轮没有运行 Domain 0/91 业务节点、调用真实服务、重启 Agent、改板端 NVS/标定或驱动电机。用户曾短暂上电，因此不引用更早的空 ROS 图作为当前图状态。
- 恢复分支、有效 A/B、长时建图、实车定位/续建仍待对应验收。当前设备无法独立禁用驱动，真实静止链路继续 BLOCKED；不再要求用户拆线或分供电，不自动上电。

## 回滚

仅回滚本批时恢复 `before/lib/MicroRosRwm/micro_ros_transport_wifi_udp.cpp` 并 `pio run` 重建，保留 F07/F19。新测试工具可停用。未烧录，不需回刷硬件。归档、日志和地图均保留；不得整包覆盖用户工作空间。
