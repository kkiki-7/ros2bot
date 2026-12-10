# F10-A1：实际依赖审查

## 审查对象与基线

- RUN_ID：`f10_a1_20261123_202127`，2026-11-23 Asia/Shanghai。
- F01 基线：`f01_20261122_234438`。
- F02/F03-A 固件：SHA256 `886d9d88aabbfb40dc7c1fca340b0bbdcc68c23493218bbd9f338461fe049143`。
- Ubuntu 构建根：`/home/kiki/fishbot4wd_v2/`；Windows 项目根：`E:/ROS2开发/fishbot4wd_v2/`。
- 实际依赖路径及哈希清单见 `dependency_evidence.json` 和 `dependency_evidence/`。

实际构建依赖指向 PlatformIO `espressif32@6.8.1`、包 `framework-arduinoespressif32@3.20017.241212+sha.dcc1105b`、目标 ESP32-S3、Arduino Core 2.0.17、ESP-IDF 4.4.7、Xtensa GCC 8.4.0+2021r2-patch5。所选 sdkconfig 为该 framework 的 `tools/sdk/esp32s3/qio_qspi/include/sdkconfig.h`，由 `checked_control_io.cpp.d` 的真实 include 路径确认。

构建依赖目录仍有 Esp32PcntEncoder `0.1.0+sha.7cce8d0` 源码对象，但本轮 F02/F03-A 候选不链接它的控制符号。当前固件实际链接 `libdriver.a` 中 legacy PCNT 驱动函数；生产入口是 `DiagnosticPcnt`，直接调用 `pcnt_unit_config`、`pcnt_get_counter_value`、`pcnt_get_event_status` 等，不安装应用层 overflow ISR。

## 真实文件和函数定位

| 文件/函数 | 实际位置与关键行 | SHA256 | 证据用途 |
|---|---|---|---|
| `Esp32PcntEncoder.cpp` | `.pio/libdeps/fishbot_motion_control_four_driver_v2/Esp32PcntEncoder/Esp32PcntEncoder.cpp`；17-31 ISR，33-82 init，97-123 start/reset/stop/getTicks，125-132 getSpeed | `6919826247ed30aa808e7b177503639d9ff4cc8d14649455725ed483a58f72d0` | 旧编码器累计逻辑 |
| `Esp32PcntEncoder.h` | 同目录；8-34 类状态，`accumu_count` 是普通 `int` | `a401b4108c3371a9cc54bcdd96be568d58902f78b6f15b7b646acb682b5a01b9` | 累计变量宽度/共享状态 |
| ESP-IDF `driver/pcnt.h` | framework `tools/sdk/esp32s3/include/driver/include/driver/pcnt.h`；62-69 事件位，92-105 参数结构，107-132 初始化/读取 API，135-168 pause/resume/clear，170-221 interrupt/event API，254-264 event status API，389-430 ISR 注册 API | `12821a704b3851f8c28d5d1b840533f875916ed07acce99a344f740cd0489421` | 当前版本 API 合同 |
| `pcnt_ll.h` | `tools/sdk/esp32s3/include/hal/esp32s3/include/hal/pcnt_ll.h`；95-100 读计数寄存器，108-134 pause/resume/clear，159-172 中断状态/清除，365-368 event status，374-380 filter 时钟单位 | `e2aa3018b8094cb42524e71719fbd207cd138e61393ca5ab9db23f9397918a64` | 实际低层寄存器操作 |
| `pcnt_hal.h` | `tools/sdk/esp32s3/include/hal/include/hal/pcnt_hal.h`；21-46 HAL 声明 | `56157e5ff9f6c57b328b00dc9412e40fa0a29c1997a2f0e4e967933aa721d9de` | HAL 层边界 |
| `pcnt_caps.h` | `tools/sdk/esp32s3/include/soc/esp32s3/include/soc/pcnt_caps.h`；21-22，4 units | `1ed917724c3702489186e2cfd7a8698b04fc8334d4db159bc194225776c0d1bd` | SoC 能力宏 |
| `pcnt_struct.h` | `tools/sdk/esp32s3/include/soc/esp32s3/include/soc/pcnt_struct.h`；145-152 限值寄存器宽度，163-205 清零/暂停位，208-267 当前 count/status | `e2776169fb4a48ef3e2ea4d57348e233926d9cec9cac8813aa21c93e964c5349` | 寄存器定义 |
| ESP-IDF 版本头 | `tools/sdk/esp32s3/include/esp_common/include/esp_idf_version.h`；22-26 | `56be0b78266695b3b2a5fd8af5e8661e26e270f7ea35cf0961b9444712c09aaa` | IDF 4.4.7 |
| 选中 sdkconfig | `tools/sdk/esp32s3/qio_qspi/include/sdkconfig.h`；9 目标宏 | `64e2f7e69a043f93df887256ad2ff0f18850e3559c4abfcc50e2c4eb174743a7` | 实际 ESP32-S3 config |
| 预编译 `libdriver.a` | `tools/sdk/esp32s3/lib/libdriver.a`，包含 `pcnt.c.obj` | `b8ab992d477263dba3306c057af7cb08f2808a22bc6aeec668c3a0d20e189773` | 实际二进制驱动 |
| 提取 `pcnt.c.obj` | 取自上述归档，符号含 `pcnt_get_counter_value`、`pcnt_get_event_status`、`pcnt_intr_service` | `fa4a313376c634692d87033397c5dcebef187f29c66452c81ddb777c3e651f70` | 归档内 C 源码未提供时的二进制审计 |
| Arduino Core 版本头 | framework `cores/esp32/esp_arduino_version.h`；22-26 | `b63e57731a24289b06eb96ded9e481ea719f4cde2ce7c41bd83c7646e0a6fe51` | Arduino Core 2.0.17 |
| PCNT driver compile dependency | `.pio/build/fishbot_motion_control_four_driver_v2/libb03/Esp32PcntEncoder/Esp32PcntEncoder.cpp.d` | 见 `dependency_evidence/build_dependencies/` | 证明库源码参与构建图；不等价于最终固件链接并运行 |

### 证据限制

`libdriver.a` 内没有随 PlatformIO framework 安装 `pcnt.c` 源码；该函数实现只能从**当前构建实际链接的预编译对象反汇编**核对，不能提供 C 源码行号。该对象的 archive/member 哈希、驱动符号表和反汇编已归档；对象本体未保留。ESP32-S3 芯片 TRM 的边沿/限值硬件语义与实际板端中断延迟仍需分别核验，不能由 IDF 头文件声明代替。

结论标签约定：`SOURCE`=当前确切源码/头/寄存器定义证明；`BINARY`=当前构建实际链接对象反汇编证明；`API`=当前版本头文件合同；`BOARD`=需要同硬件、同版本实测；`UNPROVEN`=现有证据无法证明。
