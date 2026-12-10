# DEV-ENV-A 下载清单

核对日期：2026-11-23（Asia/Shanghai）。以下是安装 ESP32 构建环境所需组件的版本、来源和归档大小。除独立 PlatformIO Core 的 Python 依赖外，嵌入式工具包和库包均未下载。

## Python 环境

PlatformIO Core `6.2.0` 使用 Python `3.12.7`，来源为官方 PyPI `https://pypi.org/`。wheel 大小合计 `2,128,259` 字节。20 个 Core 运行依赖版本固定在同目录的 `requirements-platformio.txt`。

| 包 | 版本 | wheel 大小（字节） |
|---|---:|---:|
| platformio | 6.2.0 | 418,578 |
| bottle | 0.13.4 | 103,807 |
| click | 8.5.1 | 126,163 |
| colorama | 0.4.6 | 25,335 |
| marshmallow | 4.4.0 | 53,724 |
| pyelftools | 0.33 | 201,178 |
| pyserial | 3.5 | 90,585 |
| requests | 2.34.2 | 73,075 |
| semantic-version | 2.10.0 | 15,552 |
| tabulate | 0.10.0 | 39,814 |
| ajsonrpc | 1.2.0 | 22,753 |
| starlette | 1.10.0 | 80,571 |
| uvicorn | 0.54.0 | 87,427 |
| wsproto | 1.3.2 | 24,405 |
| charset-normalizer | 3.5.3 | 214,472 |
| idna | 3.20 | 69,583 |
| urllib3 | 2.8.0 | 135,717 |
| certifi | 2026.11.20 | 127,913 |
| h11 | 0.16.0 | 37,515 |
| anyio | 4.16.0 | 134,521 |
| typing-extensions | 4.16.0 | 45,571 |

## PlatformIO Registry

来源为官方 PlatformIO Registry `https://dl.registry.platformio.org/`。Windows x86_64 对应工具包归档共 `593,433,805` 字节；其余平台变体不下载。

| 组件 | 版本 | Windows x86_64 归档大小（字节） |
|---|---|---:|
| platformio/platform/espressif32 | 6.8.1 | 915,279 |
| platformio/tool/framework-arduinoespressif32 | 3.20017.241212+sha.dcc1105b | 246,321,254 |
| espressif/tool/toolchain-xtensa-esp32s3 | 8.4.0+2021r2-patch5 | 84,769,299 |
| espressif/tool/toolchain-riscv32-esp | 8.4.0+2021r2-patch5 | 258,829,021 |
| platformio/tool/tool-esptoolpy | 1.40501.0 | 518,547 |
| platformio/tool/tool-mkfatfs | 2.0.1 | 990,541 |
| platformio/tool/tool-mklittlefs | 1.203.210628 | 343,860 |
| platformio/tool/tool-mkspiffs | 2.230.0 | 746,004 |

历史锁定的项目库包来自同一 Registry，归档共 `406,539` 字节：Adafruit SSD1306 `2.5.17`（24,351 字节）、Adafruit GFX Library `1.13.0`（318,076 字节）、Adafruit BusIO `1.17.4`（23,086 字节）、OneButton `2.6.2`（23,588 字节）、Time `1.6.1`（17,438 字节）。

## 固定 Git 依赖

以下提交由 F10-A1 的实际包记录和 GitHub commit API 核对。官方 GitHub/codeload 地址在本机连接重置或超时，无法取得归档大小；没有改用第三方镜像。

| 库 | 固定提交 | 来源 | 大小 |
|---|---|---|---|
| MPU6050_light | `d3e10a2545b03cfb874a9faaf4fc125d02d98421` | `https://github.com/fishros/MPU6050_light.git` | 未能读取 |
| ESP32-TWAI-CAN | `01251a430f40f487d55ce7d472feee9702e7d7b6` | `https://github.com/handmade0octopus/ESP32-TWAI-CAN.git` | 未能读取 |
| Esp32McpwmMotor | `145c06da90599769419abd46d858f17b4f018929` | `https://github.com/fishros/Esp32McpwmMotor.git` | 未能读取 |
| Esp32PcntEncoder | `7cce8d01fa2d343878f3e70c71d95cb51a387316` | `https://github.com/fishros/Esp32PcntEncoder.git` | 未能读取 |
| micro_ros_platformio | `cfee17faffaa532363b7151dd13af6a85c69d3c1` | `https://github.com/micro-ROS/micro_ros_platformio.git` | 未能读取 |

若全部可达，已知包归档需约 `595,968,603` 字节（约 596 MB），另加上表中五个 Git 仓库的未知大小。下载前应再次检查来源和当前可用空间；本轮只安装了 Core venv，没有安装上述 ESP32 平台包。
