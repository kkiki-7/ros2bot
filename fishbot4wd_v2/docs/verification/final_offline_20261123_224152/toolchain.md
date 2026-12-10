# 工具链与依赖审计

## 当前可复用项

| 工具 | 检查结果 | 用途/限制 |
|---|---|---|
| Windows | Windows 11 x64，10.0.26200 | 主机离线验证环境 |
| Python | RUN 专用 venv 使用 3.12.7；当前 PATH 另有 Python 3.8.0 | PlatformIO Core 使用隔离 venv |
| PlatformIO Core | 6.2.0 | 已复用 DEV-ENV-A 的 venv；本轮配置解析通过 |
| GCC | CLion 随附 MinGW GCC 13.1.0，目标 `x86_64-w64-mingw32` | 普通原生 C++ 测试可用；缺 ASan/UBSan runtime |
| CMake/Ninja | DEV-ENV-A 记录 CLion CMake 4.1.2、Ninja 1.12.1；PATH 另有 Ninja 1.13.0 | 可用于 host 测试；没有 ESP32 工具链 |
| Git | Git for Windows 2.55.0.5 | 可用；工程目录无 `.git` 元数据 |
| Visual Studio/MSVC/Clang | DEV-ENV-A 未发现可用 MSVC；本轮检查的常见 Clang 路径不存在 | 没有备用 MSVC/Clang sanitizer 工具链 |
| WSL/Docker | WSL 无已注册发行版；Docker CLI 不在 PATH | 不能补做 Ubuntu 构建或启动容器 |

## PlatformIO 检查

- `platformio.ini` 要求 `espressif32@6.8.1`、ESP32-S3 和 Arduino framework。
- 本轮执行 `python -m platformio project config`，使用 DEV-ENV-A 的 Core 6.2.0，解析成功。
- Core Home 指向本 RUN 的 `platformio-home`；该目录只有 PIO 小型状态文件，没有 `platforms/` 或 `packages/`。
- 项目 `.pio` 和用户 `.platformio` 缓存均不存在。
- 历史依赖记录为 Arduino Core 2.0.17、ESP-IDF 4.4.7、Xtensa GCC 8.4.0+2021r2-patch5；没有本机平台包，不能把历史记录说成当前构建输入。
- 五项 Git 依赖在 `platformio.ini` 中是分支 URL，没有提交锁定。F10-A1 记录的历史提交是 MPU6050_light `d3e10a2545b03cfb874a9faaf4fc125d02d98421`、ESP32-TWAI-CAN `01251a430f40f487d55ce7d472feee9702e7d7b6`、Esp32McpwmMotor `145c06da90599769419abd46d858f17b4f018929`、Esp32PcntEncoder `7cce8d01fa2d343878f3e70c71d95cb51a387316`、micro_ros_platformio `cfee17faffaa532363b7151dd13af6a85c69d3c1`。
- DEV-ENV-A 的来源记录显示 GitHub Git transport 被 reset/timeout，codeload 超时；本轮不重复下载、不切换镜像、不绕过 TLS。
- ESP32 平台及工具包历史估算约 593,433,805 字节，Registry 库包约 406,539 字节，另加五个 Git 仓库未知大小。因 Git 依赖不可达且未固定，本轮不启动数百 MB 工具链下载。

## 依赖与环境变更

本轮没有安装软件、没有修改 Python/PlatformIO 用户配置、没有更改 `platformio.ini` 或任何核心依赖。DEV-ENV-A 的独立 Core venv 保持原样。当前 RUN 下只有项目配置解析所需的 PlatformIO Home 状态文件。
