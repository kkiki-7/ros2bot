# DEV-ENV-A 工具链环境审查

- RUN_ID：`dev_env_a_20261123_214813`
- 日期/时区：2026-11-23，Asia/Shanghai
- 工程：`E:/ROS2开发/fishbot4wd_v2`
- 父候选固件 SHA256：`886d9d88aabbfb40dc7c1fca340b0bbdcc68c23493218bbd9f338461fe049143`（非 F03-B 修改后固件）
- 本阶段边界：离线环境审查/准备；不连接板卡、串口、ROS 或 Agent，不烧录，不发运动命令。

## Windows 工具清单

| 项目 | 实际发现 | 状态 |
|---|---|---|
| Windows | Windows 11 家庭中文版，版本 `10.0.26200`，64 位 | 已核实 |
| PowerShell | `7.6.9` | 已核实 |
| Visual Studio | VS Community 2022 `17.11.5` 注册记录指向已不存在的 `E:\m\VipSongsDownload`，安装标记 incomplete/not launchable | 不可复用 |
| MSVC | 未发现 `cl.exe` 或有效 MSVC 工具集 | 缺失 |
| MinGW/Clang PATH | `C:\MinGW\bin` 等 PATH 项指向不存在目录；未发现系统级 `clang++` | 不可复用 |
| Windows 原生 GCC | CLion 随附 `D:\Clion\CLion 2025.3.1\bin\mingw\bin\g++.exe`，GCC `13.1.0`，目标 `x86_64-w64-mingw32` | 可复用，需进程级 PATH |
| CMake | CLion 附带 `4.1.2` | 可复用 |
| Ninja | CLion 附带 `1.12.1`；Conda Scripts 另有 `ninja.exe` | 可复用 |
| Python | Conda `3.12.7` + pip `24.2`；独立 Python `3.8.0` + pip `19.2.3` | 3.12 适合新 venv；3.8 不作新环境 |
| PlatformIO Core | RUN 专用 Python 3.12 venv，Core `6.2.0`；`pio --version` 与项目配置解析通过 | 可用；venv 位于本 RUN |
| PlatformIO 平台/包缓存 | 未安装 Espressif32 平台和 ESP32 编译包；项目 `.pio` 与用户 `.platformio` 缓存均缺失 | 固件构建阻塞 |
| WSL2 | `wsl.exe` 存在，但无已注册发行版 | 不可用于当前本地构建 |
| Git | Git for Windows `2.55.0.5`；工程目录无 `.git` 元数据 | 可用/不初始化仓库 |

## 工程依赖基线

- `platformio.ini` 固定 `espressif32@6.8.1`；历史成功构建实际包为 Arduino Core `2.0.17`、ESP-IDF `4.4.7`、Xtensa GCC `8.4.0+2021r2-patch5`、ESP32-S3。
- 历史构建还记录 `framework-arduinoespressif32@3.20017.241212+sha.dcc1105b`、`tool-esptoolpy@1.40501.0` 和其他 ESP32 工具包；以 F10-A1 依赖证据为版本来源。
- Git 形式的 `lib_deps` 未在 `platformio.ini` 固定 commit；F10-A1 历史记录给出了五个实际提交。GitHub API 已将短 SHA 核验为完整提交，但 Windows `git ls-remote` 到 `github.com:443` 被重置/超时，codeload 也不可达。
- 没有下载/安装 Espressif32 平台、Arduino 框架、ESP-IDF SDK 或 Xtensa 工具链。由历史包元数据可知这些 Windows 包约需 593.43 MB，项目库包另约 0.41 MB；GitHub 源包大小未能获取。避免在必需 Git 依赖不可达时先下载约 593 MB 工具链。
- 独立 Core venv 使用 `requirements-platformio.txt` 固定 Core `6.2.0` 和 20 个运行依赖；PyPI 官方索引安装日志与 `pip freeze` 已归档。PIO Core 目录位于 RUN 内，telemetry 已在该隔离目录关闭；没有创建/修改用户 `.platformio` 配置。项目依赖版本声明未改写。

## 测试范围与证据边界

- F03-B 的 59 个状态机/故障测试组通过；无测试宏的生产锁定编译与运行通过。其他已运行的 host runner 共 94 组通过：F01/F03 控制边界、F01 I/O 隔离、启动、配置服务/解析、运动学、传感器快照和 UDP。总计 153 组，均为原生非 Sanitizer 插桩结果。
- F01 I/O runner 的共享 host fixture 原先漏传 F03-B 的 `FISHBOT_NATIVE_TEST` 与 `FISHBOT_TEST_REARM_SEAM`。本 RUN 只在 `tools/verify_control_io_isolation.py` 编译参数加入这两个测试宏，11/11 组通过；生产授权规则和生产源码未改。
- CLion GCC 13.1.0 没有 `libasan`/`libubsan`。探测链接明确报 `cannot find -lasan`、`cannot find -lubsan`；所有 sanitizer 标志均从实际编译命令剥离。因此 ASan/UBSan 未运行，PCNT sanitizer 红色复现也未运行。
- PIO Core `6.2.0` 已安装并可用，`pio project config` 解析项目成功。完整 ESP32-S3 构建未启动：项目含五个历史 Git 库依赖，当前无法连接 GitHub；且为避免无效下载，没有安装平台与约 593 MB 二进制包。
- `pip install` 日志报告安装成功，但外层进程在完成后仍未退出；已中断该进程，并用 venv 的 `pip freeze`、`python --version` 和 `pio --version` 独立确认所有包与命令可用。
- 一次 `pip --dry-run` 元数据解析仍将 pip `26.3`、charset-normalizer `3.5.3`、certifi `2026.11.20` 三个 wheel（约 2.29 MB）放入共享 pip 缓存；未安装，也未清理用户缓存。RUN 专用 venv 的正式安装使用官方 PyPI 索引和固定 requirements。

## 本 RUN 验证状态

## 最终判定

- Windows 原生 C++：可用，GCC `13.1.0`；153 个命名测试组普通编译/运行通过，另有生产锁定探测通过。
- ASan/UBSan：当前工具链不支持；没有把未插桩结果称为 sanitizer 通过。
- PlatformIO Core：可用，`6.2.0`，Python `3.12.7` 独立 venv。
- ESP32-S3 固件：未构建；平台/框架/SDK/交叉工具链未下载，固件 SHA、ELF/MAP、RAM/Flash 均为 `null`。
- 当前 `platformio.ini`、生产源码和 ESP32 核心依赖声明保持原样。工程无 `.git` 元数据，因此以 RUN 报告中的文件 SHA256 固定本次输入。
- 硬件、串口、ROS、Agent、Docker 与运动均未触及。
