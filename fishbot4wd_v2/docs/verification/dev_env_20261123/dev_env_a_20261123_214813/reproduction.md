# DEV-ENV-A 复现步骤

工作目录：`E:\ROS2开发\fishbot4wd_v2`。以下只运行 Windows 主机原生测试或解析 PlatformIO 配置，不访问板卡、串口、ROS 或 Agent。

## 原生 C++ 测试

在 PowerShell 中设置当前进程的工具路径和 UTF-8 解码，然后使用本 RUN 的 Python wrapper。wrapper 会从命令行剥离 GCC 不支持的 Sanitizer 标志，并在报告里标注 `sanitizers_applied=false`。

```powershell
$run = 'docs\verification\dev_env_20261123\dev_env_a_20261123_214813'
$env:Path = 'D:\Clion\CLion 2025.3.1\bin\mingw\bin;' + $env:Path
$env:PYTHONUTF8 = '1'
$env:PYTHONIOENCODING = 'utf-8'
C:\miniconda\python.exe "$run\run_native_without_sanitizers.py" tools\verify_fault_management.py --output-dir "$run\native\f03b_fault_management_rerun"
```

其他已验证 runner：`tools\verify_control_boundary.py`、`tools\verify_control_io_isolation.py`、`tools\verify_firmware_startup.py`、`tools\verify_config_service.py`、`tools\verify_kinematics_boundaries.py`、`tools\verify_sensor_snapshot.py`、`tools\verify_udp_transport.py`、`tools\verify_config_parser.py`。每次必须使用新的 `--output-dir`。

## PlatformIO Core

```powershell
$run = 'docs\verification\dev_env_20261123\dev_env_a_20261123_214813'
$env:PLATFORMIO_CORE_DIR = (Resolve-Path $run).Path + '\platformio-home'
$env:PLATFORMIO_DISABLE_PROGRESSBAR = '1'
# Keep PlatformIO state and telemetry settings inside this RUN.
& "$run\pio_venv\Scripts\pio.exe" settings set enable_telemetry No
& "$run\pio_venv\Scripts\pio.exe" --version
& "$run\pio_venv\Scripts\pio.exe" project config -d . --json-output
```

本次输出应为 Core `6.2.0`，配置中的开发平台为 `espressif32@6.8.1`。由于项目 `lib_deps` 有未固定的 Git URL 且 GitHub 当前不可达，本记录没有运行 `pio run`，避免解析到非历史提交或下载约 593 MB 后仍无法完成构建。

## 复现限制

MSVC、Clang 和 GCC Sanitizer runtime 均不可用。当前可重复的是 host-only 非插桩测试；ASan/UBSan、完整 ESP32-S3 构建、ELF/MAP/BIN 与 RAM/Flash 统计仍待工具链和 GitHub 依赖网络可用后执行。工程没有 `.git` 元数据，复现时应先按 RUN 记录核对源文件 SHA256。
