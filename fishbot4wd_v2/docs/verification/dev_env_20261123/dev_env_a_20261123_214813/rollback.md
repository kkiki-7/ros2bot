# DEV-ENV-A 回滚与清理

本 RUN 没有改动生产源码、`platformio.ini`、全局 Python、MSVC、系统 PATH 或用户级 PlatformIO 配置。测试 runner 的两个宏只影响本地 host 测试编译。

如需移除此 RUN 的 Python 环境和 PlatformIO Core home，可在确认路径后执行：

```powershell
$root = (Resolve-Path 'E:\ROS2开发\fishbot4wd_v2\docs\verification\dev_env_20261123\dev_env_a_20261123_214813').Path
Remove-Item -LiteralPath (Join-Path $root 'pio_venv') -Recurse -Force
Remove-Item -LiteralPath (Join-Path $root 'platformio-home') -Recurse -Force
```

若要回滚唯一工程源码树内变更，只需在 `tools/verify_control_io_isolation.py` 的 GCC 命令中移除 `-DFISHBOT_NATIVE_TEST=1` 与 `-DFISHBOT_TEST_REARM_SEAM=1` 两项；这会恢复原先无法编译的测试夹具配置。`platformio.ini` 和所有生产 C++ 文件均无需回滚。本 RUN 不会清理共享 pip 缓存。
