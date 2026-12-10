# 测试结果

## 本轮实际执行

| 命令/检查 | 结果 | 证据边界 |
|---|---|---|
| python tools/test_exploration_guard.py | PASS，2/2 | mock rclpy；验证 guard 逻辑，不是 ROS 图集成测试 |
| python tools/test_mapping_checkpoint.py | PASS，8 项均 SKIP | Windows Python 缺少 PyYAML；没有伪造地图校验 PASS |
| python -m py_compile ... | PASS | 语法/字节码检查，不代表 ROS import 或运行时正确 |
| Git Bash bash -n 六个脚本 | PASS | 仅 shell 语法，不执行 launch、ROS、map_saver 或雷达 |
| 安全静态回归（rg/源码检查） | PASS | 见 security_regression.md |

## 环境阻塞

Windows 当前缺少 rclpy、launch、launch_ros、PyYAML、pytest、ros2、colcon、pio、C/C++ 编译器。不能在本机运行 ROS 集成测试、ROS 包构建、ESP32 构建或历史 C++ 测试。

## 历史证据（未重跑）

此前阶段记录的 153 组普通主机测试仍只作为历史证据；本轮没有把它们计入本轮通过数。ASan/UBSan、ESP32-S3 完整构建和板端/实车测试仍为 NOT_RUN/BLOCKED。

## 计数

- 本轮明确通过：2 个 mock 单元测试、Python 语法检查、6 个 shell 语法检查和静态安全回归。
- 本轮实际运行的 unittest 用例：10（2 PASS、8 SKIP）。
- 不可将 skip 或静态检查称为 ROS/板端功能通过。
