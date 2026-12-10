# 第二轮测试结果

## 本轮实际执行

| 测试 | 结果 | 证据边界 |
|---|---|---|
| Windows py_compile | PASS | Python 语法；不代表 ROS 运行时 |
| Windows exploration guard mock | PASS，2/2 | mock rclpy；不代表实时 ROS graph |
| Windows map unittest | SKIPPED，12 项 | 本机缺 PyYAML |
| Ubuntu 临时 map unittest | PASS，12/12 | /tmp 副本，含 PGM/PNG 异常路径 |
| Ubuntu 临时 guard mock | PASS，2/2 | /tmp 副本 |
| Ubuntu 临时 py_compile | PASS | /tmp 副本 |
| Ubuntu fishbot_autonomy + fishbot_bringup 联合 colcon build | PASS | `/tmp/fishbot_feature_opt2/install_all`；按依赖顺序构建 |
| Ubuntu exploration --show-args | PASS | 只解析 launch 参数，未创建节点 |
| 现有 ROS graph | 只读 | Agent 存在，业务节点未运行；未启动新节点 |
| ROS launch 集成/节点发现 | NOT_RUN | 禁止为了验证启动业务 launch |
| C/C++/ESP32/ASan | BLOCKED/NOT_RUN | 本轮无工具链和硬件授权 |

## 计数口径

- Python unittest 实际执行 14 项：Ubuntu 临时 12 项地图 + 2 项 guard，全部 PASS。
- Windows 另执行 2 项 guard PASS；地图 12 项全部 SKIPPED。
- 不把 py_compile、colcon 或 show-args 计为运行时运动/ROS 集成通过。

