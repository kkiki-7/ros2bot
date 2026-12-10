# 构建结果

| 项目 | 结果 |
|---|---|
| Ubuntu 临时 fishbot_autonomy + fishbot_bringup 联合 colcon build | PASS；依赖顺序正确 |
| Ubuntu 现有 fishbot_bringup/fishbot_autonomy install | 未修改；不能视作本轮构建结果 |
| Ubuntu source/install parity | BLOCKED_DEPLOYMENT；现有 install 仍旧，且缺本轮新增模块 |
| Windows ROS 构建 | BLOCKED；无 ros2/colcon |
| ESP32-S3 固件构建 | BLOCKED；本轮不触碰 PlatformIO/依赖 |
| C++/Sanitizer | BLOCKED/NOT_RUN |
| 生成 ELF/MAP/BIN | 否；无新的固件 SHA256 |

