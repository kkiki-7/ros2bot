# REAL-HARDWARE-DEBUG-2 总结

- RUN_ID：`real_hardware_debug_2_20261124_195521`
- 时间：2026-11-24 19:55（Asia/Shanghai）
- 目标：恢复并验收 YDLIDAR X2K 网络数据链路
- 总状态：**PARTIAL**

## 结论

雷达链路已恢复：当前 TCP 对端为 `192.168.1.123`，Ubuntu `192.168.1.126` 监听 `8889`；YDLIDAR 驱动 `/fishbot_laser_driver_node` 持续接收数据并发布 `/scan`，观测频率约 11 Hz。样本 `frame_id=laser_frame`，包含有效有限距离值，非全零或全无穷。

TF 尚未恢复。`/tf`、`/tf_static` 均不存在，15 秒诊断中 TF 发布者为空，`odom->base_footprint`、`base_link->laser_frame` 等变换不可查询。因此不得启动 SLAM/Nav2，也不得把雷达 PASS 扩展为 TF 或导航 PASS。

随后在禁动条件下启动既有 `start_description.sh` 并复测：TF 拓扑与时间戳均通过，15 秒内收到 253 条 `/odom`、168 条 `/scan`；`verify_tf.py` 返回退出码 0，`last_scan_stamp_transformable=true`。本阶段当前结果更新为：雷达链路 PASS，TF 链路 PASS，SLAM/Nav2 仍未运行。

## 本轮边界

- 未烧录固件、未修改 ESP32 或雷达板配置。
- 未启动 Nav2、Explorer、velocity_gate、SLAM。
- 未发布 `/cmd_vel`，未调用底盘服务，未执行运动命令。
- 仅启动一个 YDLIDAR 驱动 supervisor，并执行 ROS 只读诊断。
