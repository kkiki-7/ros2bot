# YDLIDAR 驱动审计

## 工作空间与版本证据

- 工作空间：`/home/kiki/ydlidar_ws/`。
- 源码包：`/home/kiki/ydlidar_ws/src/ydlidar_ros2`。
- 可执行文件：`/home/kiki/ydlidar_ws/install/ydlidar/lib/ydlidar/ydlidar_node`。
- `ros2 pkg executables ydlidar`：`ydlidar ydlidar_node`。
- 源码 SHA256：`b00ee9961629d1027c0b83ecf113f0ea792799949764132cab10d4218b902334`。

## 源码行为

当前源码的 `_init_tcp()` 在 `0.0.0.0:8889` 上 `listen(1)`；`_accept_connection()` 记录客户端地址并切换到 TCP；`process_data()` 持续读取、解析 X2K 帧；超过 5 秒无数据会重置连接。

## 参数与输出

| 参数 | 实际值 | 结论 |
|---|---:|---|
| `protocol` | `net` | PASS |
| `socket_port` | `8889` | PASS |
| `laser_type` | `2`（X2K） | PASS |
| `frame_id` | `laser_frame` | PASS |
| `/scan` QoS | RELIABLE publisher | 已观察到真实发布 |

本轮未修改源码、install 或参数文件。
