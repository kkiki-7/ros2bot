# FishBot ROS 2 架构与接口总契约

> 本文档为 `ros2-engineering-team` 全队共享的唯一技术契约。任何跨模块修改前，必须先经 Tech Lead 批准更新本文档，再同步上下游代码。

## 一、物理尺寸与轮廓（依据 `hardware.md` 与 `fishbot.urdf`）

| 参数 | 契约值 | 备注 |
| :--- | :--- | :--- |
| 车体长 × 宽 × 高 | `0.280 m × 0.185 m × 0.150 m` | 底盘矩形包络 |
| 左右轮中心距 | `0.170 m` | 固件参数 `wheel_dist=170.00`，四轮差速 `differential` |
| `base_link` 离地高度 | `0.075 m` | 相对 `base_footprint` (`z=0`) |
| 雷达安装偏移 | `x=-0.090 m, y=0.0, z=+0.145 m`（离地） | 相对 `base_link` 为 `x=-0.090 m, z=+0.070 m`，`yaw=0.0` |
| Nav2 碰撞轮廓 `footprint` | `[[0.14,0.0925],[0.14,-0.0925],[-0.14,-0.0925],[-0.14,0.0925]]` | 另加 `footprint_padding: 0.04` |

## 二、TF2 坐标系树（严禁修改父子层级与静态归属）

```text
map                     <── 动态：仅由 slam_toolbox 或 amcl 发布（禁止设为静态）
 └── odom               <── 动态：由 fishbot_odom_tf_broadcaster 从 /odom 转发（重盖上位机时间戳）
      └── base_footprint
           └── base_link      <── 静态：robot_state_publisher（URDF）
                ├── laser_frame
                └── 四个车轮显示节点
```

## 三、核心话题、服务与 QoS 契约

| 接口 | 类型 | 方向 | QoS / 关键约束 |
| :--- | :--- | :--- | :--- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 上位机 → 运控板 | 自主导航时由 `velocity_gate` 唯一输出，受硬件限幅保护 |
| `/autonomy/cmd_vel_raw` | `geometry_msgs/msg/TwistStamped` | `controller_server` → `velocity_gate` | 通过 `remappings` 从 `cmd_vel` 截胡接入安全门控 |
| `/odom` | `nav_msgs/msg/Odometry` | 运控板 → 上位机 | **`BEST_EFFORT`**（`qos_profile_sensor_data`），~20 Hz |
| `/scan` | `sensor_msgs/msg/LaserScan` | 雷达驱动 → 上位机 | **`BEST_EFFORT`**（`qos_profile_sensor_data`），~10 Hz，`frame_id=laser_frame`，量程 `0.08~8.0 m` |
| `/map` | `nav_msgs/msg/OccupancyGrid` | `slam_toolbox` → 导航/Explorer | `TRANSIENT_LOCAL` + `RELIABLE`，分辨率 `0.05 m/格` |
| `/fishbot_config` | `fishbot_interfaces/srv/FishBotConfig` | 上位机 ↔ 运控板 | 修改板载参数与重启板子 |
| `/autonomy/enable_motion` | `std_srvs/srv/SetBool` | 探索器/用户 → `velocity_gate` | 默认 `false` 锁死；需门控体检 `health_reason==""` 才允许放行 |
| `/autonomy/escape_motion` | `std_srvs/srv/SetBool` | `frontier_explorer` → `velocity_gate` | 仅在 `enabled=true` 且健康无故障时允许触发受控短距直线脱困（`\|vx\| <= 0.08 m/s`, `wz=0`, 最大位移 `0.20 m`, 最长 `3.0 s`, 实时前后激光包络保护；常规 Nav2 导航仍禁止倒车） |
| `/autonomy/explore` | `std_srvs/srv/SetBool` | 启动脚本/用户 → `frontier_explorer` | 触发单轮探索（默认限幅 `0.07 m/s`, `0.25 rad/s`, `20.0 s`） |

## 四、网络端口与环境边界

- **ROS 2 发行版**：Ubuntu 上原生 ROS 2 **Lyrical**（`ROS_DOMAIN_ID=0`）。
- **上位机固定 IP**：`192.168.1.200`（`ens33` 静态配置，网关 `192.168.1.1`；运控板与雷达板目标地址统一指向此地址）。
- **micro-ROS Agent**：Docker 容器 `micro_ros`（镜像 `microros/micro-ros-agent:jazzy`），监听 **`8888/UDP`**。
- **雷达驱动**：原生编译在 `~/ydlidar_ws`，监听 **`8889/TCP`**（严禁在 Lyrical 环境混用旧 humble 容器）。
- **安全速度硬边界**：`velocity_gate` 硬校验 `0 < linear <= 0.25 m/s`、`0 < angular <= 0.65 rad/s`（适配四驱差速原地静摩擦死区）；实车首轮保守测试为 `0.07 m/s` / `0.25 rad/s`，路线 B 提速巡航档为 `0.15 m/s`、`0.55 rad/s`、`60.0 s`。
- **Python 隔离铁律**：运行 ROS 2 脚本必须显式使用 `/usr/bin/python3`，严禁混入 `~/.platformio/penv/bin`。
