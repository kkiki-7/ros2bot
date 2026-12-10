# 配置与基线核对

## SLAM 配置

| 项目 | Windows 工程 | Ubuntu 活动工作空间 | 状态 |
|---|---|---|---|
| 配置路径 | `extra_packages/fishbot_bringup/config/slam.yaml` | `/home/kiki/fishbot_ws/src/fishbot_bringup/config/slam.yaml` | 对应 |
| SHA256 | `789aa77ae1838d8b20bf1d6f9cb6e6516ab84704256f96f5b27197aecc7ebfe0` | 同左 | 一致 |
| install 路径 | - | `install/fishbot_bringup/share/fishbot_bringup/config/slam.yaml` | 指向 fishbot_ws/src 配置的符号链接 |
| scan_queue_size | 5 | 运行时 5 | 一致 |

同时读取：`minimum_time_interval=0.1`、`transform_timeout=0.3`、`use_sim_time=false`、`scan_topic=/scan`、`map_frame=map`、`odom_frame=odom`、`base_frame=base_footprint`。主窗口前后 SLAM 均为 `active [3]`，PID 14112 未变化。

## 非预期变更核对

- 项目目录没有 `.git` 元数据，`git status` 不可用，不能提供版本控制层面的完整 diff。
- 文件修改时间扫描发现 A/B 修改时间之后，仅 `extra_packages/fishbot_bringup/config/slam.yaml` 更新；这是上一阶段已授权的 `scan_queue_size: 5`。本轮没有修改配置、源码或固件。
- 固件 `src/fishbot.cpp`、`src/main.cpp`、`src/fishbot_config.cpp` 的修改时间早于本轮；PlatformIO 输出目录没有发现本轮新建/更新的 BIN。
- 本报告不把这些文件时间检查描述成 Git 级别的完整变更证明。
