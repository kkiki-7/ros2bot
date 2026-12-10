# Nav2 线速度参数链路修复 — 2026-11-19

已修复上位机两层软件覆盖/限幅，Windows 工程与 Ubuntu 实际运行源码已同步。未启动生产域 Nav2 或实车运动，未修改 SLAM 和底盘固件。

## 排查结果

行号对应本次修改后的文件。工程路径以 `E:/ROS2开发/fishbot4wd_v2/` 为根，Ubuntu 生效包为 `/home/kiki/fishbot_ws/src/fishbot_autonomy/`。

| 文件 / 行号 | 参数或路径 | 修改前 | 结论及修复后 |
|---|---|---|---|
| `extra_packages/fishbot_autonomy/config/navigation.yaml:38` | `FollowPath.desired_linear_vel` | 0.25 | 已正确；值未改 |
| `extra_packages/fishbot_autonomy/launch/exploration.launch.py:28` | launch `max_linear_speed` 默认值 | 0.07 | 会覆盖 YAML；改为从 YAML desired_linear_vel 读取，当前 0.25 |
| 同文件 `:32`、`:44` | YAML 后的内联 `FollowPath.desired_linear_vel`；门控 `max_linear_speed` | 同一 launch 参数，默认 0.07，用户可指定 0.15 | 保留显式低速试验兼容；默认从 YAML 读取，两者同源。显式 `max_linear_speed:=0.15` 仍会有意限制两层到 0.15 |
| `extra_packages/fishbot_autonomy/fishbot_autonomy/velocity_gate.py:25` | 门控 `max_linear_speed` 默认 | 0.07 | 改为 0.25，启动器仍会从 YAML 传入 |
| 同文件 `:29`、`:127` | 参数有效范围、`min(max_linear_speed, command.linear.x)` | 参数只允许 <=0.15；输出按参数裁剪 | 原来给门控传0.25会启动失败，并非静默裁成0.15。现在支持 <=0.25；输出继续按上限裁剪 |
| `tools/verify_velocity_gate.py:11` | 测试参数允许范围 | <=0.15 | 仅测试入口约束；改为 <=0.25，并按 0.10 m/s² 延长测试升速等待，未提高生产加速度 |
| `navigation.yaml:26`、`:43` | `xy_goal_tolerance`、`max_linear_decel` | 0.15 m、0.15 m/s² | 不是线速度上限，未改 |
| `velocity_gate.py:26`、`:29`、`:128` | 角速度默认/有效范围/裁剪 | 默认0.25、最多0.30 rad/s | 不构成线速度0.15限幅，未改 |
| `tools/start_autonomy.sh:9` | shell 启动参数 | 原样转发 `"$@"` | 无固定0.15；外部实际传参需运行时确认 |
| `src/fishbot.cpp:762`、`lib/Kinematics/Kinematics.cpp:197` | Twist→mm/s→差速逆解 | 线速度乘1000后逆解 | 未发现0.15 m/s硬编码限幅，不修改底盘 |
| `src/fishbot.cpp:220`、`lib/PidController/PidController.cpp:88` | PID输出限幅 | 配置的PWM上限 | 不是0.15 m/s参数；电池、PID和负载是否能达到250mm/s需真机确认 |
| 项目 launch/YAML/scripts | `velocity_smoother`、`max_velocity`、`min_velocity`、`max_vel_x`、`speed_limit` | 未发现已配置的 smoother 或其他固定线速度上限 | 实际链为 RPP TwistStamped→上位机门控/加速度限制→Twist→运控板。外部启动器、动态speed_limit或未纳入仓库的配置需运行时确认 |

所有 `desired_linear_vel` 可执行配置来源仅为当前 `navigation.yaml` 与 `exploration.launch.py`；其余匹配来自历史审计、日志及备份，不作为运行配置。无独立 velocity_smoother，不引入该节点。差速底盘如果未来使用三维速度数组，通常顺序为 `[vx, vy, wz]`，角速度是索引2。

## 修改与验证

- launch 新增 YAML 默认值读取，支持范围 `(0, 0.25]`；默认无旧0.07覆盖，显式较低速度同步作用于controller与gate。
- 门控只调整默认值及受支持线速度上限。保留只读参数、默认禁用、TwistStamped→Twist桥接、加速度约束、数据/指令超时、障碍包络、禁止倒车、运行时限与多发布者检查。
- 声明 `python3-yaml` 运行依赖。
- 6项真实launch替换/门控参数测试通过；9项障碍几何测试通过；0.25m/s下14项ROS隔离门控测试通过。共29项。
- ROS隔离测试为域91、LOCALHOST；几何测试域93。没有在机器人域发布模拟速度或启用运动。
- Ubuntu install 的 launch、gate、navigation.yaml、package.xml 实指已修改源码，逐项核对SHA一致；无需重建才能读取这些现有符号链接内容。
- SLAM YAML SHA 保持 `9349b12de94675039251a17fba19d30da516c0ded2487f02dd92dac929f1353f`。RPP所有参数值与本次修改前相同，包括 `use_regulated_linear_velocity_scaling: false`；navigation.yaml 仅更新两行说明。

完整diff：`changes.diff`。Windows原文件备份：`backups/speed_chain_20261119_220940/`；Ubuntu：`/home/kiki/fishbot_ws/backups/speed_chain_20261119_221409/`。Ubuntu旧几何测试只有3项，部署时已保留备份并同步Windows较完整的测试及新增0.25包络用例。

## 启动后的验证命令

```bash
source /opt/ros/lyrical/setup.bash
source /home/kiki/fishbot_ws/install/setup.bash
export ROS_DOMAIN_ID=0

ros2 param get /controller_server FollowPath.desired_linear_vel
ros2 param get /fishbot_velocity_gate max_linear_speed
ros2 param get /fishbot_velocity_gate max_angular_speed
ros2 param get /controller_server FollowPath.max_angular_vel
ros2 param get /controller_server FollowPath.use_regulated_linear_velocity_scaling
ros2 param dump /controller_server > controller_server.effective.yaml
ros2 param dump /fishbot_velocity_gate > velocity_gate.effective.yaml
ros2 node list
ros2 topic info /autonomy/cmd_vel_raw --verbose
ros2 topic info /cmd_vel --verbose
ros2 topic info /speed_limit --verbose

# 当前未配置此节点；仅在node list确认其存在时查询：
# ros2 param get /velocity_smoother max_velocity
# ros2 param get /velocity_smoother min_velocity
# ros2 param get /velocity_smoother max_accel
# ros2 param get /velocity_smoother max_decel
```

无显式低速覆盖时，controller与gate应均为0.25；显式指定0.15时应均为0.15。静态修复与隔离软件输出通过不等于底盘已达到0.25m/s或停车性能已验收。本轮未修改底盘驱动，也未更改 SLAM/其他RPP参数。
