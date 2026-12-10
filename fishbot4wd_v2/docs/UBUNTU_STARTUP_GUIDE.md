# Ubuntu 启动与操作流程

> **2026-11-17 当前仅静止监测**：小车已上电，Ubuntu 地址与两块板目标地址已更新为 `.126`，减速保护已部署并通过 14 项隔离 ROS 测试，新 SLAM 静止检查通过，RViz 已打开。低障碍盲区和低速真机避障尚未验收，按 [恢复记录](SENSOR_RECOVERY_2026-11-17.md) 及 [碰撞排查入口](COLLISION_2026-11-17.md) 处理后再使用下面的运动启动步骤。

适用：当前 FishBot 四驱差速项目、Ubuntu 26.04、ROS 2 Lyrical。已实测功能为 SLAM 边建图 + Nav2 前沿探索；默认单轮 20 秒。下列流程不会重新标定底盘。

2026-11-17 收工状态及继续入口见 [当日记录](SESSION_2026-11-17.md)。中速长时间运行尚未完成验收，最后因 TF 查询失败而停车，需先修复该问题。

## 0. 判断是否需要冷启动

2026-11-17 收工时，agent、雷达、description、SLAM 保持运行，Nav2、探索器和运动门控已退出。明天先核对现有节点；若未重启虚拟机，可保留 SLAM 地图，经第 5 步检查及待修 TF 问题处理后，再执行第 6 步启动自主程序。不要重复启动相同节点。

```bash
ps -eo pid,args | grep -E 'start_laser.sh|description.launch.py|mapping.launch.py|exploration.launch.py' | grep -v grep
docker ps --filter name=micro_ros
```

以下按虚拟机刚开机的冷启动说明。需要保持运行的命令分别占用一个终端。

## 1. 硬件与地址

机器人电池、电机电源、雷达板开启；雷达板开关在 run。OLED 的 motion=differential 正确。USB 只在配置/烧录时需要；运动时使用电池和 Wi-Fi，不拖数据线。

在 Ubuntu 终端查询：

```bash
hostname -I
```

当前虚拟机局域网地址为 `192.168.1.126`，`172.17.0.1` 为 Docker 地址。运控板目标为虚拟机 UDP 8888，雷达板目标为虚拟机 TCP 8889。虚拟机地址改变时，先更新两块板的目标地址，并重启仍绑定旧地址的 ROS 进程；板子自己的 DHCP 地址变化不代表需要改服务器地址。

全程在平坦、无落差的室内观察运行，留出空间并能及时断电停车。

## 2. 启动 micro-ROS agent（终端 1）

现有容器已经建立：

```bash
docker start micro_ros
docker ps --filter name=micro_ros
```

`micro_ros` 应显示 Up。本项目使用 `microros/micro-ros-agent:jazzy`。只有提示容器不存在时，才执行以下命令创建：

```bash
bash ~/start_agent.sh
```

该脚本会删除并重新创建同名容器，不要每轮探索都运行它。

## 3. 启动雷达（终端 2，保持打开）

```bash
bash ~/start_laser.sh
```

脚本在前台运行并把日志写入 `~/laser.log`。另一个终端查看：

```bash
tail -f ~/laser.log
```

看到 TCP 连接和约 10～12 Hz 的扫描发布。若提示 supervisor already running，使用现有进程，不要重复启动。雷达电机转动不代表扫描话题正常，必须做第 5 步检查。

## 4. 启动 TF 和建图

终端 3，保持打开：

```bash
bash ~/fishbot4wd_v2/tools/start_description.sh
```

终端 4，保持打开：

```bash
bash ~/fishbot4wd_v2/tools/start_mapping.sh
```

两者分别发布 `odom→base_footprint→base_link→laser_frame` 和 `map→odom`。mapping 脚本已指定不重复发布 description。每次启动 mapping 建立新地图；旧地图文件不会自动加载。保存当前地图后再重启 SLAM。

## 5. 静止检查（终端 5）

这个终端以及以后新开的 ROS 操作终端先执行：

```bash
source /opt/ros/lyrical/setup.bash
source ~/fishbot_ws/install/setup.bash
export ROS_DOMAIN_ID=0
```

分别执行，每项观察几秒后 Ctrl+C：

```bash
ros2 topic hz /odom --qos-reliability best_effort
ros2 topic hz /scan --qos-reliability best_effort
```

odom 约 20 Hz，scan 约 10～12 Hz。然后可运行 60 秒、不发送运动指令的联合检查：

```bash
/usr/bin/python3 ~/fishbot4wd_v2/tools/verify_mapping.py
```

查看 `passed`、`slam_state`、`scan_max_gap_s`。`passed=true` 不能单独代表雷达连续稳定；最大间隔超过 0.4 秒仍会触发运动门控停车。若 ROS CLI 无输出或 wait-set 异常，以此 Python 检查结果和驱动日志核对，不要仅凭图中存在话题判断数据正常。

## 6. 启动 Nav2 与探索程序（终端 6，保持打开）

```bash
bash ~/fishbot4wd_v2/tools/start_autonomy.sh
```

等待日志 `Managed nodes are active`。这个命令只启动程序，默认禁止运动。

在已 source 环境的终端 5 查看：

```bash
/usr/bin/python3 ~/fishbot4wd_v2/tools/observe_autonomy.py \
  --seconds 12 \
  --output /tmp/fishbot_ready.json
```

要求 controller_server、planner_server、bt_navigator 均 active；gate 中 enabled=false，health_reason 为空；exploration 的 candidate_count 大于零。启动较慢时待节点全部激活再检查，不能凭启动瞬间的 inactive 判断失败。观察程序不会放行运动。

也可以分别查看持续状态，Ctrl+C 结束查看不影响节点：

```bash
ros2 topic echo /autonomy/gate_status
ros2 topic echo /autonomy/exploration_status
```

## 7. 开始一轮 20 秒自主建图（终端 5）

确认现场准备好后执行，这一步会使机器人移动：

```bash
/usr/bin/python3 ~/fishbot4wd_v2/tools/observe_autonomy.py \
  --start \
  --seconds 24 \
  --output "/tmp/fishbot_explore_$(date +%Y%m%d_%H%M%S).json"
```

它先检查数据和导航状态，再请求探索。真正的运动时间由探索器与门控各自限制为 20 秒；`--seconds 24` 是观察时间，不是 24 秒运动。结束时取消导航并关闭门控。查看 start_response、exploration 中 started/navigating/goal_finished、最后零速度和 disabled，并结合现场实际移动确认结果。

一轮结束后，若数据稳定且现场允许，可以重复同一命令继续扩展当前地图，无需重启 SLAM/Nav2。出现 no_reachable_frontiers 表示当前没有可达的前沿目标，不等于完整房间必然建图完成。没有目标或雷达停更时不要强行放行。

默认指令限幅为 0.07 m/s、0.25 rad/s。启动时可选择中速 0.12 m/s、0.30 rad/s；控制器与运动门控使用相同限幅，运行中不能动态提高门控上限。只修改 observe_autonomy 的 --seconds 不会改变运动上限。

如要安排 10 分钟测试，必须先通过第 5 步传感器检查，尤其 `scan_max_gap_s` 应小于门控 0.4 秒超时且 `scan_tf_failed` 为 0；否则门控会停车，不应开始长时间运行。确认现场全程看护后，在终端 6 启动 `bash ~/fishbot4wd_v2/tools/start_autonomy.sh max_run_seconds:=600`，然后终端 5 执行：

```bash
/usr/bin/python3 ~/fishbot4wd_v2/tools/observe_autonomy.py \
  --start \
  --seconds 604 \
  --output "/tmp/fishbot_explore_10min_$(date +%Y%m%d_%H%M%S).json"
```

只有记录中 `run_started=true` 才表示 10 分钟计时开始；若门控拒绝或探索状态未进入 `started` / `navigating`，脚本会很快退出。以 `/autonomy/exploration_status` 和 `/autonomy/gate_status` 判断实际运行与暂停时间。

### 中速建图 20 分钟

先停止当前探索，再在原终端 6 用 Ctrl+C 结束旧的 autonomy 启动程序，确认旧 Nav2、explorer 和 gate 已退出；保持 description、雷达和 SLAM 运行，以保留当前地图。不能并行启动两套 autonomy。随后在终端 6 执行：

```bash
bash ~/fishbot4wd_v2/tools/start_autonomy.sh \
  max_run_seconds:=1200 \
  max_linear_speed:=0.12 \
  max_angular_speed:=0.30
```

等待节点激活并通过本节前述就绪检查，再在已 source 环境的终端 5 执行：

```bash
/usr/bin/python3 ~/fishbot4wd_v2/tools/observe_autonomy.py \
  --start --seconds 1204 \
  --output "/tmp/fishbot_explore_medium_20min_$(date +%Y%m%d_%H%M%S).json"
```

探索器和门控分别限制本轮最多 1200 秒。观察器每 30 秒输出进度，结束时取消探索并关闭运动。时间包含规划、转向和保护停车，并不代表持续行驶 20 分钟；无法找到可达前沿或关键数据失效时会提前结束，以记录中的 `elapsed_s` 和 `ended_early` 为准。

单个导航目标超过 45 秒时，探索器取消该目标，确认动作结束后将失败目标加入排除列表，再选择其他目标；这不会重置整轮计时。取消后超过 5 秒仍未结束会停车，报告 `goal_cancel_timeout`。中速门控隔离检查和短时真机运行已通过，完整 20 分钟仍未完成。最新实际结果及未解决问题见 `SESSION_2026-11-17.md`；修复 TF 中断前不要将此命令视为已通过长时间验收。

## 8. 显示地图（Ubuntu 桌面另开终端，可选）

RViz 使用点云栅格显示 `/map`，以绕开此虚拟机 OpenGL 下原生 Map 插件的着色器错误。需先在终端 7 启动转换节点：

```bash
source /opt/ros/lyrical/setup.bash
source ~/fishbot_ws/install/setup.bash
export ROS_DOMAIN_ID=0
/usr/bin/python3 ~/fishbot4wd_v2/tools/map_to_cloud.py
```

保持该终端运行，再从 Ubuntu 桌面终端启动 RViz：

```bash
bash ~/fishbot4wd_v2/tools/open_mapping_rviz.sh
```

已配置 Fixed Frame=map，显示 /map_cloud、/scan、RobotModel、TF。启动脚本使用 X11 软件渲染，并设置 `QT_ENABLE_HIGHDPI_SCALING=0`，仅关闭 RViz 的高 DPI 缩放；Ubuntu 桌面可保持 200%，无需改为 100%。2026-11-16 用户确认加此参数后，原先大小不同的两幅画面交替闪烁已消失。关闭 VMware 3D 加速和客户机拉伸本身未解决闪烁，不应单独视为修复。原生 Map 插件暂保持关闭。不要在自主探索运行时同时开遥控工具发送 /cmd_vel。

此虚拟机只有两个 vCPU。启动脚本限制软件渲染为一个线程（`LP_NUM_THREADS=1`），配置在 Global Options 下设置 Frame Rate=5。探索时建议保留普通窗口，避免放大视图造成 CPU 争用。不要用显示画面正常代替传感器检查。

## 9. 保存地图（终端 5）

先停止探索，保留 SLAM 运行：

```bash
ros2 service call /autonomy/explore std_srvs/srv/SetBool '{data: false}'
ros2 service call /autonomy/enable_motion std_srvs/srv/SetBool '{data: false}'
bash ~/fishbot4wd_v2/tools/save_mapping.sh "room_$(date +%Y%m%d_%H%M%S)"
ls -lh ~/fishbot_maps/
```

生成同名 .pgm 和 .yaml 文件；不要只保留其中一个。脚本拒绝覆盖已有地图。首轮已保存的局部地图：

```text
/home/kiki/fishbot_maps/autonomous_first_success_20261116.yaml
/home/kiki/fishbot_maps/autonomous_first_success_20261116.pgm
```

## 10. 停车与关闭

预先准备一个已 source 环境的停止终端。需要立即停车时执行：

```bash
ros2 service call /autonomy/enable_motion std_srvs/srv/SetBool '{data: false}'
ros2 service call /autonomy/explore std_srvs/srv/SetBool '{data: false}'
```

第一条立即关闭运动门控，第二条停止探索并取消目标。网络/终端无法及时响应时使用现场电源停车。

正常关闭：先执行上述停止命令并确认停稳，保存地图，再到终端 6、4、3、2 依次 Ctrl+C，最后 `docker stop micro_ros`。不要先关闭雷达再让机器人继续导航。以前使用 nohup 启动的进程不在这些新终端里，需先按第 0 步核对 PID；不要广泛 pkill 所有 ROS 进程。

## 11. 常见状态与处理

| 现象/状态 | 含义与处理 |
|---|---|
| disabled | 正常的运动关闭状态，第 7 步才启动探索 |
| scan_stale / scan_stamp_stale | 雷达停更或数据过期，先查 ~/laser.log 和雷达板供电/网络；必要时仅重启雷达板并保持 run |
| odom_stale / odom_stamp_stale | 查电机板供电、Wi-Fi、micro_ros 容器和目标 IP |
| map_tf_missing / map_tf_stale | 查 description 和 SLAM、TF 时间；本项目 restamp_tf=true 需重启 SLAM后才生效 |
| command_stale | 控制器尚未发送新指令或目标已结束，结合导航日志判断 |
| obstacle_in_front_envelope / obstacle_in_turn_envelope | 实时障碍包络触发，先核对现场近处障碍 |
| other cmd_vel publishers | 关闭遥控/测试节点等其他速度发布者后再启用 |
| candidate_count=0 | 当前地图没有符合间距要求的可达前沿，不要缩小避障距离强行启动 |
| time_budget_finished | 本轮到达时间上限，正常结束 |

## 12. 已有地图定点导航的边界

本流程运行的是 **在线 SLAM + Nav2**。重新开机加载以前保存的地图、用 AMCL 定位后点击目标导航，是另一种启动模式，目前尚未为此项目部署并完成验证。不能把 `.yaml` 路径直接交给当前 start_autonomy.sh，就当作已经切换到旧地图定位导航。

本项目当前可重复使用的完整路径是：硬件/网络 → agent → 雷达 → TF → SLAM → Nav2 → 静止检查 → 限时自主探索 → 停车 → 保存地图。
