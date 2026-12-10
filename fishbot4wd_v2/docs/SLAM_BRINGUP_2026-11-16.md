# 雷达恢复与 SLAM 启动

2026-11-16，虚拟机仍为 192.168.1.112；当前运控板为 192.168.1.124、雷达板为 192.168.1.123。板端 DHCP 变化不代表虚拟机地址变化。

## 已部署

- 雷达源码镜像：`extra_packages/ydlidar_ros2`，实际构建位置 `~/ydlidar_ws/src/ydlidar_ros2`。
- 原等待连接回调每次调用都会创建新定时器，长时间后占满单核。改为仅两个固定定时器（数据处理、连接检查）。
- 为 X2K 加入按点数确定长度、校验码检查的有界拆包器。支持 TCP 任意拆分、粘包、载荷包含 AA55、损坏头/校验码后恢复；解析前再次校验长度，限制无圈头时积累的点数。
- 指定实际 X2K 类型，统一解析器 frame/range 参数，TCP EOF、异常或 5 秒无数据后重新等待连接，允许端口复用。
- 新雷达守护脚本只管理自己的子进程，并用 flock 阻止重复实例。
- 用户已安装 `ros-lyrical-slam-toolbox`。新增 `fishbot_bringup` 包，使用真实时间、8 m 量程、5 cm 地图分辨率、差速底盘帧启动异步 SLAM。
- 当前 TF 描述、雷达和 SLAM 均已在后台运行；本轮未发送运动指令。

## 验证证据

4 个回归测试通过：任意 TCP 分块、数据内含包头、损坏帧/大量垃圾数据恢复、有界缓冲，以及连接等待定时器数量/EOF 后再次连接。

最终连续 60 秒观测：

| 项目 | 结果 |
|---|---:|
| /scan | 11.43 Hz |
| /odom | 19.96 Hz |
| /scan 点数 | 718 |
| scan frame | laser_frame |
| SLAM 生命周期 | active |
| 地图消息 | 31 |
| 地图尺寸 | 133 × 261，0.05 m/格 |
| map 到 laser_frame TF | 可查询 |

657 个扫描时间戳可查 odom TF，15 个在 0.4 秒等待后未匹配，存在少量传输/TF 抖动；SLAM 偶发 queue full 丢帧，未完全消除。静止采集的有效地图格数为 512，只是周围局部扫描，不是完成的房间地图。

原始验证：`docs/verification/mapping_20261116.json`。初始快照已通过 map_saver 实测保存于虚拟机 `~/fishbot_maps/startup_snapshot_20261116.pgm` 和 `.yaml`，主机副本在 `maps/`。

## 使用方式（Ubuntu 终端）

当前后台进程已运行，不要重复启动。下次重新启动时依次执行：

```bash
docker start micro_ros
setsid nohup bash ~/start_laser.sh </dev/null > ~/laser_supervisor.log 2>&1 &
setsid nohup bash ~/fishbot4wd_v2/tools/start_description.sh </dev/null > ~/fishbot_description.log 2>&1 &
setsid nohup bash ~/fishbot4wd_v2/tools/start_mapping.sh </dev/null > ~/fishbot_mapping.log 2>&1 &
```

`start_mapping.sh` 默认不重复启动 TF；若直接用完整 launch，可执行：

```bash
source /opt/ros/lyrical/setup.bash
source ~/fishbot_ws/install/setup.bash
ROS_DOMAIN_ID=0 ros2 launch fishbot_bringup mapping.launch.py
```

只有 TF 未运行时才使用完整 launch。agent/雷达不由该 launch 启动。

现场遥控（脚本已准备，但本轮未运行）：

```bash
source /opt/ros/lyrical/setup.bash
ROS_DOMAIN_ID=0 /usr/bin/python3 ~/fishbot4wd_v2/tools/mapping_teleop.py
```

W/S 前后 0.07 m/s，A/D 左右转 0.25 rad/s；按键每次最多运动 0.25 秒，无按键持续发送零速度，空格停，Q 或 Ctrl+C 停车退出。里程计超过 0.5 秒未更新时发送零速度。保持机器人在视线内，先核对前方真实障碍与扫描方向一致，再低速沿房间绕行并回起点。固件尚未实现完整的 cmd_vel 超时看门狗，主机掉电/断网时不能仅依靠键盘脚本保证停车。

走完整个房间后保存：

```bash
bash ~/fishbot4wd_v2/tools/save_mapping.sh room1
```

输出在 `~/fishbot_maps/room1.pgm` 和 `.yaml`。已存在同名地图时脚本拒绝覆盖；未给名称则使用时间戳。

## RViz 限制

`bash ~/fishbot4wd_v2/tools/open_mapping_rviz.sh` 使用本次准备的地图、扫描、模型和 TF 显示配置。虚拟机 Qt Wayland/GLX 窗口错误已通过 xcb 与软件渲染绕过，窗口进程现可保持运行；仍有 `active samplers with a different type refer to the same texture image unit` 地图着色器报错，未确认地图图层实际渲染质量。不能宣称 RViz 视觉验收完成。该问题不影响 /map 发布及地图文件保存。

## 日志与回滚

- `~/laser.log`、`~/laser_supervisor.log`
- `~/fishbot_description.log`、`~/fishbot_mapping.log`、`~/fishbot_mapping_rviz.log`
- 本次激光驱动与旧启动脚本备份：`~/fishbot_backups/lidar-before-20261116/`
- Windows 原始雷达包备份：`E:\ROS2开发\.tmp\lidar-before-20261116\ydlidar_ros2`

Nav2 尚未启动；整间房地图质量、实际扫描方向、动态场景回环仍需现场绕行验证。按用户要求不再做标定复验。
