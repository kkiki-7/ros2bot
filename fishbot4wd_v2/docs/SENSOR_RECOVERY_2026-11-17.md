# 2026-11-17 上电恢复与 RViz 监测

本记录更新碰撞排查中的网络、部署及运行状态；碰撞后的低障碍盲区限制仍适用，尚未恢复实际运动。

## 已完成

- Ubuntu 当前地址为 `192.168.1.126`，SSH 可用。Windows 连接时以旧 `.112` 的已知主机密钥核验成功：`ssh -o StrictHostKeyChecking=yes -o HostKeyAlias=192.168.1.112 kiki@192.168.1.126`。
- 通过 USB 分别先读配置，再将运控板 `udpserver_ip` 与雷达板 `server_ip` 从 `.112` 改为 `.126`，均读回确认；端口分别保持 UDP 8888、TCP 8889。未修改标定、PID、轮距。雷达板已切回 run，用户已重启整车。
- micro-ROS agent 已重启；旧进程存在 UDP 8888 bind error，重启后新会话建立。运控板重启后实际 `/odom` 与四轮速度均恢复约 20 Hz，静止四轮反馈为零。板子的 DHCP 地址会变，应按实际会话和 OLED 核对。
- IP 变化后，原雷达、description、地图转点云进程仍绑定旧地址；已退出对应旧进程并启动新进程，未同时运行重复实例。
- 旧 SLAM 无法在新接口提供地图；车身此前已搬动、里程计已重置，因此重新启动 SLAM，为当前位置建立新地图。旧的 `maps/endofday_20261117/` 和 VM `~/fishbot_maps/endofday_20261117_001017.*` 保留。没有把旧地图当作已完成续建定位，也未声称退出前的新位姿图已保存。
- 减速保护修复已同步到 VM 工程与 `~/fishbot_ws/src/fishbot_autonomy`；两份 `velocity_gate.py` 和 `safety.py` 哈希一致。隔离域 `ROS_DOMAIN_ID=91` 的 **14 项**检查通过，包含直行/旋转减速遇障碍。此前汇报的 12 项来自旧测试脚本，不能作为新增两项的验证证据；新报告见 `verification/gate_braking_ros_20261117.json`。
- 用户要求打开 RViz2：已通过当前 Ubuntu 桌面 DISPLAY/XAUTHORITY 启动。使用 `tools/open_mapping_rviz.sh`，保持 xcb、llvmpipe、`LP_NUM_THREADS=1` 和 `QT_ENABLE_HIGHDPI_SCALING=0`。采用 `/map_cloud` 显示地图、`/scan` 显示雷达、RobotModel 与 TF；原生 Map 插件保持关闭。已确认桌面窗口存在，RViz 订阅对应话题并收到持续地图/扫描；尚无本轮用户目视反馈。

## 静止检查结果

新 SLAM 启动前的一轮检查发现无地图、雷达最大间隔约 1.17 秒，因此没有启动运动。重启并恢复后的 60 秒报告：

| 指标 | 结果 |
| --- | --- |
| `/scan` | 11.09 Hz，646 帧 |
| `/odom` | 20.00 Hz |
| 扫描时间对应 TF | 641 次成功，0 次失败 |
| 最大扫描接收间隔 | 0.174 秒 |
| 最大扫描时间戳延迟 | 0.051 秒 |
| SLAM 生命周期 | active |
| 地图发布 | 30 条 |
| 当前初始地图 | 178×246，0.05 m/格，1253 个已知格 |

报告见 `verification/static_recovery_20261117.json`。这只是静止初始地图，不代表完整房间或长时间导航验收。

RViz 启动后另行观察约 6 秒，收到 4 条地图、3 条地图点云、67 条扫描；地图点云有 1253 点，RViz 已订阅 `/map_cloud` 与 `/scan`。启动日志出现一次 TF 向未来外推约 80 ms 的错误，尚未验证运动时表现，不能称 TF 的全部历史问题已解决。

## 当前边界与下一步

- 本轮未发布非零运动命令，没有探索器、Nav2 控制器或速度门控运行；最后查询 `/cmd_vel` 发布者为空。
- 雷达二维平面仍可能看不到椅子近地底座/横杆。用户暂不增加超声波；运动前仍需确认路线中的低障碍已清除，并有人观察，先做低速短程验证。
- 中速长时间自主探索、搬动后旧位姿图续建、碰撞原因最终验收仍未完成。沿用 `calib_dx=1.457`，不重做用户取消的标定验证。
- 新日志：`~/fishbot_mapping_recovery_20261117.log`、`~/fishbot_rviz_recovery_20261117.log`、`~/fishbot_map_cloud_recovery_20261117.log`；雷达仍在 `~/laser.log`。
- 本轮 VM 备份：`~/fishbot4wd_v2/backups/sensor_recovery_20261117_191951/`、`~/fishbot4wd_v2/backups/slam_recovery_20261117_193742/`。碰撞证据已在主机 `docs/verification/collision_evidence_20261117.tgz` 保存。
