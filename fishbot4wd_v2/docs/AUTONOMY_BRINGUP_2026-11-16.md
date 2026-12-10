# 自主探索接入记录（2026-11-16）

## 当前结论

已跑通首轮 **20 秒自主移动建图**，用户明确确认看到了自主移动。Nav2 报告第一个前沿目标到达，第二个目标在到期后取消；里程计最大位移约 0.274 m（未经尺量），地图已知栅格从 1041 增至 2321，地图从 66×168 扩大至 100×174。末尾输出零速度，运动开关关闭。完整房间自主建图尚未验收。

已安装 ROS 2 Lyrical Nav2 1.5.2，新增 `fishbot_autonomy`。现场反馈优先于里程计：早期探索虽有指令和少量编码器变化，用户观察车身未动；随后短直行诊断与最终探索均获得用户现场确认。

用户不再做距离标定验证，沿用 `calib_dx=1.457`。本次运动是通信停车/驱动诊断，不作为尺度标定验收。

## 已完成

- 纸箱从车头前方移至车体左侧，主回波从约 0° 移至约 +25°，核对前后与左右一致；保留 `laser_yaw=0`。杂散变化不能用全角度平均来推断纸箱方位。
- 固件已烧录 500 ms 速度指令超时停车，控制任务独立于通信任务检查；跨核速度快照加临界区，拒绝非有限指令。
- 修正旧 `PidController::reset()` 会清除增益和输出限幅的问题，停车只清状态。C++ 起停回归测试通过。
- 超时停车实测：0.05 m/s 短脉冲，随后 1.8 s 不再发送指令，最终里程计速度为零；编码器位移约 0.0377 m。此数值不等同现场测量。
- 1.2 s 短直行通过正常速度门控：指令到达 0.07 m/s、四轮反馈峰值约 77 mm/s，最终速度零；**用户确认车身前移**。
- 默认禁止运动。`/autonomy/enable_motion` 放行、`/autonomy/explore` 探索均需显式请求；启动 launch 不会自行行走。
- Nav2 控制器/BT 导航器通过 QoS override 使用 best-effort `/odom`，匹配 micro-ROS。
- SLAM `restamp_tf=true` 在重启后生效，修复 map→odom 时间落后导致 FollowPath 中止。仅 `ros2 param set` 不会更新 SLAM 内部缓存，须重启。
- 修正过近的前沿目标：欧氏距离至少 0.35 m，原先曼哈顿路径 0.25 m 的目标可能已接近 0.15 m 到达容差。360° 雷达不要求到点后原地对准前沿中心。
- 显式停止/到期取消的目标不加入失败黑名单。

## 运行结构

`slam_toolbox /map + TF → frontier_explorer → NavigateToPose → Nav2 → /autonomy/cmd_vel_raw (TwistStamped) → velocity_gate → /cmd_vel (Twist) → 运控板`

Nav2 只启动 controller_server、planner_server、bt_navigator 三个 lifecycle 节点。BT 为规划+跟随，没有自动后退/盲转恢复。

门控：速度指令最高 0.07 m/s、0.25 rad/s（不是实测车速保证）；线/角加速度 0.10 m/s²、0.4 rad/s²；扫描/里程计超过 0.4 s 未更新、过期时间戳、TF 缺失/过期、速度指令超过 0.25 s、前方/旋转包络内有障碍均归零。禁倒车，启用时拒绝其他 `/cmd_vel` 发布者。探索器及门控分别执行默认 20 s 上限。

独立 ROS_DOMAIN_ID=91 测试通过 11 项：默认禁用、新指令与限速、指令超时、前障碍、odom 停更、旧 odom 时间戳、scan 停更、TF 停更、禁倒车、显式关闭、时间上限。纯算法 6 个测试通过，雷达连接与分帧 4 个功能回归通过。原仓库 flake8/pep257 模板检查存在大量既有失败，未进行无关格式重写。

## 雷达间歇中断

雷达转动不代表 `/scan` 在线。现场出现板子可 ping、TCP 连接存在但不持续发送数据，曾需重启雷达板。

驱动已改为每 5 ms 有界排空可读 TCP 数据，降低原 1 ms 忙轮询负担；增加每 3 s 字节数、有效包数、收包间隔日志。超时关闭设置 SO_LINGER(1,0) 发 RST，避免只发送数据的 ESP 客户端停在 FIN 超时里。

60 s 静止观察平均 scan 9.84 Hz、odom 19.71 Hz、扫描 TF 检查 561 次全部通过，但扫描最大间隔 **1.66 s**，仍会触发停车。平均频率合格不能视为适合连续自主运动。

初始地图 `min_pass_through` 从 2 改为 1，以减轻稀疏单站扫描的未知孔隙；实时避障和车身障碍间距不变。初始已知栅格从约 559 增至 1041，出现 4 个有效目标，随后成功完成首轮自主移动。房间地图质量仍需后续实测评估，原值已备份。

## 命令

先确保 agent、雷达、description 和 SLAM 正常。虚拟机 `192.168.1.112`，用户 kiki。

```bash
bash ~/fishbot4wd_v2/tools/start_mapping.sh
bash ~/fishbot4wd_v2/tools/start_autonomy.sh  # 默认禁止运动
source /opt/ros/lyrical/setup.bash
source ~/fishbot_ws/install/setup.bash

# 只观察
/usr/bin/python3 ~/fishbot4wd_v2/tools/observe_autonomy.py --seconds 12 --output /tmp/autonomy_check.json

# 仅现场监督且数据稳定时执行：默认探索上限 20 s
/usr/bin/python3 ~/fishbot4wd_v2/tools/observe_autonomy.py --start --seconds 24 --output /tmp/autonomy_trial.json

# 停止探索并关门控
ros2 service call /autonomy/explore std_srvs/srv/SetBool '{data: false}'
ros2 service call /autonomy/enable_motion std_srvs/srv/SetBool '{data: false}'

bash ~/fishbot4wd_v2/tools/save_mapping.sh unique_map_name

# 隔离的 ROS 集成测试，不能用 domain 0
ROS_DOMAIN_ID=91 /usr/bin/python3 ~/fishbot4wd_v2/tools/verify_velocity_gate.py
```

不要重复启动相同 launch；老的 nohup launch 被 TERM 后 Python 子进程可能残留，须按日志中的确切 PID 检查并停止，不能广泛 pkill ROS。

## 备份与证据

虚拟机备份 `~/fishbot_backups/before-autonomy-20261116/`，含原固件、fishbot.cpp、PidController.cpp、slam.yaml、ydlidar_node.py。

现场试验 JSON 位于本目录 `verification/`。早期 `autonomy_trial4_20261116.json` 有 345 条非零指令，但用户未确认运动，不能据此声称已完成自主移动建图。所有已保存地图仍为局部快照。

最终成功记录 `verification/autonomy_success_20261116.json`；地图 `maps/autonomous_first_success_20261116.{pgm,yaml}`，虚拟机在 `~/fishbot_maps/`。最终轮有 343 条非零速度指令、308 帧扫描、570 条 odom；用户回复“看到了自主移动”。不能将这些数据当成完整房间、回环闭合或无人值守验收。
