# `ROS2开发` 团队实时看板（BOARD）

> 最后更新：2026-12-17（Wave 1 树莓派侧回归与 P0-4 防除零固件烧录后 L3 全部通过；上位机为树莓派 4B Ubuntu 26.04 arm64 + Lyrical，当前地址 `192.168.1.122`，另挂 `192.168.1.200` 供板卡连接；VM 只做离线开发，与 Pi 不能同时开）

## 一、环境快照

| 项目 | 当前记录 | 说明 |
| :--- | :--- | :--- |
| Windows 代码镜像 | `E:\ROS2开发\fishbot4wd_v2\` | 主机侧编辑区 |
| Ubuntu 虚拟机路径 | `E:\虚拟机\Ubuntu 64 位.vmx` | 固定静态 IP **`192.168.1.200/24`**（网关 `192.168.1.1`）；内存 `5.2Gi`、`4` 核 CPU |
| 板卡目标上位机 IP | **`192.168.50.200`**（2026-12-10 起，Wi-Fi `TP-LINK_5B0F` 2.4G；运控板 `.50.117`、雷达板 `.50.175`）；旧网络 `CJ_taiku` 时为 `192.168.1.200` | **运控板（`192.168.1.119 -> 192.168.1.200:8888`）与雷达板（`192.168.1.116 -> 192.168.1.200:8889`）均已无线接入并并发推流**；`micro_ros`、雷达、`slam_toolbox`、RViz2、Nav2 全栈在线运行 |
| `~/ydlidar_ws` 状态 | 已恢复并原生编译 | 由 `ros2-devops-vm` 从主机 `extra_packages/ydlidar_ros2` 同步编译 |

## 二、团队文件所有权锁定表

| 成员 | 管辖路径 | 当前锁定状态 |
| :--- | :--- | :--- |
| `ros2-embedded-hw` | `fishbot4wd_v2/src/`, `lib/`, `extra_packages/ydlidar_ros2/`, `hardware.md` | 空闲 |
| `ros2-perception-tf` | `extra_packages/fishbot_description/`, `extra_packages/fishbot_bringup/` | 空闲 |
| `ros2-nav-control` | `extra_packages/fishbot_interfaces/`, `extra_packages/fishbot_autonomy/`, `fishbot_motion/` | 空闲 |
| `ros2-devops-vm` | VM 同步、编译、Docker、守护进程与 RViz2 | 空闲 |
| `ros2-qa-safety` | L1~L3 评审与体检（只读业务代码） | 空闲 |

## 三、已完成里程碑（近期）

- [x] **离线全栈验证**：TF2 静态/动态链、`slam_toolbox` 建图、Nav2 `active [3]` 与安全门控全部验证通过。
- [x] **真车静止双链路打通**：`/odom` 实测 `20.01 Hz`，恢复原生 `ydlidar_ws` 后 `/scan` 实测 `10.71 Hz`（717 点/帧）。
- [x] **真车建图与手推体检**：RViz2（XCB 后端）成功显示真实房间 `/map`（`123×145`, `0.050 m/格`），手推方向与点云贴合正常。
- [x] **Nav2 起飞前门控拦截验证**：三大节点 `active [3]`、`gate_status` `health_reason=""`；因车位近障（`0.342 m`）导致 `candidate_count=0`，安全门禁按规范暂缓放行。

- [x] **开机一体化联调与 L3 体检（2026-12-07 15:09）**：`ros2-devops-vm` 验证 P0 内存/CPU 调优已生效并拉起 `micro_ros`、`ydlidar_node`、`mapping.launch.py` 与 XCB `rviz2`；`ros2-qa-safety` 核验 `slam_toolbox: active [3]` 及 `/tf_static` 正常，因缺 `.126` 辅助 IP 且小车未上电（`/odom`、`/scan`、`/map` 均为 `0` 帧），门禁判定 **`NO-GO`**。
- [x] **Sprint 1（M1/M2）全栈复核与权限检查（2026-12-07 17:59）**：`ros2-devops-vm` 核实底层栈已持续稳定运行近 3 小时，非交互 SSH 需 `sudo` 密码故未越权自动挂载 `.126`，且 `192.168.1.128` 仍不可达，按安全规则暂缓拉起 Nav2；`ros2-qa-safety` 通过 `tf2_ros.Buffer` 复验静态 TF（`base_footprint->base_link z=0.075m`、`base_link->laser_frame x=-0.090m,z=0.070m`）与 `slam_toolbox: active [3]` 均 PASS，实车数据流 0 帧，维持 **`NO-GO`**。
- [x] **Sprint 1 M2 `.126` 挂载后复检（2026-12-07 18:04）**：`ros2-devops-vm` 确认 `ens33` 已挂载 `192.168.1.126/24` 并重启 `micro_ros`，但仍无新会话且 `8889/TCP` 无 `ESTAB` 连接；`ip neigh` 暴露 `.126` 存在外部 MAC `4e:45:29:0a:44:d6`、`192.168.1.128 FAILED` 与 `.122` 设备。`ros2-qa-safety` 复测 6.033s 仍为 `/odom` 0、`/scan` 0、`/map` 0，维持 **`NO-GO`**，待核对板卡 OLED 屏幕当前 IP/目标 IP 与消除局域网 IP 冲突。
- [x] **Sprint 1 M2 根因确诊（2026-12-07 18:11）**：从用户 OLED 实拍图确认运控板 IP 为 `192.168.1.119`、雷达板 IP 为 `192.168.1.118`（两者 `sip`/`s_ip` 均指向 `192.168.1.126`）。`ros2-devops-vm` 双源 Ping 实测：`192.168.1.123` ping `.119`/`.118` 均为 0% 丢包，而辅助 IP `192.168.1.126` ping `.119`/`.118` 均为 100% 丢包，100% 确诊为 Wi-Fi 桥接下 `.126` 辅助 IP 不通所致。
- [x] **VM 固定 IP `.200` 与主控板改配验收（2026-12-07 21:47）**：VM `ens33` 已切换至固定主 IP `192.168.1.200/24`；通过 `/dev/ttyUSB0` 读取主控板（注：板内当前 `$calib_dx=1.46`）并将 `$udpserver_ip` 改为 `192.168.1.200`、重启后无线验收 `/odom` 收到 31 帧（`17.63 Hz`，`odom -> base_footprint`）、`/fishbot_config` 服务在线。
- [x] **雷达板串口改配 `.200` 验收（2026-12-07 22:51）**：雷达板切入 `FLASH` 档后经 `/dev/ttyUSB0` 读出原配置 `$server_ip=192.168.1.126`（`tcp:8889`），写入 `$server_ip=192.168.1.200` 返回 `$result=ok`，二次回读确认 `$server_ip=192.168.1.200` 并执行 `$command=restart` 完成重启。
- [x] **双流恢复与 Nav2 L3 静止全栈体检（2026-12-07 23:01）**：运控板（`.119`）与雷达板（`.129`）在 `RUN` 档上电并发接入 `.200`。Stage 1 测得 `/odom` `126` 帧（`20.0 Hz`）、`/scan` `83` 帧（`10.31 Hz`，有效点 `236/718`）、`/map` `1018` known / `132` occupied、`slam_toolbox` `active`、`map->laser_frame=[-0.0899, 0.0, 0.145]` 无 TF 报错；Stage 2 拉起低速安全版 `exploration.launch.py`（`0.07 m/s`, `0.25 rad/s`, `20.0 s`）并观测 12s，`controller_server`/`planner_server`/`bt_navigator` 均 `active`、`scan_count=137`、`odom_count=278`、`nonzero_command_count=0`、`gate` 健康（`enabled=false`, `health_reason=""`, `fault_reason=""`），但 `frontier_explorer.candidate_count=0`（`next_goal=null`），门禁按规范维持 **`NO-GO`**。
- [x] **2026-12-08 开机复核与前沿空间几何确诊（13:34）**：VM 从挂起恢复，雷达板以 `192.168.1.116` 重连 `8889/TCP`，Stage 1 测得 `/odom` `156` 帧（`19.72 Hz`）、`/scan` `75` 帧（`10.23 Hz`，有效点 `264/712`）、`slam_toolbox: active`、TF 正常；Stage 2 12s L3 测得 `controller_server`/`planner_server`/`bt_navigator` 全 `active`、`scan_count=141`、`odom_count=281`、`nonzero_command_count=0`、`gate` 全绿（`enabled=false`, `health_reason=""`, `fault_reason=""`）、`candidate_count=0`。`diag_frontier_space.py` 确诊根因：**当前最近激光障碍仅 `min_scan_range_m=0.172 m`**，触发 `0.235 m` 障碍膨胀包裹，导致 `robot_in_safe=false`（`nearest_safe_dist_m=0.05 m`）、全图有效安全区仅 `safe_count=35` 格，无法满足 `>= 0.35 m` 有效位移前沿目标条件，门禁维持 **`NO-GO`**。
- [x] **2026-12-08 清图重启与 L3 静止体检全项 PASS（13:39）**：用户挪车至开阔地面后，重启 `mapping.launch.py` 与低速安全版 `exploration.launch.py`（`0.07 m/s`, `0.25 rad/s`, `20.0 s`）。12s L3 测得三大节点全 `active`、`scan_count=167`、`odom_count=297`、`nonzero_command_count=0`、`last_gate`（`enabled=false`, `health_reason=""`, `fault_reason=""`）、`/map`（`166×105`, `known=2974`, `occupied=260`）；`diag_frontier_space.py` 实测 `min_scan_range_m=1.3628 m`、`safe_count=648` 格、`robot_in_safe=true`、**`frontier_goal_count=1`**（`x=0.161, y=-0.465, path_distance=0.6 m, frontier_cells=1203`）。L3 全部通过，**等待 L4 人工放行确认**。
- [x] **2026-12-08 首轮 L4 20s 低速自主探索完成（13:44）**：用户确认安全放行后运行 `observe_autonomy.py --start --seconds 20 --max-run-seconds 20.0`，完整跑满 `20.001 s`（`termination_reason=observer_duration_finished`，零故障码、`status_errors=[]`）。期间状态机正常流转 `started -> selecting_frontiers -> navigating -> stopped_by_user -> goal_finished -> ready_disabled`；发送 `505` 条控制指令（其中 `360` 条非零指令），实测 `max_abs_vx=0.0 m/s`、`max_abs_wz=0.0675 rad/s`（严格在 `0.07 m/s` / `0.25 rad/s` 限幅内），`maximum_odom_displacement_m=0.0006 m`，`/map` 保持 `2974` known / `260` occupied；结束后门控已安全重锁（`enabled=false, stop_reason=disabled, vx=0.0, wz=0.0`）。
- [x] **2026-12-08 加速度死锁确诊、单变量修复与 L3 复检 PASS（13:55）**：离线分析 `/tmp/l4_run1_report.json` 确诊：`velocity_gate` 连续 18s 畅通（`command_stale` 仅启动初 1 次），但 `controller_server` 因 `max_angular_accel(0.4) / controller_frequency(15.0) = 0.0267 rad/s` 形成“读 `/odom=0` ➔ 单步限幅 `0.0267 rad/s` ➔ 推不动轮子”死锁（`345/400` 帧卡在 `-0.0267`）。按方案 A 仅将 `navigation.yaml` `max_angular_accel` 改为 `4.0`，同步至 VM 用 `--base-paths src` 编译通过（`1.81s`）并重启导航栈；12s L3 复检三大节点全 `active`、`scan=180`、`odom=319`、`nonzero_command_count=0`、`min_scan_range_m=1.3657 m`、`safe_count=648`、`robot_in_safe=true`、`frontier_goal_count=1`（`x=0.361, y=0.235`），**L3 全项 PASS，待用户放行第二轮探索**。
- [x] **2026-12-08 第二轮 L4 20s 低速探索战报（13:58）**：用户确认安全放行后跑满 `20.006 s`（`termination_reason=observer_duration_finished`，`status_errors=[]`）。`max_angular_accel=4.0` 成功解除加速度死锁：`/cmd_vel` 最高角速度达 **`0.25 rad/s`**（首轮 `0.0675`）、线速度达 **`0.025 m/s`**（首轮 `0.0`），`/odom` 实测 `odom_max_abs_vx=0.0688 m/s`、`odom_max_abs_wz=0.5559 rad/s`（轮子已真实转动）。运行中 `velocity_gate` 触发 `11` 次 **`obstacle_in_turn_envelope`** 保护（`recovery_attempts=2`, `recovery_reason=obstacle_persistent`），自动执行了两次 `recovery_holding -> recovery_cancelling -> recovery_reselected` 恢复重选，最终位移 `0.0042 m`、`/map` 保持 `2974` known / `260` occupied；结束后门控安全重锁（`enabled=false, stop_reason=disabled, vx=0.0, wz=0.0`）。
- [x] **2026-12-08 线缆压平消除自遮挡与第三轮 20s 探索圆满成功（14:13）**：只读探针 `inspect_turn_envelope.py` 定位到车体右前上方 `(x=0.043, y=-0.062, dist_base=0.0751 m)` 自身线缆遮挡（`36/39` 帧告警）；用户物理压平线束后复测 `48` 帧降至 **`0/48`**（`0.30 m` 内零噪点）。随后第三轮 L4 20s 探索完整跑满 `20.015 s`（零故障、`recovery_attempts=0`、`obstacle_in_turn_envelope=0`），`/cmd_vel` 严格达标（`vx=0.07 m/s`, `wz=0.25 rad/s`），实车位移 **`0.2215 m`**，`/map` 由 `166×105`（`2974` known / `260` occupied）大幅扩展至 **`176×173`（`8421` known / `638` occupied，+183%）**，结束后门控已安全重锁（`enabled=false`）。
- [x] **2026-12-08 60 秒长程自主探索圆满完成（14:20）**：保留 `8421` 格地图并将 `max_run_seconds` 调为 `60.0 s` 后通过 L3 预检（`23` 个候选前沿）与 L4 放行，完整跑满 **`60.02 s`**（`scan=731`, `odom=1287`, `nonzero_command=1099`, `status_errors=[]`）。全程 `obstacle_in_turn_envelope=0`、`obstacle_in_front_envelope=0`，`/cmd_vel` 严格限幅在 `0.07 m/s` / `0.25 rad/s`（截断原始 `raw_max_abs_wz=0.4361`），实现多前沿接力与 `2` 次失败恢复重选，最大位移 **`0.9357 m`**，`/map` 由 `8421` 格进一步扩至 **`186×181`（`14615` known / `1501` occupied，+73.6%）**，结束后门控安全重锁（`enabled=false`），当前仍余 `22` 个待探前沿。
- [x] **2026-12-08 第 5 轮 60s 探索与精准地图落盘交付（14:25）**：第 5 轮跑满 `60.005 s`（`scan=740`, `odom=1300`, `cmd_max=0.07/0.25`, 位移 `0.0855 m`, 门控重锁 `enabled=false`），随后通过 `map_saver_cli` 保存为 `room_20261208_142437`（`186×181 @ 0.05 m/格`，`9.30 m × 9.05 m`，`known=14615` 格 / `36.54 m²`，`free=13114` 格 / `32.79 m²`，`occupied=1501` 格），并同步至主机 `E:\ROS2开发\maps\` 生成 `4×` PNG 预览图。
- [x] **2026-12-08 路线 B 提速编译 L3 预检与实时地图遥控上位机上线（14:34）**：更新契约与 `velocity_gate.py` 角速度硬边界至 `0.65 rad/s`、`navigation.yaml` `rotate_to_heading_min_angle=1.0`，VM 编译通过（`0.96s`）并重启提速版 `exploration.launch.py`（`0.15 m/s`, `0.55 rad/s`, `60.0 s`）；8s L3 预检全 `active`、`nonzero_command_count=0`、`frontier_goal_count=22`（等待 L4 放行）。同时编写并部署 `fishbot_web_console.py`（`http://192.168.1.200:8080`，零依赖 HTTP+ROS2 桥接，`0.4 s` 遥控看门狗），已在侧边栏内置浏览器验证渲染成功（`186×181` 实时地图+红点云+遥控面板，默认 `🔒 锁定观图`）。
- [x] **2026-12-08 遥控扩图 23,517 格保存交付与路线 B 断流安全拦截（15:08）**：修复 `fishbot_web_console.py` 为仅在 `teleop` 模式动态创建 `/cmd_vel` 发布者后，用户侧边栏遥控已将地图扩展至 **`297×181`（`23,517` known / `58.79 m²`、`free=21,522` / `53.81 m²`、`occupied=1,995`）** 并成功存盘为 `room_20261208_150744`（回传主机 `E:\ROS2开发\maps\` 生成 `1188×724` 预览图）。第 6 轮尝试启动路线 B 60s 时，被预检门禁安全拦截（`odom_count=24 < 30`, `health_reason="map_tf_stale"`, `nonzero_command_count=0`），随后 `/api/live` 实测 `odom_hz=0.0`、`scan_hz=0.0` 且上位机仍为 `teleop` 态，门禁维持 **`NO-GO`** 待用户核查供电/电池并切回 `🔒 锁定观图`。
- [x] **2026-12-08 小车重启供电恢复与 L3 复检（19:49）**：小车重新开机后，`/odom` 恢复满血 **`20.03 Hz`**（`188` 帧/8s）、`/scan` `101` 帧、Web 上位机处于 `locked`（`cmd_vel_publishers=["fishbot_velocity_gate"]`）、Nav2 三大节点全 `active`、`health_reason=""`、`nonzero_command_count=0`。但因重定位落于旧 `23,517` 格地图的 `0.255 m` 障碍膨胀区外沿（`robot_in_safe=false`, `nearest_safe_dist_m=0.255 m`, `frontier_goal_count=0`），按规范维持 **`NO-GO`**，待用户选择清空旧图重开或挪车进安全区。
- [x] **2026-12-08 挪车进安全区 L3 复测全项 PASS（19:54）**：小车移入安全区并确认上位机 `locked` 后复测：`/odom` **`20.18 Hz`**、`/scan` **`11.16 Hz`**（`265/718` 有效点）、`slam_toolbox` `active`、Nav2 三大节点全 `active`、`cmd_vel_publishers=["fishbot_velocity_gate"]`、`health_reason=""`、`nonzero_command_count=0`；`/map` 已扩至 `297×181`（`25,266` known / `2,369` occupied），`robot_in_safe=true`、`safe_count=8,718`、**`frontier_goal_count=11`**（最近目标路径 `3.05 m`）。**L3 全项 PASS，申请 L4 放行 60 秒提速探索**。
- [x] **2026-12-08 路线 B 提速探索实战收官与 70.39 m² 地图交付（19:57）**：`0.15 m/s` / `0.55 rad/s` 提速档成功放行，仅用 **`17.254 s`** 即跑完剩余可达前沿（`termination_reason="no_reachable_frontiers"`, `status_errors=[]`）。实测 `/cmd_vel` 严格限幅在 **`0.15 m/s` / `0.55 rad/s`**（截断原始 `raw_max_abs_wz=1.083`），轮端实测达 `0.255 m/s` / `0.8441 rad/s`，位移 **`0.3048 m`**；`/map` 由 `297×181`（`25,266` 格）扩至 **`297×203`（`28,155` known / `2,721` occupied，+2,889 格）**，结束后门控安全重锁（`enabled=false`）。随后存盘 `room_20261208_195712`（`14.85 m × 10.15 m`，`70.39 m²`，自由区 `63.59 m²`）并同步至主机 `E:\ROS2开发\maps\` 生成 `1188×812` PNG 预览图。
- [x] **2026-12-08 防重影 slam.yaml 优化、清图重开与 15 分钟栈 L3 PASS（20:02）**：审阅 `room_20261208_195712_preview.png` 确诊乱图根因为多次断电未清图导致 3~4 层重影叠加及四驱转弯打滑。已调整 `slam.yaml`（`minimum_travel=0.08`, `variance_penalty=0.3`, `coarse_search_angle_offset=0.70`）并编译 `fishbot_bringup`（`1.74s`），清空旧图重开 `mapping` 与 **15 分钟（`900.0 s`）稳健版** `exploration`（`0.12 m/s`, `0.38 rad/s`）。8s L3 测得三大节点全 `active`、`scan=138`、`odom=242`、`nonzero_command_count=0`、新图 `147×179`（`2,677` known / `246` occupied）、`min_scan=0.882 m`、`robot_in_safe=true`、`frontier_goal_count=1`（`1,099` 格大前沿），**L3 全项 PASS，申请 L4 放行 15 分钟探索**。
- [x] **2026-12-08 15 分钟防重影自主探索（34.854s 阶段性收敛与清晰地图保存，20:07）**：`0.12 m/s` / `0.38 rad/s` 下顺利跑出 **`1.1214 m` 位移**（`scan=456`, `odom=774`, `cmd_max=0.12/0.38`），将干净新图从 `2,677` 格扩至 **`153×187`（`12,803` known / `32.01 m²`、`free=11,787` / `29.47 m²`、`occupied=1,016`）**；第 `34.854 s` 因累计 `9` 次 `obstacle_in_turn_envelope` 触发 `3` 次恢复上限（`recovery_attempts_exhausted`）自动保护停靠并重锁门控（`enabled=false`），仍余 `27` 个候选前沿。已保存 `room_clean_20261208_200706` 并回传主机生成 `612×748` 清晰预览图。

- [x] **2026-12-08 方案 1 自主探索不中断加固落地与 L1~L3 验收 PASS（20:55）**：为解决 15 分钟自主探索中途早停问题，按方案 1 修改主机 `safety.py`（过滤 `|x|<=0.145, |y|<=0.095` 底盘自遮挡点，并将旋转/前向包络从单点 `any(...)` 升级为 `>= 2` 个外部点）与 `frontier_explorer.py`（`max_recovery_attempts` 默认提至 `8`、允许 `0..20` 且在目标成功或位移 `>= 0.30 m` 时清零；黑名单增加 `90.0 s` TTL；无前沿时先清空黑名单并间隔 `2.0 s` 重试最多 `3` 次），同步更新 `test_safety.py`、`test_explorer_recovery.py`、`verify_exploration_recovery.py`。同步至 VM 用 `--base-paths src` 编译通过（`1.17s`）：**L1** `pytest` **`53 passed, 9 subtests passed`**；**L2** `verify_exploration_recovery.py` **`passed=true`**（8 项全过）；重启 `exploration.launch.py`（`0.12 m/s, 0.38 rad/s, 900.0 s`）后 **L3** 8s 只读体检确认 `max_recovery_attempts=8`、`/cmd_vel` 唯一发布者 `fishbot_velocity_gate`、门控全绿（`enabled=false, health_reason="", fault_reason="", nonzero=0`），当前地图保持 `153×187`（`12,803` known）、`min_scan_range_m=0.257 m`、`frontier_goal_count=27`，**等待 L4 人工确认放行**。

- [x] **2026-12-08 方案 1 首次 15 分钟放行实测与近障死锁定位（21:06）**：在 `0.12 m/s / 0.38 rad/s / 900.0 s` 下放行，首次因 DDS 预热前 4s 差帧触发安全自检拦截；预热后正式跑出 `50.399 s`（`scan=624, odom=1084`），连续 8 次选新目标均因 `obstacle_in_turn_envelope`（`35` 次）原地锁住未移动（`nonzero=0`, `displacement=0.0 m`），触发 `recovery_attempts_exhausted` 安全停靠并重锁门控（`enabled=false`）。随后只读探针 `probe_turn_pts.py` 精确定位根因：**小车正右侧 `x≈+0.04 m, y≈-0.225 m` 存在 `4` 个真实激光点（距车心 `0.226~0.232 m < 0.235 m` 旋转安全圆）**，在无倒车脱困机制下无法通过纯换向脱离该贴墙/近障位置。已存盘 [room_scheme1_20261208_210543_preview.png](file:///e:/ROS2开发/maps/room_scheme1_20261208_210543_preview.png)。

- [x] **2026-12-08 方案 2 受控短距直线/倒车脱困落地与 L1~L3 验收 PASS（21:11）**：更新契约新增 `/autonomy/escape_motion`（`std_srvs/srv/SetBool`），在 `safety.py` 新增 `rear_obstacle_reason` 与 `escape_direction`（常规导航仍严格保持 `reverse_disabled`），在 `velocity_gate.py` 实现受控直线脱困状态机（`wz=0.0`, `|vx|<=0.08 m/s`, 最大位移 `0.20 m`, 最长 `3.0 s`, 20 Hz 前后激光包络把关），在 `frontier_explorer.py` 对 `obstacle_in_turn_envelope` 或 `recovery_attempts>=2` 的持久化阻塞自动调用 `/autonomy/escape_motion` 脱困后再重选前沿。VM 编译成功（`1.12s`）：**L1** `pytest` **`59 passed, 9 subtests passed`**；**L2** `verify_exploration_recovery.py` **`passed=true`**；重启 `exploration.launch.py`（`0.12 m/s, 0.38 rad/s, 900.0 s`）后 **L3** 8s 只读体检确认 `/autonomy/escape_motion` 在线、`/cmd_vel` 唯一发布者 `fishbot_velocity_gate`、门控全绿（`enabled=false, escaping=false, health_reason="", fault_reason="", scan=140, odom=241, displacement=0.0`），且只读探针确认当前车位 **`escape_direction=-1`（后方完全畅通可安全倒车脱困）**，**等待 L4 人工放行**。

- [x] **2026-12-08 方案 2 自主脱困探索实战圆满收官与完整地图交付（21:14）**：在不挪车的情况下直接放行 L4（`0.12 m/s / 0.38 rad/s / 900.0 s`），小车自动检测到原地旋转包络卡死后触发 `/autonomy/escape_motion`（`recovery_escaping -> recovery_escaped`），**受控安全倒车脱困并恢复接力探索**！全程运行 **`94.257 s`**（`scan=1147, odom=1977, nonzero_command_count=1231, displacement=0.4918 m, status_errors=[]`），历经 `3` 次无前沿重试确认全部可达前沿已探完后自然收敛（`termination_reason="no_reachable_frontiers"`, `frontier_goal_count=0`），将无重影地图从 `153×187`（`12,803` known）大幅扩展至 **`207×201`（`21,343` known / `2,130` occupied，+66.7%，覆盖 `53.36 m²`）**，结束后门控安全重锁（`enabled=false, escaping=false, vx=0.0, wz=0.0`）。已存盘并生成 [room_scheme2_20261208_211442_preview.png](file:///e:/ROS2开发/maps/room_scheme2_20261208_211442_preview.png)。

- [x] **2026-12-08 防画歪（SLAM 抗打滑）+ 止停优化与清图 L3 PASS（21:21）**：确诊上轮斜墙/散射与 `0.2121 m > 0.20 m` 早停同源，调整 `slam.yaml`（`map_update_interval=1.0, minimum_travel_distance=0.05, minimum_travel_heading=0.04, angle_variance_penalty=0.05, coarse_search_angle_offset=0.85, minimum_angle_penalty=0.5, min_pass_through=2`），将 `frontiers.py` 最近安全区回溯上限从 `0.20 m` 放宽至 `0.35 m` 并补齐单测。VM 编译 `fishbot_bringup` + `fishbot_autonomy`（`2.08s`）：**L1** **`60 passed, 9 subtests passed`**；**L2** `passed=true`。清图重启 `mapping.launch.py` 与低打滑版 `exploration.launch.py`（`0.12 m/s, 0.25 rad/s, 900.0 s`）后，**L3** 8s 体检全绿：`scan=104`, `odom=185`, `max_angular_speed=0.25`, `enabled=false, escaping=false, health_reason="", fault_reason=""`、新图 `134×167`（`713` known / `50` occupied）、`min_scan=0.565 m`、`robot_in_safe=true`、`frontier_goal_count=4`（首选 `225` 格前沿）、`escape_direction=-1`（全向无阻），**等待 L4 人工放行**。

- [x] **2026-12-08 防画歪+止停版自主探索实测与清晰方正地图交付（21:25）**：`0.12 m/s / 0.25 rad/s` 下从 `713` 格干净新图起步，顺畅跑出 **`84.756 s`**、创历史新高位移 **`1.4167 m`**（`scan=1043, odom=1798, status_errors=[]`，全程 `obstacle_in_turn_envelope=0`、`obstacle_in_front_envelope=0`），将地图大幅扩至 **`195×215`（`20,749` known / `2,637` occupied = `51.87 m²`）**。建图墙体显著方正笔直，彻底消除了上轮 25°~30° 交叉斜墙；后因远处 `5.20~6.05 m` 目标连续 8 次 `navigation_failed` 触发 `recovery_attempts_exhausted` 安全停靠并重锁门控（`enabled=false`），当前仍余 `5` 个远端前沿。已存盘并生成 [room_antidrift_20261208_212521_preview.png](file:///e:/ROS2开发/maps/room_antidrift_20261208_212521_preview.png)。

- [x] **2026-12-08 P2 免尺子激光自动标定完成 + `max_laser_range=4.5 m` 清图 L3 PASS（21:52）**：通过激光雷达点云匹配实测完成双阶段全自动标定：直线行驶 `/odom=0.5917 m` vs 激光匹配 **`0.45 m`** ➔ **`calib_dx: 1.46 -> 1.1104`**；原地旋转 `/odom=102.2°` vs 激光 360° 匹配 **`48.0°`** ➔ **`calib_dyaw: 1.0 -> 0.4697`**（与固件等效轮距比 `170/360=0.4722` 吻合）。经 `/fishbot_config` 无线写入主控板并重启生效（`/odom` 稳定 `20.08 Hz`）；同步将 `slam.yaml` `max_laser_range` 与 `scan_buffer_maximum_scan_distance` 降至 `4.5 m` 并编译 `fishbot_bringup`（`1.20s`）。清图重开后 **L3** 8s 体检全项 PASS：新图从 `[0.0, 0.0]` 起步 `168×126`（`801` known / `17` occupied）、`min_scan_range_m=1.0547 m`、`robot_in_safe=true`、`frontier_goal_count=1`（`312` 格前沿）、`escape_direction=-1`、门控全绿（`enabled=false, escaping=false, health_reason="", scan=137, odom=229`），**等待 L4 人工放行**。

- [x] **2026-12-08 标定后首轮 15 分钟（900 s）不中断自主探索圆满收官与干净户型图交付（22:10）**：在 `calib_dx=1.1104`、`calib_dyaw=0.4697` 与 `max_laser_range=4.5 m` 下，小车首次**完整跑满整整 15 分钟（`905.255 s`）无中断自主探索**（`termination_reason="observer_duration_finished"`, `status_errors=[]`）：`scan=10,265` 帧、`odom=17,986` 帧、完成 **`45` 次前沿接力探索**、触发 **`1` 次受控倒车脱困**（`recovery_escaping -> recovery_escaped`）、最大位移达 **`5.6724 m`**，因连续成功/位移清零机制，`max_recovery_attempts_seen` 仅 `5`（结束时 `0`）未再误停。地图由 `801` 格扩至 **`197×207`（`13,619` known / `1,527` occupied = `34.05 m²`）**，平行错位重影与远距扇形毛刺彻底消除，房间矩形轮廓锐利清晰！结束后门控安全重锁（`enabled=false, escaping=false, vx=0.0, wz=0.0`）。已保存 [room_calibrated_15min_preview.png](file:///e:/ROS2开发/maps/room_calibrated_15min_preview.png)。

- [x] **2026-12-08 标定后第二轮续跑探索与门外走廊扩展交付（22:23）**：续跑顺畅运行 **`206.161 s`**（`observer_elapsed_s=211.431 s`），完成 **`24` 次前沿接力探索**，发出 **`3,213+` 条非零指令**，最大位移 **`1.2967 m`**（`scan=2,461`, `odom=4,227`, `status_errors=[]`），全程零防撞包络误触。地图从 `197×207`（`13,619` known）进一步向上/东北方向扩展至 **`197×222`（`14,268` known / `1,589` occupied = `35.67 m²`）**，墙体保持干净锐利无重影；随后在边缘窄区连续 8 次 `navigation_failed` 触发 `recovery_attempts_exhausted` 安全停靠并重锁门控（`enabled=false, vx=0.0, wz=0.0`），仍余 `17` 个边缘前沿。已保存 [room_calibrated_run2_preview.png](file:///e:/ROS2开发/maps/room_calibrated_run2_preview.png)。

- [x] **2026-12-08 标定后第三轮续跑探索与北区新空间扩展交付（23:07）**：第三轮续跑顺畅运行 **`90.281 s`**（`observer_elapsed_s=95.611 s`），完成 **`11` 次前沿接力探索**，发出 **`1,182+` 条非零指令**，最大位移 **`1.1229 m`**（`scan=1,097`, `odom=1,888`, `status_errors=[]`）。地图从 `197×222`（`14,268` known）进一步向北拓展至 **`220×239`（`16,018` known / `1,681` occupied = `40.05 m²`，再增 `1,750` 格）**，下方主空间与新探北区均保持无重影锐利轮廓！随后连续 8 次 `navigation_failed` 触发 `recovery_attempts_exhausted` 安全停靠并重锁门控（`enabled=false, vx=0.0, wz=0.0`, `robot_in_safe=true`），仍余 `16` 个边缘前沿。已保存 [room_calibrated_run3_preview.png](file:///e:/ROS2开发/maps/room_calibrated_run3_preview.png)。

- [ ] **2026-12-09 Web 上位机 v2（地图 + 点选路径规划导航 + 遥控）主机侧代码完成，待 VM 部署与 L1~L4 验收**：改写 `fishbot4wd_v2/tools/fishbot_web_console.py`（旧版备份于 `backups/fishbot_web_console_before_nav_20261209.py`）。新增：① 类 RViz2 图层（`/map`、`/global_costmap/costmap`、激光点、`/plan` 规划路径、小车轨迹、1 m 网格、四轮+雷达车模），支持滚轮缩放、拖动、跟随、全图；② 🧭 点选导航：地图上按下选点、拖动定朝向，前端校验必须落在已知空闲格，后端先确认 `/cmd_vel` 无其他发布者、再调 `/autonomy/enable_motion` 放行，然后下发 `NavigateToPose`，实时显示剩余距离/恢复次数/门控原因；到达、失败、取消、急停或门控被关闭时统一 `cancel_goal` 并重新锁死门控；③ 遥控保持原 0.4 s 看门狗，限幅 `0.25 m/s`/`0.65 rad/s`，进入遥控自动取消导航。主机仅做了语法检查与前端布局截图；**未在 VM 运行、未连实车**。已知遗留：遥控模式下 `velocity_gate` 仍以 20 Hz 发布零速 `/cmd_vel`，与遥控指令交替（旧版同样存在），需 `ros2-nav-control` 评估。
- [x] **2026-12-09 上位机 v2 部署 VM + 离线软件在环（SIL）演示 PASS（实车断电，`/odom` 实车发布者 0）**：上位机部署到 VM `~/fishbot_web_console.py`（旧版备份 `~/fishbot_web_console.py.bak_20261209`，副本 `~/fishbot4wd_v2/tools/`）。新增 `tools/fishbot_offline_sim.py` 离线仿真小车（订阅 `/cmd_vel`、发布 20 Hz `/odom`+TF、在 `/map` 上射线投射 10 Hz `/scan`），配合 `demo_map_server` 发布 `room_calibrated_run2`（临时 yaml `free_thresh=0.19`，原 yaml 的 `0.25` 会把未知格 205 判成空闲）与真实 `exploration.launch.py`（`max_run_seconds=300`）。结果：Nav2 三节点 `active [3]`、Odom `20.2 Hz`/Scan `10.0 Hz`、门控健康；**目标 1** 贴近膨胀区，规划 `3.83 m`、行驶约 `3.3 m` 后 Nav2 `ABORTED(6)`，上位机自动重锁门控 ✅；**目标 2** 开阔区规划 `2.34 m`、`20 s` 到达、残差 `0.04 m` 并重锁门控 ✅；遥控 API 驱动仿真车前进 `0.70 m`，切回锁定后 `/cmd_vel` 发布者仅剩门控 ✅。修复两个真 bug：`get_logger().warn` → `warning`（Lyrical 无 `warn`）；rclpy 接管 SIGINT 导致 Ctrl+C 后 HTTP 仍存活的僵尸进程（改 `SignalHandlerOptions.NO` + SIGTERM 走 `estop` 收尾，已复测干净退出）。**实车尚未验证**；演示进程（`demo_map_server`、`fishbot_offline_sim`、导航栈、上位机）仍在 VM 运行，**实车上电前必须先停掉仿真车**。

- [x] **2026-12-09 实车上电连接检测 `NO-GO`（网络环境变更）**：先停掉离线仿真车、`demo_map_server` 与演示导航栈（确认 `DEMO CLEAN`，防双 `/odom`）。VM 刚重启（uptime 2 min），`micro_ros` 容器在 `8888/UDP` 运行但无新会话；只读探测 6 s `/odom` **0 帧**、无发布者。根因：Windows 主机当前连接 Wi-Fi **`TP-LINK_5B0F`（`192.168.50.0/24`，网关 `.50.1`）**，VM `ens33` 除静态 `192.168.1.200` 外另获 DHCP `192.168.50.118`；`192.168.1.1/.119/.116/.118` 全部不可达，全网段扫描 `192.168.50.0/24` 未发现运控板/雷达板。两块板仍按 `wifi_ssid=CJ_taiku`、目标 `192.168.1.200` 配置，与当前网络不匹配。待用户选择：回到 `CJ_taiku` 网络，或经 USB 串口改配两板 Wi-Fi 与目标 IP（Wi-Fi 密码须用户本人输入）。
- [ ] **2026-12-10 改配新 Wi-Fi 进行中（`NO-GO`：新网络为 5 GHz）**：用户 sudo 授权后 VM `ens33` 追加 **`192.168.50.200/24`**（保留 `192.168.1.200` 与 DHCP `.50.118`，脚本 `tools/vm_add_ip.sh`）。新增 `tools/set_board_wifi.py`（getpass 输入密码、配置打码、回读校验后才重启）。**运控板**已改为 `wifi_ssid=TP-LINK_5B0F`、`udpserver_ip=192.168.50.200` 并回读一致、已重启；但 18 s 后 `/odom` 仍 0 帧、Agent 无新会话。确诊：主机所连 `TP-LINK_5B0F` 为 **5 GHz（信道 161）**，扫描未见同名 2.4 GHz BSSID，**ESP32 仅支持 2.4 GHz** 无法入网。待用户在路由器开启 2.4 GHz（建议同名同密码）或提供 2.4 GHz 网络；雷达板尚未改配（仍为 `CJ_taiku`/`192.168.1.200`）。用户确认只能使用 `TP-LINK_5B0F`；当前位置搜不到 `CJ_taiku`。该 AP 为 **TP-LINK TL-WDR5620 易展版（`192.168.50.2`，双频）**，上级网关 `192.168.50.1`。主机网卡 Realtek 8852CE 不支持 Hosted Network。方案：由用户登录 `192.168.50.2` 开启 2.4 GHz，且名称、密码与 5 GHz 相同。用户已报告开启 2.4G。之后串口抓到的启动日志显示 `/dev/ttyUSB0` 已换成**雷达板**（`board=laser_board`）：它连上了 `CJ_taiku`（2.4 GHz 第 11 信道，`192.168.1.116`），TCP 连 `192.168.1.200:8889` 报 errno 118，这是因为 VM 桥接在 TP-LINK 网段。说明 `CJ_taiku` 在小车处可见，但主机网卡扫描只列出 5 GHz BSSID，不能据此判断 2.4G 是否开启。运控板 `/odom` 仍为 0 帧，待重新上电后复测。**雷达板改配完成**：用户拨到 FLASH 档（OLED `mode:flash&config`；该固件在 FLASH 档也会连 Wi-Fi，不能以此判断档位）后，写入 `wifi_ssid=TP-LINK_5B0F`、`server_ip=192.168.50.200`，回读一致并重启。启动日志：已连 **TP-LINK_5B0F 2.4G（第 1 信道，BSSID `78:60:5b:c0:5b:0f`）**，获得 **`192.168.50.175`**，VM 可达。2.4G 与密码均已验证。运控板重新上电后仍未入网，下一步换 USB 抓运控板串口日志。**运控板入网成功**：用户把雷达板拨回 RUN、USB 换到运控板并整车重新上电后，运控板出现在 **`192.168.50.117`**（MAC `50:78:7d:09:17:74`），`/odom` **20.00 Hz**（94~95 帧/5 s）✅。之后启动 `~/start_laser.sh` 监听 `8889/TCP`，但雷达板（MAC `e8:68:e7:77:5c:95`）不在线，`/scan` 0 帧。疑似它原本靠那根 USB-C 线供电，换线后断电，待用户确认雷达板供电与 RUN 档。用户照片：雷达板 OLED 显示 `mode:laser2wifi`、`ssid:TP-LINK_5B0F`、`s_ip:192.168.50.200`、`port:tcp->8889`，但 **`wifi:password error`**。由于它在 FLASH 档下用同一密码成功入网，运控板也已入网，判断更可能是 RUN 档下雷达电机耗电导致供电不足或握手超时（ESP32 会报成密码错误），也可能赶上了路由器重启。当前 USB 线未被主机识别（Windows 与 VM 均无 CH340）。下一步：按 RST 重试，或改用 PWR 5V 稳定供电。**雷达板入网成功**：用户处理后，雷达板 `192.168.50.175` 与 `192.168.50.200:8889` 建立 ESTAB，`/scan` **11.52 Hz**，每帧 716 点、有效 216 点，最近障碍 0.44 m，`frame=laser_frame` ✅。但同一时段**运控板掉线**：`.117` 不可达，全网段扫描不到它的 MAC，`/odom` 0 帧。待用户查看运控板 OLED 或按复位。用户反馈“运控板与雷达板只能同时运行一个”，在旧网络时两块板能并发工作，因此怀疑是供电问题（雷达板此前靠 USB-C 线供电，现改为别的电源）。新增只读监视器 `tools/link_monitor.py`，每 2 s 打印两板的 ping、`/odom`、`/scan`，已在主机终端标签「小车连接监视器」运行。当前为雷达 ✅ 11.5 Hz、运控 ❌。按排查步骤交给用户逐步操作。用户全景照片显示运控板 OLED 全黑（主控未运行），雷达板靠运控板 USB-A 口供电，且运控板插着 DC 充电线。用户处理开关与供电后两块 OLED 都亮了。
- [x] **2026-12-10 新网络双链路恢复 ✅（16:21）**：监视器连续 8 次采样全绿：运控板 `192.168.50.117` 的 `/odom` **19.5~20.5 Hz**，雷达板 `192.168.50.175` 与 `192.168.50.200:8889` 已 ESTAB，`/scan` **11.0~11.5 Hz**。新网络基线：Wi-Fi `TP-LINK_5B0F`（TL-WDR5620 双频，必须开启 2.4G），VM 目标 `192.168.50.200`（与 `192.168.1.200` 同时挂在 `ens33`）。经验：雷达板由运控板 USB-A 供电，运控板 OLED 全黑时雷达板仍可能工作；排查时先看两块 OLED 是否都亮。仅静止数据验证，小车未运动；SLAM、Nav2 与上位机尚未在新网络上启动。
- [x] **2026-12-10 新网络静止 L3 体检全项 PASS（16:3x，未运动）**：启动 `mapping.launch.py`（含 description：`robot_state_publisher`、`odom_tf_broadcaster`）与上位机 v2。`slam_toolbox` 为 `active [3]`。10 s 只读体检：`/odom` **19.8 Hz**、`/scan` **11.4 Hz**，静止 odom 漂移 **0.0001 m**；`/map` 为 `50×85@0.05`，known 443、occupied 62；TF `map→base_footprint`、`odom→base_footprint`、`base_link→laser_frame`（-0.090, 0, 0.070，与契约一致）、`map→laser_frame` 全部连通；`/cmd_vel` 0 条、0 个发布者。上位机在 Chrome 中显示真车实时地图、激光和车模，模式为安全锁定。Nav2 与 `velocity_gate` 未启动，点选导航暂不可用。**下一步**：启动 `exploration.launch.py`，复检门控健康后，经用户 L4 人工确认，再做首次低速点选导航或遥控实车。
- [x] **2026-12-10 导航栈启动与门控 L3 体检：门控健康，但发现自遮挡，`NO-GO`**：首次启动时发现 YAML 默认 `desired_linear_vel=0.25`（门控上限），在门控锁死期间改为保守档重启：`exploration.launch.py max_run_seconds:=120 max_linear_speed:=0.12 max_angular_speed:=0.25`。参数回读：门控 0.12/0.25/120 s。Nav2 三节点 `active [3]`。10 s 只读体检：`/odom` 18.1 Hz、`/scan` 10.2 Hz；`/cmd_vel` 唯一发布者为 `fishbot_velocity_gate`，192 条全为零速；门控 `enabled=False`，`health_reason`、`fault_reason` 均为空。**阻塞项**：近距探针（45 帧）显示车体**左后侧**持续存在激光点（`x=-0.03~-0.16, y=+0.11~+0.17`，距车心 0.11~0.20 m，每帧都有），位于 `safety.py` 自遮挡过滤框（|y|≤0.095）之外、0.235 m 旋转包络之内，会导致转向被门控拦截。疑似运控板 USB-A 到雷达板的编织供电线或 DC 充电线高出扫描平面，待用户理线后复测。另外车后 0.34 m 处有真实物体。
- [ ] **2026-12-10 理线后复测：有改善，仍 `NO-GO`**：37 帧中，最近的 0.11 m 点簇（`x=-0.03,y=+0.11`）已消失，最近点变为 0.18 m。车身左后仍有一条稳定的斜线状点簇：`(-0.16,+0.12)` 至 `(-0.08,+0.19)`，距车心 0.18~0.21 m，平均每帧约 94 点，仍在 0.235 m 旋转包络内。相对雷达中心，它在左侧 12~19 cm、偏后 0~7 cm。待用户确认是车身固定件（左后轮、支架）还是可移动物。门控复查：`enabled=false`，限速 0.12/0.25；`/cmd_vel` 仍只有门控一个发布者。
- [x] **2026-12-10 换到空旷处重新建图 + 全链路 L3 体检 PASS ✅**：先停掉旧的 SLAM 和 Nav2，用户把车放稳后用 setsid 重新拉起 `mapping.launch.py` 与 `exploration.launch.py`（参数 0.12/0.25/120 s）。启动时 lifecycle_manager 报过一次 controller_server 心跳超时，随后自动重连，四个节点最终全部 `active [3]`。10 s 只读体检结果：`/odom` 19.9 Hz，漂移 0.0000 m；`/scan` 11.2 Hz；新 `/map` 128×94、分辨率 0.05、已知格 857；TF `map→laser_frame` 连通；`/cmd_vel` 只有 1 个发布者（门控），188 条全为零速；门控 `enabled=false`，`health_reason` 和 `fault_reason` 均为空。**近距探针 55 帧，0.40 m 内无任何点**，证明之前左侧那条斜线是原地点的环境物体，不是车身部件，自遮挡阻塞解除。**静止门禁全部通过，下一步首次低速实车运动须用户 L4 明确确认。**
- [x] **2026-12-10 L4 自主探索建图 ≈17 分钟 ✅**（用户现场确认：地面平、无低矮障碍、无 USB 数据线、有人看护，然后放行）
  - **第 1 轮**：0.07 m/s、0.25 rad/s、20 s。全程原地转向（目标在车后方），无 fault。
    - 实测转向约 0.11 rad/s，只有指令值的一半左右；`map→odom` 修正为 0，说明扫描匹配与里程计一致。
  - **第 2~8 轮**：0.12 m/s、0.25 rad/s，每轮 120 s，循环自动执行。
    - 每轮开始前预检门控健康，出现 fault 即退出。7 轮全部没有 fault，也没有触发恢复流程，每轮结束门控都按时关闭。
    - 地图已知格从 857 增长到 35,743（约 89 m²），车最远到达 (2.4, 3.9) m 和 (1.8, 6.7) m 附近。
    - 第 8 轮在 36 s 因 `map_stale` 被探索器安全停止（地图超过 5 s 未更新）。
  - **发现的问题**：VM 两次出现负载尖峰（1 分钟 load 20.8 / 13.8，4 核），第 2 轮监控因此断档约 19 s，第 8 轮的 `map_stale` 也由此引起。
    - 冻结期间小车只移动 0.36 m，固件 `CMD_VEL_TIMEOUT_MS=500` 看门狗生效，是硬件兜底。
    - 待办：查明尖峰来源（slam_toolbox 闭环优化？宿主机抢占？），考虑给 VM 加核或降低 slam 负载。
  - **地图存档**（VM 与主机 `fishbot4wd_v2/maps/` 各一份）：
    - 原始图 `explore_raw_20261210_1708.pgm/yaml`；
    - 位姿图 `explore_posegraph_20261210_1708`（只存 VM）。
- [x] **2026-12-10 地图优化算法 `tools/map_beautify.py`**（离线，OpenCV + numpy，耗时 <1 s）
  - 处理流程：
    1. 去掉孤立噪点团；
    2. 闭运算修补断墙；
    3. 用 Zhang-Suen 骨架细化，再膨胀成统一墙厚，同时合并重影墙；
    4. 开运算切除射线扇，只保留与起点连通的主自由区，并把小于 60 格的未知空洞填为自由；
    5. 用 Hough 在骨架上拟合直线，合并共线线段（角度 <6°、间距 ≤0.2 m、间隙 ≤0.5 m），再按主方向摆正（+17.2°），把接近水平或竖直的线段吸附成正交。
  - 结果：障碍连通块 246 → 21，墙线 103 → 76 条。
  - 输出文件：
    - `explore_20261210_1708_clean.pgm/yaml`：坐标系与原图相同，可直接给 Nav2 使用；
    - `_floorplan.png`：二维平面图；
    - `_compare.png`：三图对比。
  - 尚未用 clean 图做 AMCL 定位实测。
- [x] **2026-12-10 建图流程优化**（参考 slam_toolbox 官方说明、arXiv 2412.12825 的效用函数、explore-ros2 / slam-walker 的转向惩罚）
  - SLAM 参数：`minimum_travel_distance` 0.05→0.2 m，`minimum_travel_heading` 0.04→0.2 rad，`map_update_interval` 1→2 s，`max_laser_range` 4.5→6 m。
  - 前沿评分 `frontiers.py`：原评分 + 0.6 m/rad × 转向角 − min(0.15 × 信息增益 m², 1 m)；只在传入 `robot_yaw` 时生效。
  - 转向上限：启动参数 `max_angular_speed` 改为 0.35。
  - 新增守护脚本 `tools/explore_supervisor.py`：自动轮换各轮，按结束原因分类处理，每 3 轮存一次图。
  - 测试：常规 49 项通过 + 新增前沿效用 3 项通过，速度链 6 项（隔离域 91）通过。VM 上原文件已备份到 `~/fishbot4wd_v2/backups/explore_opt_20261210/`。
  - 另发现 `~/fishbot_ws/backups` 里有同名包，`colcon` 需要加 `--base-paths src`。
- [ ] **2026-12-10 17:23 长时全局建图：第 1 轮效果明显，随后整车掉线，`NO-GO`**
  - **第 1 轮**：已知格 688→11,969，用时 2 分钟，与优化前 2 轮的增长量相当；VM 负载 1.6~3.0，没有尖峰。
  - **第 2、3 轮**：车停在原地不动，Nav2 反复 abort，并进入一次 `recovery_holding`。
  - **17:26**：两块板同时 ping 不通，`/scan` 中断。守护预检连续 3 次报 `scan_stale`，按设计存图后退出；门控关闭、无故障。
  - **判断**：最可能是电池没电或供电断开（雷达板由运控板 USB 供电，两块板同时离线）。
  - 已存图：`global_20261210_1722_r03` 和 `global_20261210_1722_final`（含位姿图与平面图）。
- [ ] **2026-12-10 20:20 充电后重启全局建图：车困在杂物区，`NO-GO`**
  - **20:20 第 1 轮**：约 1 分钟，已知格 1061→11199，房间主体（约 8.5×5 m）基本建完。
  - **第 3 轮**：车开到左上角杂物区，停在 (-0.72, 1.01)，朝向 79°。RPP 对所有目标都报 `collision ahead`，超过 patience，导致 `recovery_attempts_exhausted`。
  - **对策**：前沿目标增加离障约束 `GOAL_CLEARANCE=0.35 m`（新增 1 项测试，常规 50 项通过，速度链 6 项通过）；守护对“受阻”状态最多换目标重试 2 次。
  - **20:27 再跑**：3 轮车都没有移动，地图零增长，守护以 `map_growth_stalled` 停止并存图 `global_20261210_2027_final`。
  - **结论**：车身当前位置离杂物太近，任何方向的第一段路径都被判为碰撞；又因为后方没有近地传感，倒车按设计被禁用，所以无法自行脱困。需要人工把车沿地面推回房间中部开阔处。不要抬起搬动，否则里程计不连续，会破坏 SLAM。
- [ ] **2026-12-10 20:36 第三次全局探索：约 16 分钟，地图大幅扩展，随后车跌落台阶，`NO-GO` ⚠️**
  - **推车后定位**：用户推车时里程计没记录到位移，SLAM 仍认为车在原处，于是从车所在位置新建地图。
  - **建图进展**：6 分钟内已知格 947→31,985。守护把正常的 `goal_finished` 误判为致命，已修复（进行中的状态都归为正常），之后续跑。
  - **跌落**：地图扩展到约 22×11 m（已知格约 42,000）后，用户报告小车从台阶跌落，已拿起放到别处。推测跌落约在第 5 轮 20:50:40，位置在 (-12.9, 1.0) 附近（当时 10 s 内位移 0.6 m，随即进入 `recovery_holding`）。
    - **根因**：激光雷达是水平 2D 扫描，看不到“地面消失”（台阶、楼梯口），系统也没有防跌落传感器。这是已知的盲区限制。
  - **停止过程有缺陷**：先用 `pkill -INT` 停守护无效（`setsid nohup` 启动的后台进程忽略 SIGINT），守护继续跑了第 6、7 轮，直到 20:52:31 改用 SIGTERM 才停下并存图。
    - 已修正文档：停止必须用 `pkill -TERM`。
    - 这段时间里，车被人搬动后 SLAM 位姿不可信，r06 和 stopped 两张图可能已被污染。
  - **跌落前最后一张可信地图**：`global_20261210_2043_r03`（20:48:30）。
  - **恢复前必须做**：在台阶边沿放置高于 15 cm、雷达能看到的实体挡板，或改用 Nav2 keepout 虚拟墙；然后重新静止体检，人工确认后才能再放行。
  - **用户确认的台阶位置**：上边界左侧凸出的扫描区，即 stopped 图中 map 坐标约 x∈[-17.1,-12.1]、y∈[2.7,6.6]。车从该区域下沿与走廊上墙的开口处跌落。
    - 该凸出区是雷达越过台阶边看到的“下层”地面，激光点稀疏、呈扇形，所以前沿探索会把它当成“未探索”目标，不断吸引小车过去。

- [x] **2026-12-10 21:08 围栏局部建图：`exploration_complete`，9 轮 11.1 min，已知格 844→20,411**
  - 围栏：起点 (-3.57,-4.73) 朝向 84°，前 1.5 / 后 3.0 / 左右各 2.5 m；全程未越界，未接近台阶。
  - 出图：`maps/global_20261210_2107_final`（含位姿图）与长方形图 `_rect.png`（4.50 × 8.05 m）。
- [x] **2026-12-10 V3 升级方案 S1（纯软件）：已部署到 VM，L1~L3 通过，等待用户确认现场低速验收**
  - 方案文档：`team/PLAN_V3_建图升级方案.md`。由 3 个 Sonnet 子代理并行开发，devops 同步，qa 两轮审查。
  - **雷达驱动**：X2K 固定输出 720 格，SLAM 的 `range readings` 丢帧由“偶发”降到 0；时间戳取一圈中点（结束时刻 − T/2 − 0.02 s），严格递增；残缺首圈和丢起始包的圈不发布；初始周期要连续两次一致才采纳（qa 发现的“启动停顿导致时间戳持续超前 0.45 s”已修）。
    - 实测：11.57 Hz，T=0.0865 s，时间戳比收到时刻早 64~82 ms。
  - **禁行区**：`tools/make_keepout_mask.py` 加上 `exploration.launch.py keepout_mask:=<yaml>`，两张代价地图都加载 KeepoutFilter；掩膜文件缺失时拒绝启动。
  - **先停再转**：RPP `rotate_to_heading_min_angle` 1.0→0.6，开启曲率降速（min_radius 0.6、min_speed 0.03）。
  - **实时显示**：`map_update_interval` 2.0→1.0（实测 /map 1.0 Hz）；控制台按 `seq` 和 `boot_id` 增量拉取地图（地图不变时每次约 70 B），位姿 100 ms 刷新并插值。
  - **测试**：驱动 16、autonomy 60（8 个 skip 需域 91）、keepout 8、速度链 6，全部通过。
  - **备份**：VM 上 `~/fishbot4wd_v2/backups/v3_s1_20261210/`、`v3_s1_fix_20261210/`、`v3_s1_fix2_20261210/`。
  - **注意**：21:38 重启了 SLAM，地图坐标系已变。围栏图坐标系下的禁行区不能直接套用，现场验收前要按新坐标系重新生成。
  - **未做**：雷达转速固定（需要切到 flash&config 并接 USB，并入 S2）；现场低速实车验收（L4，需要用户确认）。
  - **流程问题**：L3 判据 `candidate_count>0` 与探索器设计冲突（未使能时恒为 0），应改为 `state==ready_disabled` 且 /map 新鲜。

- [x] **2026-12-10 22:10 V3-S1 现场低速验收（用户确认“现在验收”）：通过**
  - 禁行区：新旧地图以车的同一位姿对齐（旋转约 4°±3°），在新坐标系下重新生成 `maps/keepout_s1_accept`（台阶带，前向 2.2~5.0 m，左右各 4 m）。全局代价地图带内 1361/1361 格为致命。
  - 围栏沿用原参数（换算到新坐标系：起点 (1.823,-2.316)，朝向 88°）。
  - 参数：0.07 m/s、0.25 rad/s、20 s。门控在 20 s 自动关闭，探索器回到 `ready_disabled`。
  - 运动：门控开启期间 193 个采样，原地转 152、弧线 15、直行 5，说明“先停再转”生效。共转 −115.5°，位移 0.06 m，最大 |vx| 0.054、|wz| 0.203（实际转速约为指令的一半，打滑仍在）。
  - 传感：/scan 时间戳比收到时刻早 64~85 ms；`range readings` 0 次；验收期间 SLAM 没有 Message Filter 丢帧。
  - 局限：20 s 里大部分时间在原地转向，建图质量的改善要靠更长的围栏内探索来验证。

- [x] **2026-12-11 16:3x 点选导航改为“到达目标即停”（用户要求）**
  - `tools/fishbot_web_console.py`：放行前读 `/fishbot_velocity_gate` 的 `max_run_seconds`，小于 600 s 时临时调到 600 s（只作兜底：Nav2 卡住或上位机掉线时最终锁死）；导航结束（到达/取消/失败/急停）锁死门控后恢复原值。自主探索每轮 60 s 不受影响。备份 `backups/fishbot_web_console_before_navtime_20261211.py`。
  - VM 实测：读 60 → 放宽 600 → 恢复 60，命令行复核 60。门控已恢复 60 s，控制台已重启（锁定观图）。
  - 风险：若控制台在导航中途崩溃，门控时限会停留在 600 s，直到手动 `ros2 param set` 或导航栈重启。

- [x] **2026-12-11 15:56 点选导航（路径规划）测试：通过（用户确认放行，在网页控制台点选）**
  - 第 1 次 15:50:40：(0.73,0.87)→目标 (-2.26,-0.58)（起点系前 2.23 m、左 0.75 m，禁行带外）。原地转向约 28 s，再直行 32 s 约 2.0 m；15:51:41 门控 `max_run_seconds=60` 到时锁死、控制台取消导航，停在 (-1.19,0.29)，距目标约 1.38 m（用户反馈“偏差大”即为此）。
  - 已在线 `ros2 param set /fishbot_velocity_gate max_run_seconds 120.0`（导航栈重启后恢复 60）。
  - 第 2 次 15:55:59：(-1.20,0.29)→(0.65,-0.39)，15:56:49 `Goal succeeded`，停在 (0.54,-0.29)，距目标约 0.15 m（Nav2 默认 xy 容差 0.25 m），用户确认基本符合。
  - 只读监视全程起点系最大前向 1.24 m，未进入禁行带（≥2.8 m），门控每次结束均重锁。
  - 待定：120 s 是否写入启动参数；到达容差是否收紧到 0.10 m。

- [x] **2026-12-11 15:35 V3-S4 局部长方形建图（EKF 航向，用户确认放行）：`map_growth_stalled` 正常结束**
  - 链路：`start_laser.sh`（11.2 Hz，720 点）+ description `use_ekf:=true` + `mapping.launch.py publish_description:=false` + `exploration.launch.py keepout_mask:=maps/keepout_s4.yaml max_linear_speed:=0.07 max_angular_speed:=0.25 max_run_seconds:=60` + 网页控制台 :8080。
  - 安全：台阶在车头前方约 3.5 m（用户提供）。禁行带 = 起点 (0.017,-0.011,175.45°) 前 2.8~6.5 m、左右各 4 m（`maps/blank_s4` 30×30 m 底图）。`lifecycle_manager_keepout` 启动时 get_state 超时未拉起两个节点，已手动 configure/activate，全局代价地图带内 1358/1358 格致命后才放行。围栏 前 2.0/后 3.0/左右 2.5 m（`explore_supervisor.py --fence`）。
  - 结果：6 轮 6.9 min，已知格 860→13957（约 35 m²），全程无越界、无故障、无卡滞；最后 3 轮增长 <1% 自动结束。出图 `maps/global_20261211_1528_final*`（含位姿图），长方形美化 `s4_local_rect_rect.png`：8.00 × 4.05 m，墙线 27→16 条，噪点团 91→16。主机副本 `E:\ROS2开发\maps\s4_20261211\`。
  - 观察：左、右、上墙单层平直无重影；下沿锯齿状，疑为家具/台阶方向的稀疏扫描。
  - 我方失误：后台等待循环用 `pgrep -f explore_supervisor.py` 匹配到了自身命令行，未能及时通知结束（已停）。
  - 下一步：在网页控制台“点选导航”测试路径规划（需用户确认）。

- [x] **2026-12-11 15:13 V3-S2 航向验收通过（L4 低速原地转，每次均经用户确认）**
  - 配置：VM `~/fishbot_ws` 同步 ekf.yaml（imu0 启用、odom1 注释）与 description.launch.py（`use_laser_odom` 默认 false），单测 9 passed；`description.launch.py use_ekf:=true` 在默认域运行，/odometry/filtered 30 Hz，静止 12 s 漂 0.00007 rad，`odom→base_footprint` 只有 EKF 发布。
  - 工具：新增 `tools/spin360_imu_stop.py`（只转不走、wz≤0.5、IMU 到角即停、轮子 4 s 无进展停、IMU 8 s 无进展停、IMU 断流 0.5 s 停、60 s 超时、任何退出连发 1 s 零速，`--raw` 记录原始序列）。
  - 第 1 次（wz 0.35）：odom +144°，IMU −25°，EKF −5°；用户目测逆时针约半圈。被“IMU 无进展”保护在 16.6 s 停下。**原因未查明**（当时未记录原始数据；ZUPT 单次修正上限 0.02 rad/s，解释不了）。
  - 第 2 次（固定 20 s）：IMU +158.5°、EKF +158.6°、odom +185.7°；gz 每秒均值 0.13~0.15、标准差约 0.01，gx/gy 平稳，排除采样混叠。
  - 第 3、4 次（按 IMU 转满 360° 停）：IMU 360.9°/361.2°，EKF 361.1°/361.1°，odom 420.4°/416.6°，用时约 46 s，平均 0.137 rad/s。**第 4 次用户目测车头回到参照物，偏差 <5° ✅**（第 3 次用户未观察）。
  - 结论：EKF 航向跟随陀螺，原地转向时轮式里程计高估约 16%（打滑），陀螺可作为航向来源。
  - 遗留：① 第 1 次 IMU 异常需复现排查（之后每次实车测试都带 `--raw`）；② 加速度计约 +3% 未标定；③ EKF 版 description 仍在 VM 默认域运行，起 mapping/导航前须确认不重复发布 TF；④ L4 正式放行前确认“有命令但编码器无进展”保护（本脚本已自带，velocity_gate 路径未验证）。

- [x] **2026-12-11 方案 B 固件烧录与 L3 静止体检：通过（用户确认接受“重启后自检通过即解锁”并授权烧录）**
  - 烧录：firmware.bin sha256 `153035c2…8af5`（副本在 VM `backups/flash_faultb_20261211/`），MAC 50:78:7d:09:17:74，哈希校验通过；MTU 2048。
  - 故障：T15/T75 均为 `phase:2,reasons:131072`（仅 COMMAND_STALE，空闲正常），generation 1，只有 source 17。
  - 时序：7419 拍，dt 9700~10304 µs，均值 10000，span_max 226 µs，越界 0。
  - 话题：/odom、/imu、/wheel_speeds 均 20.00 Hz；首个 5 s 窗口 12 Hz 为订阅发现延迟（首帧 2.0 s），之后每窗 20.0 Hz，最大间隔 85 ms。
  - 静止：/odom 位姿变化 0、twist 0、协方差 1e-6；轮速 0。/imu：gz 均值 +0.00005（std 0.0006）rad/s，frame=imu，orientation_cov[0]=-1。
  - 观察：加速度合量 10.13（std 0.016），比 9.81 高约 3%，加速度计未标定；EKF 只融合 gz，暂不影响。
  - /cmd_vel 发布者 0。尚未做手推 360° 航向对比与任何运动测试（L4 需用户确认，且须先确认“有命令但编码器无进展”保护）。

- [ ] **2026-12-11 方案 B（补齐故障管理判据）：代码完成，QA GO（仅限 L3 静止体检），待用户确认“重启后自检通过即解锁”再烧录**
  - embedded-hw：TrustedPcnt（回绕/回中、增量上限 15840 tick/s、间隔 ≤500 ms）、时序策略 5/25/4 ms（FreeRTOS 1000 Hz 已核对）、开机连续 100 拍有效后放行、只读 `$command=read_timing`、/imu 独立发布。主机单测：故障管理 74、fault_b 38、IMU 26、协方差 4 等，全部 PASS（无 sanitizer）。
  - devops：VM 编译成功，firmware.bin 906352 B，sha256 `153035c2…8af5`，RAM 35.1%、Flash 43.2%，MTU 2048。
  - QA：无阻断项。建议 BootEvidence 用真实值、`$fault` 加复位原因、补 `--no-sanitize` 开关。L4 前置：确认“有命令但编码器无进展”保护在 velocity_gate 之后生效。
  - L3 判读注意：空闲时 COMMAND_STALE 每拍上报，`phase` 常为 2、reasons=131072，属正常。

- [ ] **2026-12-11 13:15 S2 固件已烧录，L3 体检 `NO-GO`（车静止、电机锁死，安全）**
  - 烧录：`/dev/ttyUSB0` 确认为运控板（MAC 50:78:7d:09:17:74），写入 904928 B，哈希校验通过。烧录前配置文本已备份到 VM `~/fishbot4wd_v2/backups/flash_s2_20261211/`（密码已隐藏）。整片读出旧固件 3 次均因 USB 直通丢字节失败，无二进制备份。
  - IMU ✅：串口 `$imu=LSM6DS3TR-C,addr=0x6A,status=ok`；陀螺零偏 (0.036,-0.081,-0.023) rad/s，标定 std 0.0006。
  - **阻塞**：`/odom`、`/imu` 0 帧。串口 `$fault=phase:3,reasons:72`，即 COUNTER_UNTRUSTED + TIMING_UNAPPROVED，四轮。根因：工程源码含 2026-11-22/23 的“故障管理”候选改造（文档注明“未烧录”），编码器时序策略默认不批准、PCNT 计数默认不可信，控制循环每拍判故障停车，传感快照不产生，所以不发布任何数据。
  - 旧固件比对：板上旧固件日志行号（transport ready@402、current_time@582）只与 `docs/verification/config_service_20261122/f19_20261122_224112/before/src/fishbot.cpp` 吻合，与当前源码相差 622 行。
  - 待用户决定：A 以旧版主程序为底移植新 IMU 驱动后重烧；B 保留故障管理并补齐时序与计数可信判据（需台架验证）。

- [ ] **2026-12-10 V3-S2 进行中：EKF 与 IMU 固件已编好，待烧录**
  - EKF：`robot_localization` 已部署（`use_ekf` 开关默认关闭，输出 `/odometry/filtered`），域 92 冒烟测试通过；rf2o 激光里程计接入中。
  - 固件：LSM6DS3TR-C 驱动、零偏标定、ZUPT、`/odom` 协方差；枚举改名 `IMU_CHIP_*` 修复与 MPU6050_light 宏冲突。主机单测 IMU 26 组、协方差 4 组通过。
  - VM 编译成功：firmware.bin 904928 B，sha256 `4ce1f7ef…2d21c0`；RAM 35.0%，Flash 43.1%；libmicroros MTU=2048 已确认。
  - rf2o 激光里程计：已在 VM 编译并在域 93 回放测试，**结论不可用**。静止 vyaw 均值 −0.046、标准差 0.089 rad/s，30 s 漂 −1.2 rad；模拟 0.09 rad/s 转动测不出，0.27 rad/s 发散（X2K scan 约 67% 无回波）。已改为默认不启动（`use_laser_odom` 默认 false），ekf.yaml 注释掉 odom1，恢复 imu0：航向以新 IMU 固件为准。
  - 未做：烧录（需要用户把运控板 USB 接 VM、车轮离地）及烧录后的 L3 静止体检。

- [x] **2026-12-11 路径规划优化：实车通过**
  - 规划器 NavFn → Theta*（任意角度 A*）。离线 A/B（12 组起终点、只算路径）：弯折度均值 513° → 145°（−72%），最大单步转折 74° → 30°，路径长度 −5%，最小离墙持平（0.15 → 0.14 m）。Smac2D 只降到 330° 且有锯齿，未采用。
  - 全局膨胀 0.35/4.0 → 0.55/3.0（局部不变）；到达容差 0.15 → 0.10 m；末段最低速度 0.02 → 0.04 m/s；导航档 0.12 m/s / 0.45 rad/s（契约提速档以内）。
  - 网页控制台新增导航成绩单（到达误差、用时、规划长度与弯折、实际行驶、原地转向），记录在 VM `~/fishbot_maps/nav_runs.jsonl`。
  - 实车 2 段：(0.54,−0.29)→(−1.20,0.29) 误差 8.1 cm、33 s；→(0.65,−0.39) 误差 10.8 cm、35 s（旧版同路线约 50 s、误差 15 cm）。两段实际行驶与规划长度基本一致，均为一条直线。
  - QA 有条件 GO，提出的“成绩单异常会跳过锁门控”已修复。单测 66 通过 / 8 跳过。
  - 遗留：原地掉头 180° 仍需 13~14 s（车实际只转出指令约一半）；第 2 段误差 10.8 cm 略超 0.10 容差（判定到达后地图校正带来的偏差）。VM `~/fishbot_ws/backups` 有同名旧包，colcon 需加 `--base-paths src`。

- [ ] **2026-12-11 教室全图（空旷模式）：已就绪，未实车运行**
  - 探索器新增 `open_space_clearance`（默认 0 = 旧行为）：可达性只走离障 ≥ 阈值的格子，目标点离障 ≥ 阈值 + 0.15 m，桌椅窄缝不选、不穿。单测新增 3 项，全量 66 通过 / 8 跳过。QA 有条件 GO。
  - 用当前地图试算：开阔区基本已建完，阈值 0.30 m 时剩 1~3 个可补扫点；未建区域主要是桌椅区与台阶禁行带后方。
  - 计划参数：0.12 m/s / 0.45 rad/s，max_run 60 s，禁行带照旧，`--fence 8 3 5 5 --max-hours 0.5`，open_space_clearance=0.30。
  - 状态：用户决定今天不建；车与雷达板已断电，VM 进程仍在，门控锁死。下次上电后先做 L3 静止体检再开跑。

- [x] **2026-12-11 树莓派 4B 迁移方案：方案与脚本完成，VM 演练通过，待 Pi 硬件**
  - 方案：`fishbot4wd_v2/docs/RPI4B_MIGRATION_PLAN_2026-12-11.md`。整套上位机搬到 Pi（Ubuntu 26.04 arm64 + Lyrical ros-base，Tier 1）；Pi 继承 VM 的固定 IP，板子不用改；不装 RViz。参考 linorobot2、TurtleBot 4、Pi 4 基准测试。
  - 脚本 `tools/rpi/`：rpi_setup.sh（安装/自检/固定 IP）、deploy_from_host.sh（同步+编译+单测）、fishbot_stack.sh（up/down/status/restart-nav，进程组启停）、session_keepout.py（按本次 SLAM 位姿重画台阶禁行带）、pi_health.sh（L3 体检）。
  - 核验：17 个 arm64 包在官方源均存在；VM 演练全流程通过；演练中发现并修复 4 处缺陷（缺文件不预检、按次数计时、inactive 误判 active、门控检查引号）；禁行带生成与 keepout_s4 逐格一致（11838 格）；down 后无残留进程。
  - 待办：用户准备 Pi 4B（≥4 GB）、TF 卡、5 V/3 A 供电、散热；之后按方案第 5 节步骤 0~6 执行。演练后 VM 已关机。

- [x] **2026-12-14 树莓派 4B 实机安装与部署：Pi 环境自检 22 项全过，编译通过，单测 79+6+9 通过**
  - Pi：Raspberry Pi 4B（实测 7.8 GB 内存）、Ubuntu 26.04.1 arm64、主机名 fishbot-pi、Wi-Fi 192.168.50.203（主机免密 SSH，密码登录已关）。
  - 安装中修复：开机 HTTP 校时服务（NTP 不通）；apt 等锁 15 分钟（开机自动更新占锁）；ROS 官方源超时改用清华镜像 `ROS_APT_MIRROR`（只用二进制源）；Docker Hub 解析偶发失败，重试后拉到 arm64 agent 镜像；开机关闭 Wi-Fi 省电。
  - 待办：读板子目标 IP（开 VM 读后必须关 VM）→ `rpi_setup.sh --static-ip` → 车与雷达板上电 → `fishbot_stack.sh up --step-bearing` → `pi_health.sh` L3 体检 → L4 需用户逐次确认。
  - 2026-12-14 晚：Pi 接管 192.168.50.200，两块板子已连 Pi；整套 6 个组件在 Pi 上启动，台阶禁行带（正前方）生成。修复新版 robot_localization 3.11 两处不兼容（EKF 生命周期自动激活、`base_link_frame_output`）；关闭 Pi 自动更新（用户同意）并装完补丁、重启。L3 体检：频率/温度/降频/内存/门控全过，稳定负载 3.0~3.7（边缘），CPU 约 48%。待 L4 实车（需用户确认）。
  - 2026-12-14 22:30 遥控左右转无反应修复：锁死的门控仍以 20 Hz 发零速，与控制台遥控 20 Hz 交替（/cmd_vel 实测 41 Hz），原地转向被冲掉。改为锁死后只在 0.5 s 内发零速刹车，之后让出 /cmd_vel（固件指令超时兜底停车）。新增 test_gate_quiet.py 3 项，Pi 上门控相关 17 项、其余 79 项通过；用户实车确认“能转”。地图上小车“一滑一滑”：静止时位姿稳定（30 s 偏差 0.01°），判断与指令交替导致轮式里程计失真有关，待用户确认是否消失。

- [x] **2026-12-14 深夜 全项目审查与离线加固（设备断电，VM 离线验证；L4 未做）**
  - 审查：QA 全面审查（高 3 / 中 5 / 低 2）、定位建图配置审查、固件转向出力分析。原地转慢的根因：滑移转向目标轮速仅约 42 mm/s，PID 靠积分爬升起步，起步后又冲过目标，形成“停-走”，平均只到一半。
  - 修复：控制台口令鉴权与请求限制、发布者加锁、执行器监管、进遥控前确认锁死、导航前确认禁行带；门控运行时监督（禁行带节点消失 / 放宽时限期间控制台消失 → 锁死）；启动脚本禁行带失败即中止、pid 启动时刻校验、禁行带会话校验、控制台自动重启；部署 pipefail；固件静摩擦前馈；SLAM 地图发布 2 s。
  - 证据：VM 真实 rclpy 全量 132 passed；test_stack_pid 10 项；pio run 成功；verify_fault_management PASS；verify_control_boundary 11 项 PASS；前馈单测 8 组（ASan/UBSan）。QA 复审：有条件 GO（静止体检可进行；实车前需抬轮验证前馈）。
  - 下次上电按 `fishbot4wd_v2/docs/NEXT_POWERUP_CHECKLIST_2026-12-14.md` 执行；固件尚未烧录。
- [x] **2026-12-15 树莓派性能压榨（离线开发 + Pi 静止实测，未做任何运动）**：雷达驱动 numpy 整圈解析 + 接收线程替代 200 Hz 轮询；4 个 Python 节点改 EventsExecutor；控制台激光点 numpy 缓存 + HTTP/1.1 长连接；EKF 30→20 Hz；Nav2 与禁行带 7 进程合成 1 个组合容器；micro-ROS agent 脱离 docker 原生运行（docker 守护已停用）；关闭 11 个无用系统服务。实测整机 CPU **47.0%→19.4%**、已用内存 **1746→1349 MB**、CPU 压力 12.7%→5.9%；L3 体检 12 项全过；Pi 上单测 154+9+137+10 全过。详见 `fishbot4wd_v2/docs/proposals/pi_performance_plan_20261215.md`。
- [x] **2026-12-15 前馈固件烧录 + 转向打滑补偿**：VM 经 USB 烧录 `pid_with_feedforward` 固件（校验通过，配置保留，烧前配置备份在 VM `~/fw_backup_20261215/`，含明文 Wi-Fi 密码，不外传）。架空测试 wz 0.3/0.5/0.65：轮子跟上指令，停发后 0.51~0.55 s 停车。查明“原地转得慢”主因：`calib_dyaw=0.47` 只修正里程计读数，逆解（指令→轮速）没有补偿滑移，指令 0.5 实际只转 ≈0.23。按等效轮距修正：板上 `calib_dyaw 0.47→1.00`、`wheel_dist 170→362→447`（等效轮距；第一轮 362 地面实转 81%、里程计多算 23%，按实测改 447）。**地面原地转向验证（用户确认、雷达预检）**：指令 0.3/0.5 rad/s 实转 0.315/0.536（105%/107%，改前约 47%），里程计与 IMU 偏差 4~7%，停发后 0.47~0.53 s 停稳。注意：板子经服务重启后曾出现 Wi-Fi 延迟 400 ms~1.4 s，再重启一次恢复 4 ms。板上 `calib_dx` 实为 **1.11**（旧记录 1.24/1.457 已过时）。待做：转向变快后 Nav2 短距离导航复测（RPP 旋转参数是在半速下调的）。
- [x] **2026-12-15 P0 转向补偿后点选导航复测 + S4 空旷模式全局建图 100.5 m² 圆满收官**：
  - **L3 静止体检**：树莓派全栈（`--step-bearing 0` 台阶禁行带）12/12 全项 PASS（CPU `16%`、温度 `38 °C`、`/scan` `10.80 Hz`、`/odom` `20.04 Hz`、`/odometry/filtered` `20.01 Hz`、禁行带在位、门控锁死）。
  - **P0 点选导航复测**：前 **11 次**连续点选导航全部 **`succeeded`**（行驶 `0.66~3.44 m`，到达误差 **`8.1~10.9 cm`**）；第 12/13 次停于 `(-1.52, 0.45)` 时经只读探针实锤为车身左侧 `22.6 cm` 真实障碍进入 `velocity_gate` `23.5 cm` 旋转安全圆（13/13 帧触发 `obstacle_in_turn_envelope`）。
  - **S4 空旷模式全局建图**（保留当前底图，先备份 `pre_s4_backup_20261215`，在线设 `open_space_clearance=0.30`，对称围栏 `8/8/6/6 m` + 台阶禁行带）：实测 **13 轮、`13.1 min` 零故障自动收敛**（`map_growth_stalled`），期间自动触发 `2` 次受控脱困并平滑恢复；已知格从 **`20,867` 扩至 `40,182`（约 `100.5 m²`，净增 `+92.6%`）**；结束后门控自动重锁（`enabled=false, health_reason="", fault_reason=""`）。
  - **地图交付**：最终图与位姿图已回传主机 `E:\ROS2开发\maps\s4_20261215\global_20261215_2356_final.{pgm,yaml}` 与 `_posegraph.{data,posegraph}`；阶段存盘 `r03`/`r06`/`r09`/`r12` 保留在树莓派。
- [x] **2026-12-15 深夜 遥控补扫最终全图归档 + “卡线绕圈 & 重复扫描”根因修复与 L1 QA GO**：
  - **最终全图保存与美化**：在断电前抢先保存遥控补扫完成的完整教室图 `classroom_complete_20261215`（`174×365`，`8.70 m × 18.25 m`，已知 **`43,896` 格 / `109.7 m²`**，主方向偏差仅 **`+0.2°`**），已回传 `E:\ROS2开发\maps\s4_20261215\` 并完成 `map_beautify.py` 美化（生成 `_clean.pgm/.yaml`、`_floorplan.png`、`_compare.png`，噪点块 `272→33`）。
  - **根因定位（对照用户轨迹图 + 110 行日志）**：① `on_enable()` 每 60s 跨轮清空黑名单；② 到达后无增益“幽灵前沿”不拉黑；③ 卡线打滑原地转 `wz=-0.45` 30s 缺 `map` 系无位移看门狗且卡住点未拉黑；④ 黑名单半径仅 `0.35 m` 过小。详见 [ISSUE_REPORT_LOOP_AND_RESCAN_2026-12-15.md](./ISSUE_REPORT_LOOP_AND_RESCAN_2026-12-15.md)。
  - **代码修复（`ros2-nav-control`）**：修改 `frontiers.py`（可选 `blacklist_radius`）与 `frontier_explorer.py`（跨轮保留黑名单 + `600 s` TTL + `0.75 m` 半径 + 到达增量 `<30` 格抑制幽灵前沿 + `15 s / 0.20 m` `stuck_in_place` 看门狗双拉黑并走完整安全状态机请求受控脱困），新增 4 项回归单测。
  - **QA 验收（`ros2-qa-safety`）**：**L1 门禁 `GO`**（主机独立复跑 `50/50 PASS`，含 `test_explorer_recovery` 15 项与 `test_frontiers` 5 项；QA 提出的 2 处判空/防重细节已补齐复测通过）。待明早树莓派上电执行 `deploy_from_host.sh` 同步编译 + 原生单测 + L3 体检。
- [x] **2026-12-16 昨晚修复上树莓派原生回归（158 passed）+ S5 定位模式（AMCL + 网页重定位）实车跑通**：
  - **防卡线绕圈修复部署**：`fishbot_autonomy` 增量同步至树莓派并原生编译（`2.38 s`），真实 ROS 2 Lyrical 原生 `pytest` **`158 passed, 9 subtests passed`（0 failed）**，4 项新增回归用例全部通过。
  - **S5 定位模式改造落地**：`ros2-perception-tf` 为 `localization.launch.py` 新增 `start_planner:=false`（不与组合容器冲突）；`ros2-app-frontend` 为 `fishbot_web_console.py` 新增「📍 重定位」与 `POST /api/initialpose`（`test_console_security.py` 树莓派实测 `44 passed`）；`fishbot_stack.sh` 新增 `--map <yaml>` 定位模式入口（`test_stack_pid.sh` `10/10`）；为 `classroom_complete_20261215.yaml` 生成静态台阶禁行带 `keepout_classroom_20261215.yaml`（`20.44 m²`）。
  - **S5 L3 体检与实车长程定位导航**：切换加载 `109.7 m²` 教室全图并经网页「📍 重定位」建立 `map->odom` TF，`ros2-qa-safety` L3 体检 **12/12 + 防双 TF 冲突全项 PASS（`GO`）**。实车连续完成 **2 段 AMCL 定位导航**（全 `succeeded`，零 `WARN/ERROR`）：
    1. `(2.42, 0.06) → (4.61, 5.48)`：实走 **`6.53 m`**，原地转向 `2.8 s`，用时 `56.7 s`，到达误差 **`8.8 cm`** ✅
    2. `(4.63, 5.39) → (2.85, 6.60)`：实走 **`2.46 m`**，原地转向 `1.0 s`，用时 `23.6 s`，到达误差 **`10.0 cm`** ✅
    结束后门控自动重锁（`enabled=false`）。（S5 纯定位模式已完成 `2/10` 点，长短距均远优于 `≤ 15 cm` 验收标准。）
- [x] **2026-12-16 全项目六维代码架构体检完成（`ros2-arch-reviewer` × 2，只读）**：
  - 产出完整体检总报告 [ARCH_AUDIT_REPORT_2026-12-16.md](./ARCH_AUDIT_REPORT_2026-12-16.md)，总评 **`REQUEST_CHANGES`**（无需推倒重写，按 5 波次渐进治理）。
  - 识别 **4 项 P0 级隐患**：① `velocity_gate.py` 脱困超时漏清 `escaping`；② `fishbot_web_console.py` `send_nav_goal` 并发竞态污染门控时限；③ `ydlidar_node.py` `/scan` 误用 `RELIABLE` 违背 `BEST_EFFORT` 契约；④ 固件 `fishbot_config.cpp`/`Kinematics.cpp` 非 PID 参数零校验可致除零永久锁存。
  - 识别 **3 个上帝文件**：`fishbot_web_console.py`（1,841 行）、`ydlidar_node.py`（1,497 行）、`fishbot.cpp`（1,411 行），已制定 Wave 1~5 反屎山重构路线。
- [x] **2026-12-17 Wave 1（P0-1~P0-4）代码审查、单测补齐与树莓派侧回归完成**：
  - **代码审查与单测**：小龟完成 `origin/main..main`（`8477bc5`…`264c456`）5 个提交逐行审查，**无 Blocker**；第 1 步 Pi 侧编译通过，`fishbot_autonomy` 原生 `pytest` **`172 passed, 0 failed`**。老白已补齐重定位与 P0-1/P0-2 回归单测及 S4/S5 改动入库（`3ce58d1`、`fab4d89`、`a924b05`、`7b8c48a`、`f25f2cd`、`2f17e90`、`c80cfbb`）。
  - **第 2 步 L3 静止回归（有条件通过，未放行运动）**：雷达板由 `FLASH` 档拨回 `RUN`（`laser2wifi`）档后 `8889/TCP` `ESTAB`（`/scan` `11.296 Hz`）。**P0-3 QoS 复验通过**（`/scan` 发布端 `BEST_EFFORT`；定位模式 `amcl`/`fishbot_web_console`/`fishbot_velocity_gate` 均 `BEST_EFFORT`；建图模式 `slam_toolbox`/`fishbot_web_console` 均 `BEST_EFFORT`）。门控与 `/cmd_vel` 安全检查通过（`enabled=false`，唯一发布者 `fishbot_velocity_gate`；`pi_health.sh` 原 `9/12` 中两项安全 `FAIL` 确认为无 `ros2-daemon` 时 CLI 超时误报）。硬件全 OK（CPU `50 °C`、降频 `0x0`、PSI `8.01%`、CPU `16%`、可用内存 `6431 MB`）。当时观测到 `/odom` 偏低（`17.892 / 15.639 Hz < 18 Hz`），小于诊断为运控板 `.124` 单点无线链路 `45%` 丢包与 55 s 内 3 次 UDP 会话重建（与 Wave 1 无关，不阻塞回归）；明确根因为 VM 通过 Wi-Fi 桥接占用了 `192.168.1.200`，与 Pi 发生 IP 冲突（主机 ARP 表里 `.200` 指向主机 WLAN 网卡 MAC `b8:1e:a4:ba:80:25`），关掉 VM 后丢包从 `45%` 降至 `0%`；`costmap` 的 `/scan` 订阅留待下次 S5 实车验收一并核验。
  - **Wave 1 P0-4 防除零固件烧录 + 烧录后 L3 复核（12/12 全项 PASS）**：P0-4 固件已烧录进运控板且 NVS 标定参数回读一致；VM 已关机，`.200` 仅由 Pi 占用。运控板重新上电后链路彻底恢复：
    - 阶段 0（仅起原生 `micro-ROS agent`）：`ping 192.168.1.124` 50 包（`-i 0.2`）**`50/50`，`0%` 丢包**（RTT `2.408 / 10.142 / 42.105 ms`）；`rclpy` 30 s 订阅（`qos_profile_sensor_data`）`/odom` **`20.000 Hz`**（`max_dt=98.52 ms < 150 ms`）、`/imu` **`19.995 Hz`**（`max_dt=98.53 ms`），30 s 内 **0 次会话重建**。
    - 阶段 1（定位模式 `classroom_complete_20261215` + `keepout_classroom_20261215`）：`pi_health.sh` **`12/12 PASS`（0 失败）**（`/scan 10.730 Hz`、`/odom 20.050 Hz`、`/imu 20.003 Hz`、`/odometry/filtered 19.995 Hz`；CPU `49 °C`、降频 `0x0`、PSI `8.49%`、CPU `16%`、可用内存 `6439 MB`）；单独复测门控 `enabled=false`、`/cmd_vel` 唯一发布者 `fishbot_velocity_gate`，全栈期间 **0 次会话重建**。
  - **收尾与遗留项**：Pi 已执行 `fishbot_stack.sh down`（`6/6` 停机），`ros2-daemon` 已停并核验无残留（`/tmp` 临时脚本已删）。小龟审查的 3 条非阻塞建议（`/initialpose` 后端模式校验、`on_sent` `try/finally` 及无锁读、`Kinematics.cpp` `id < 4` 越界检查）及 `fishbot_stack.sh:45` `timeout` 补 `-k` 留作后续「Wave 1 补丁」；另 `mspeed_facotr` 拼写与 `dspeed_factor` 负值语义待后续核对。

## 四、待办任务队列（Backlog）

| 优先级 | 任务 | 建议指派 | 阻塞 / 前置条件 |
| :--- | :--- | :--- | :--- |
| **P0（已完成）** | 虚拟机内存调优落地（内存实测 `5.2Gi` / `4` 核，`used 1.6Gi` 流畅运行） | `ros2-devops-vm` 已核验 | ✅ 已完成 |
| **P1（已完成）** | 低速自主 SLAM 建图与 20s 自主探索闭环（第三轮跑通：位移 `0.2215 m`，`/map` 扩至 `8421` 格） | 全队协同完成 | ✅ 已完成；最新遥控建图已保存为 `23,517` 格 |
| **P1-B（已完成）** | 路线 B 提速自主探索（`0.15 m/s`, `0.55 rad/s`）实战验证并交付最终 `28,155` 格地图 | 全队协同完成 | ✅ 已完成（`17.254 s` 探完收敛，`70.39 m²` 地图落盘） |
| **P1-15min（已完成）** | **防画歪+低打滑版**自主探索实测与清晰方正地图交付（位移 `1.4167 m`，`51.87 m²`，零防撞包络误触） | 全队协同完成 | ✅ 已完成；门控已安全重锁，余 `5` 个 `5.2~6.0 m` 远端前沿可随时续跑 |
| **P2（已完成）** | 里程计直线与旋转全自动激光标定（`calib_dx: 1.46 -> 1.1104`, `calib_dyaw: 1.0 -> 0.4697` 并无线写入主控板生效）与 **15 分钟满时长自主探索验证** | 全队协同完成 | ✅ 已完成（跑满 `900 s`，`5.6724 m` 位移，零平行重影） |
| **P3** | 核实板载 IMU 型号（`LSM6DS3` vs 当前 `MPU6050` 驱动）并评估是否替换驱动 | `ros2-embedded-hw` | 非当前建图导航阻塞项 |
| **S3（已放弃）** | VL53L1X 防跌落（2026-12-15 用户决定不做，无硬件条件） | — | 永久依赖围栏 + 台阶禁行带；遥控需人看护 |

## 五、1+5 工程师统一实时进度看板

> 全队统一在当前 `ROS2开发` 工作区主会话（`1e17a5c1-858f-4016-8823-ccf33f70a73f`）内协同运作，不拆分多个侧边栏空会话。

| 角色 | 状态 | 当前在做什么 | 当前进度 | 正在解决的问题 |
| :--- | :--- | :--- | :--- | :--- |
| **🧭 总控 Tech Lead** | ✅ Wave 1 回归与烧录 L3 通过 | 收口 Wave 1 回归与看板基线更新，准备衔接 Wave 1 补丁 / S5 余下验收 | S5 纯定位已完成 `2/10` 点；Wave 1（P0-1~P0-4）审查无 Blocker、Pi 回归与烧录后 L3 `12/12 PASS` | 推进 Wave 1 非阻塞补丁、S5 余下 8 点实车验收（含 `costmap` `/scan` 订阅核验）及 Wave 2 拆分 |
| **🔧 运维发版官** (`ros2-devops-vm`) | ✅ 已部署到 Pi（停机待命） | 完成 Wave 1 Pi 侧部署与回归后停机清理 | `fishbot_autonomy` `172 passed`；烧录后 L3 `12/12 PASS`；Pi `6/6` 已 `down`，`ros2-daemon` 已停 | VM 与 Pi 不能同时开（抢 `.200`）；后续给 `fishbot_stack.sh:45` 的 `timeout` 补 `-k` 强杀 |
| **🛡️ 安全官 QA** (`ros2-qa-safety`) | 🟢 PASS（L3 静止体检全绿） | 完成 Wave 1 代码审查、Pi 侧 QoS 复验与烧录后 L3 复核 | `origin/main..main` 无 Blocker；P0-3 `BEST_EFFORT` 通过；烧录后 L3 `12/12 PASS`、门控 `enabled=false` 且独占 `/cmd_vel` | 跟踪 `costmap` `/scan` 订阅（留待 S5 实车验收）与 Wave 1 补丁；L4 运动仍须负责人现场确认 |
| **🤖 控制与 Nav2** (`ros2-nav-control`) | ✅ Wave 1 P0-1/P0-2 完成 | 交付门控脱困清理、控制台并发锁及对应回归单测 | `8477bc5`/`01f0a30` 及回归单测 `fab4d89`/`a924b05` 已入库；S4/S5 组合容器导航已实车跑通 | 后续补丁：`/initialpose` 后端模式校验、`on_sent` `try/finally` 与无锁读；Wave 2 拆分 `fishbot_web_console.py` |
| **🗺️ 建模与 SLAM** (`ros2-perception-tf`) | ✅ S5 定位模式与 QoS 复验通过 | 配合 Wave 1 定位/建图双模式 `/scan` `BEST_EFFORT` 复验 | `amcl`（定位）与 `slam_toolbox`（建图）均以 `BEST_EFFORT` 订阅 `/scan`；EKF `19.995 Hz` 稳定 | 留待下次 S5 实车验收一并核验 `costmap` `/scan` 订阅与剩余 8 个点位 |
| **⚡ 嵌入式硬件** (`ros2-embedded-hw`) | ✅ P0-3/P0-4 均已验收 | 交付 P0-3 雷达 QoS 修复与 P0-4 防除零固件烧录验证 | 前馈固件（12-15）与 P0-4 防除零固件（12-17）均已烧录，NVS 参数一致；硬重启后 `.124` 50 包 `0%` 丢包、`/odom 20.000 Hz` | 后续补丁：`Kinematics.cpp` `id < 4` 越界检查、NVS 回退改 `WARN`；核对 `mspeed_facotr` 拼写与 `dspeed_factor` 负值语义 |