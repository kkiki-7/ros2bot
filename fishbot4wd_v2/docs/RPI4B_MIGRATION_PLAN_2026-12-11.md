# FishBot 上位机迁移到树莓派 4B 方案（2026-12-11）

> 目标：把目前跑在 VMware Ubuntu 虚拟机里的整套上位机（micro-ROS Agent、雷达驱动、TF/EKF、SLAM、Nav2、门控、探索器、网页控制台）原样搬到车载树莓派 4B 上，车可以脱离电脑独立建图、导航；电脑只用浏览器看控制台。
> 原则：**不改下位机固件、不改两块板的目标地址**；功能与参数与 VM 当前版本（提交 `1870913`）完全一致；先静止体检，再实车。

## 1. 开源参考与结论

| 参考 | 与本车的相似点 | 借鉴的做法 |
| --- | --- | --- |
| [linorobot2](https://github.com/linorobot/linorobot2) | ESP32 + micro-ROS + 2D 雷达 + robot_localization + slam_toolbox + Nav2，Pi 4 上整套运行 | 整套跑在 Pi；agent 断连几秒内自动重连；SLAM 出 TF 警告时逐步加大 `transform_timeout` |
| [linorobot2-cockpit](https://github.com/hippo5329/linorobot2-cockpit) | micro-ROS agent、驱动、SLAM、Nav2 都在 Pi 上 | agent 用 Docker `--net=host` 运行 |
| [TurtleBot 4 用户手册](https://turtlebot.github.io/turtlebot4-user-manual/software/turtlebot4_common.html) | Pi 4 上跑 slam_toolbox + Nav2 | Pi 上用 **异步** SLAM（本车 `mapping.launch.py` 已是 `online_async`）；节点多时注意 DDS 发现流量 |
| [Pi 4 基准测试（Jazzy）](https://roboticsdojo.substack.com/p/raspberry-pi-4-benchmark-report) | Pi 4 + 2D 雷达 + 轮式里程计 + slam_toolbox | 单房间建图远未吃满 CPU；建议 **4 GB 及以上内存** |
| [ROS 2 Lyrical 支持平台](https://projects.localizethedocs.org/ros2-docs-l10n/en-us/rolling/Get-Started/Releases/lyrical/supported-platforms.html) | — | Lyrical 在 **Ubuntu 26.04 arm64 为 Tier 1**，可直接 apt 安装官方二进制包，不用源码编译 |
| [micro-ROS agent 镜像](https://hub.docker.com/r/microros/micro-ros-agent/tags) | VM 上用的就是 `microros/micro-ros-agent:jazzy` | 该标签有 linux/arm64 版本，Pi 上直接拉取，命令不变 |

结论：**整套搬到 Pi 4B 可行**。经验数据显示 SLAM + Nav2 在 Pi 4 上 CPU 占用约 70~90%，所以必须加散热，并且上线后实测负载，按第 6 节逐级降负载。

## 2. 硬件要求（需要用户准备）

| 项目 | 要求 | 原因 |
| --- | --- | --- |
| 树莓派 4B 内存 | **4 GB 或 8 GB**（2 GB 不建议） | SLAM ~0.6 GB + Nav2 ~0.4 GB + 系统/控制台 |
| 存储 | 32 GB 以上 A2 级 TF 卡，或 USB3 SSD（更稳） | ros-base + 依赖约 3~4 GB，地图与日志 |
| 供电 | 车载电池经降压模块输出 **5.1 V / 3 A 以上**，USB-C 供电 | 电压不足会降频/死机（体检脚本会查 `get_throttled`） |
| 散热 | 散热片 + 小风扇 | 高负载下避免 80 °C 降频 |
| 网络 | Pi 连接 **和两块板子相同的 Wi-Fi**；装车前调试可接网线 | 板子按固定 IP 找上位机 |
| 系统 | **Ubuntu Server 26.04 LTS 64 位（arm64）**，用 Raspberry Pi Imager 烧录 | Lyrical Tier 1 平台；不要用 32 位系统 |

## 3. 运行架构（与 VM 一一对应）

```
ESP32 运控板 ──Wi-Fi UDP 8888──▶ [Pi] micro-ROS Agent (Docker, jazzy, --net=host)
雷达转接板   ──Wi-Fi TCP 8889──▶ [Pi] ydlidar_node (protocol:=net) → /scan
[Pi] description.launch.py use_ekf:=true   → TF + EKF(/odometry/filtered)
[Pi] mapping.launch.py publish_description:=false → slam_toolbox (online_async)
[Pi] exploration.launch.py keepout_mask:=…  → Nav2(Theta*, RPP) + velocity_gate(默认锁死) + frontier_explorer
[Pi] fishbot_web_console.py :8080           ← 电脑/手机浏览器
```

不在 Pi 上装：RViz2（桌面图形，太重）、rf2o（已停用）、nav2_bringup 元包（会连带装 RViz 插件）。

## 4. 网络：Pi 直接继承 VM 的固定 IP

- 两块板子按固定 IP 找上位机（运控板 UDP 8888、雷达板 TCP 8889），VM 为此在网卡上额外挂了固定地址（`tools/vm_add_ip.sh`）。
- 迁移时 **Pi 在 Wi-Fi 网卡上配置同样的固定地址**，板子无需重新配置或烧录。
- **同一时刻只能有一台机器持有这些地址**：Pi 上线前必须关掉 VM（或删掉 VM 上的这些地址），`rpi_setup.sh` 会先 ping 检查地址是否被占用，占用则中止。
- 板子的确切目标地址在迁移第 0 步读取（VM 开机时 `ip -4 addr show ens33`，或运控板串口 `$command=read_config`），不凭记忆填写。

## 5. 迁移步骤与验收门禁

| 步骤 | 内容 | 谁做 | 验收 |
| --- | --- | --- | --- |
| 0 | 读出两块板子的目标 IP、Wi-Fi 名称；Pi 烧录 Ubuntu Server 26.04 arm64（Imager 里设置用户名、SSH、Wi-Fi） | 用户（烧卡、输入密码）+ Tech Lead（读 IP） | 电脑能 `ssh` 登录 Pi |
| 1 | 在 Pi 上运行 `tools/rpi/rpi_setup.sh`：装 ROS 2 Lyrical ros-base、所需 Nav2 组件、SLAM、EKF、Docker、Python 依赖、拉取 agent 镜像 | 用户输入 sudo 密码，脚本自动完成 | 脚本末尾自检全部 OK |
| 2 | 从电脑运行 `tools/rpi/deploy_from_host.sh <Pi的IP>`：同步 fishbot 各包、ydlidar_ros2、tools、maps，在 Pi 上 `colcon build` 并跑单测 | Tech Lead / devops | 编译 0 失败；单测与 VM 一致（66 通过） |
| 3 | 关 VM → 在 Pi 上配置固定 IP（`rpi_setup.sh --static-ip …`） | Tech Lead，sudo 由用户输入 | 板子上电后 Pi 能 ping 通两块板 |
| 4 | `tools/rpi/fishbot_stack.sh up`：按 agent → 雷达 → 描述/EKF → SLAM → 导航栈 → 控制台顺序启动，门控保持锁死 | Tech Lead | 各节点 active；禁行带致命格核对 |
| 5 | L3 静止体检：`tools/rpi/pi_health.sh`（话题频率、CPU/温度/降频、内存） | QA | /scan ≈11 Hz，/odom、/imu 20 Hz，/odometry/filtered 30 Hz；CPU 温度 < 75 °C；`throttled=0x0` |
| 6 | L4 实车：先复用今天的两段点选导航（误差/用时与 VM 版对比），再做建图 | **用户逐次确认** | 成绩单与 VM 版相当（误差 ≤ 0.11 m，用时 ≤ 40 s） |
| 7 | 可选：开机自启（systemd，启动后门控仍锁死） | Tech Lead | 重启 Pi 后栈自动起来、车不动 |

回退：任何一步不通过，关 Pi 的固定 IP、开回 VM 即恢复原状（VM 内容不动）。

## 6. Pi 负载过高时的降载顺序（实测后按需逐级启用，每级单独验证）

1. 网页控制台：雷达点云下发降到 5 Hz、只传每 2 个点（纯显示，不影响控制）。
2. 局部代价地图 `update_frequency` 8 → 5 Hz，全局 2 → 1 Hz。
3. 控制器 `controller_frequency` 15 → 10 Hz（车速只有 0.12 m/s，足够）。
4. SLAM `map_update_interval` 1 → 2 s。
5. 仍不够：改为“分体式”——Pi 只跑 agent、雷达、EKF、门控；SLAM 和 Nav2 回到电脑（TurtleBot3 的做法）。

## 7. 安全约束（照旧）

- 门控默认锁死；Pi 上所有启动脚本都不会放行运动。实车运动每次需用户确认。
- 台阶禁行带、电子围栏、到达即停、门控 10 分钟兜底全部随代码迁移，参数不变。
- 各类密码（Wi-Fi、sudo）由用户本人输入，脚本不保存、不打印。
- 停止进程只停自己启动的（按 PID / `pkill -TERM` 精确匹配），不做大范围 pkill。

## 8. 配套脚本（`tools/rpi/`）

| 脚本 | 在哪运行 | 作用 |
| --- | --- | --- |
| `rpi_setup.sh` | Pi（用户输入 sudo 密码） | 一次性安装；`--check` 自检；`--static-ip` 追加板子目标地址（开机服务，可一键回退） |
| `deploy_from_host.sh user@ip` | 主机 Git Bash | 同步代码到 Pi、编译、跑单测；不启动节点 |
| `fishbot_stack.sh up --step-bearing <角度>` | Pi | 按顺序启动全部组件，自动按车当前位姿生成台阶禁行带；`down` / `status` / `restart-nav` |
| `session_keepout.py` | Pi（被上面调用） | 读 TF 取车位姿，画本次 SLAM 会话的禁行带 |
| `pi_health.sh` | Pi | L3 静止体检：话题频率、温度、降频/欠压、负载、内存、门控锁死、/cmd_vel 发布者 |

**关于台阶禁行带（迁移中最重要的安全点）**：禁行带画在 SLAM 的 map 坐标系里，每次新开 SLAM 坐标系都以车当时的位置重建，所以 VM 上的 `keepout_s4` 不能直接拿到 Pi 上用。`up` 必须带 `--step-bearing`（台阶相对车头的角度，0=正前方、180=正后方）或明确的 `--keepout`，否则拒绝启动；生成失败时导航栈不启动。

## 9. 方案自我核验记录（2026-12-11，在 VM 上演练，板子未上电、车未动）

| 核验项 | 结果 |
| --- | --- |
| 17 个 apt 包在官方 `resolute/binary-arm64` 软件源中是否存在 | 全部存在 |
| 5 个脚本语法检查 | 通过 |
| `rpi_setup.sh --check` | 除“非 arm64”“磁盘仅 3 GB”（VM 预期失败）外全部 OK |
| `up` 缺文件时 | 什么都不启动，列出缺失文件（演练中发现并补上的检查） |
| `up` 拿不到位姿时生成禁行带 | 中止，导航栈不启动 |
| `up --keepout` 全流程 | 6 个组件全部启动；禁行带两个节点 active；规划器 Theta*；门控 0.45 rad/s；控制台 200 |
| 板子未上电时 Nav2 | 不激活并给出明确提示与 `restart-nav` 命令（演练中发现：原检查把 inactive 误判为 active，已修） |
| 等待计时 | 演练中发现“按次数计时”实际等待 5 倍长，已改为按真实时间 |
| `down` | 所有组件按进程组退出，**无残留子进程**（VM 上 launch 退出后子进程残留的老问题在新脚本中不再出现） |
| 体检安全项 | 门控锁死 OK，/cmd_vel 发布者 1 个 OK |
| 禁行带生成正确性 | 用 S4 起点位姿与方向生成：11838 格，与 VM 上 keepout_s4 **逐格数一致** |

未能在 VM 上验证、需在 Pi 上完成的：arm64 实际安装耗时与空间、Pi 上 CPU/温度/降频、Wi-Fi 下板子连通、带传感器数据时 Nav2 激活与实车导航（第 5 节步骤 3~6）。

## 10. Pi 实机执行记录（2026-12-14，板子上电、车静止、门控锁死）

**硬件与系统**：Raspberry Pi 4B（实测 7.8 GB 内存）、TF 卡 117 GB、Ubuntu 26.04.1 arm64、内核 7.0.0-1017-raspi，主机名 `fishbot-pi`，Wi-Fi `192.168.50.203`，接管固定地址 `192.168.50.200`（开 VM 用监听程序确认：运控板 50.117 → UDP 8888，雷达板 50.175 → TCP 8889，目标都是 50.200；读完已关 VM）。

**安装中遇到并已写进脚本的问题**

| 问题 | 处理 |
|---|---|
| 这里的网络 NTP 不通，时钟不准 | `fishbot-httptime` 开机服务，从 HTTP Date 头校时 |
| 开机自动更新占住 apt 锁 | apt 等锁最多 15 分钟；随后按用户同意**关闭自动更新**（`no_auto_upgrade`） |
| packages.ros.org 超时（DNS 被代理接管） | `ROS_APT_MIRROR=https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu`，镜像无源码索引，只用二进制源 |
| Docker Hub 解析偶发失败 | 重试成功；失败时可用 `docker.m.daocloud.io` 加速站 |
| Pi 接管地址后板子仍发往 VM 网卡 | 从 50.200 ping 两块板子刷新其 ARP 后立即连上 |

**新版软件引起、VM 演练没暴露的问题**

| 问题 | 原因 | 修复 |
|---|---|---|
| EKF 无输出 | robot_localization 3.11 的 EKF 是生命周期节点，启动停在 unconfigured | `fishbot_stack.sh` 启动后自动 configure/activate，重试到 active |
| SLAM 报 Failed to compute odom pose，禁行带生成失败 | 3.11 新参数 `base_link_frame_output` 默认 `base_link`，EKF 发的是 odom->base_link | `ekf.yaml` 加 `base_link_frame_output: base_footprint`（旧版忽略） |
| 板子重连慢 | 运控板/雷达板重新连上需 30 s 以上 | /odom、/scan 等待放宽到 90 s |
| 体检误报 | 降频标志需 root；门控读取在系统忙时超时；负载被体检自己的 ros2 命令行抬高 | `sudo -n vcgencmd`；门控读取 15 s；负载在体检开始前读取 |

**L3 静止体检（重启后整套启动）**：/scan 10.7 Hz、/odom 20.0 Hz、/imu 19.9 Hz、/odometry/filtered 30.0 Hz；CPU 54 °C，降频标志 0x0；CPU 占用约 48%；可用内存 5977 MB；门控锁死，/cmd_vel 发布者 1 个；Theta*、0.45 rad/s、禁行带两个节点 active、控制台 200。
稳定负载 3.0~3.7（4 核，门槛 < 4，处在边缘）。CPU 大户：网页控制台 42%、雷达驱动（Python）42%、velocity_gate 31%、frontier_explorer 18%，需要时按第 6 节降载。

**尚未做**：L4 实车运动（需用户逐次确认）。
