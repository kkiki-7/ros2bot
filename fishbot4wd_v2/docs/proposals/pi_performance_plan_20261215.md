# 树莓派 4B 性能压榨方案（2026-12-15）

## 0. 现状（2026-12-14 Pi 实测）

- 整套程序（建图 + 导航锁死 + 控制台）稳定负载 3.0~3.7（4 核），CPU 约 48%，可用内存约 6 GB。
- CPU 前四名都是 Python 节点（单位是一个核的百分比）：

| 进程 | CPU | 主要开销（离线读码确认） |
|---|---|---|
| 网页控制台 | 42% | 每秒 10 次把 720 个激光点逐点换算成地图坐标并转 JSON；HTTP/1.0 每个请求新建 TCP 连接和线程（约 25 次/秒）；Python 执行器处理 /tf、/scan、/odom、代价地图 |
| 雷达驱动 | 42% | 每个测距点逐个用 Python 解包、做 atan、建对象；每包校验 3 次；200 Hz 轮询定时器，没数据也空转 |
| 运动门控 | 31% | 锁死时也在跑：Python 执行器处理 /tf（约 50 条/秒）、/scan、/odom，20 Hz 定时器 |
| 自主探索 | 18% | 空闲时：Python 执行器处理 /tf 和门控状态 |

rclpy 默认的 SingleThreadedExecutor 每处理一个回调都要重建等待集，在 Pi 上每次约 0.5~1 ms，这是三个 Python 节点空闲时也占 CPU 的主因。

## 1. 优化项（按收益排序）

| 编号 | 改什么 | 负责 | 预期 | 风险控制 |
|---|---|---|---|---|
| P1 | 雷达驱动：每包用 numpy 整包解析（结果与旧算法逐点一致，单测比对）；校验只做一次；取消 200 Hz 轮询，改为接收线程阻塞等数据，到达时刻更准 | embedded-hw | 驱动 42% → 10% 以下 | 新旧解析逐点比对单测；时间戳逻辑不动 |
| P2 | 四个 Python 节点改用 rclpy EventsExecutor（Lyrical 已有），通过环境变量 `FISHBOT_EXECUTOR=single` 可一键退回旧执行器 | nav-control | 空闲开销降一半以上 | 全量单测两种执行器都跑；保留回退开关 |
| P3 | 控制台：激光点用 numpy 换算，同一帧扫描只算一次（多个网页共用）；坐标保留到厘米；JSON 紧凑输出；HTTP/1.1 长连接 | nav-control | 控制台 42% → 15% 左右 | 接口字段不变，网页不用改 |
| P4 | EKF 输出 30 Hz → 20 Hz（输入 /odom、/imu 都是 20 Hz，多出的 10 Hz 只是预测）；/tf 总量减少约 20%，所有 TF 监听者跟着省 | perception-tf | EKF 和所有 TF 监听者小幅下降 | 静止与原地转向时比对 EKF/SLAM 朝向 |
| P5 | Nav2 组合进程：控制、规划、行为树、生命周期、禁行带 6 个节点装进一个容器进程，进程内通信 | nav-control | 内存约 -100~150 MB，DDS 参与者 -5 | 开关 `use_composition`，Pi 实测后再定默认值；节点名不变，门控/控制台的检查照常 |
| P6 | 系统瘦身：关闭 snapd、ModemManager、multipathd、udisks2、蓝牙等用不到的服务；journald 只存内存；ROS 日志写到内存盘，减少 SD 卡写入 | devops | 内存约 -100~200 MB，SD 卡 I/O 下降 | 只关明确用不到的；脚本可回滚 |

不做的事：
- 不换 DDS 发现范围（LOCALHOST）：micro-ROS agent 在容器里，改了可能连不上运控板，收益很小。
- 不把门控和探索合并成一个进程：门控是安全屏障，保持独立。
- 不开 CPU 超频。

## 2. 验证方法

1. VM 离线：新旧雷达解析逐点比对；fishbot_autonomy 全量单测（两种执行器各跑一遍）；用合成雷达数据流和 /tf、/scan、/odom 发布器对比新旧 CPU。
2. Pi 上电（车可以不动）：先用旧版测基准（每个进程 CPU、内存，60 秒平均），部署新版后同条件再测，逐项对比；再做 L3 体检。
3. 车动的验证（原地转、导航）照常逐次征得用户同意。

## 3. 回滚

- 执行器：`FISHBOT_EXECUTOR=single`。
- 组合进程：`use_composition:=false`。
- 雷达驱动、控制台：git 回退对应文件后重新部署。
- 系统服务：`tools/rpi/pi_slim.sh --undo`。

## 4. 实测结果（2026-12-15 Pi 4B，车静止、门控锁死、模拟一个打开的控制台网页，各采样 60 s）

工具：`tools/rpi/pi_profile.py`（按组件统计 CPU/内存）+ `tools/bench/fake_browser.py`（按网页频率轮询接口）。

| 组件 | 优化前 CPU | 优化后 CPU | 优化前内存 | 优化后内存 |
|---|---|---|---|---|
| 雷达驱动 | 41.7% | 9.8% | 107 MB | 108 MB |
| 网页控制台 | 38.0% | 13.4% | 140 MB | 150 MB |
| 运动门控 | 27.0% | 8.6% | 114 MB | 117 MB |
| 自主探索 | 16.9% | 4.4% | 125 MB | 130 MB |
| Nav2 三服务 + 生命周期 + 禁行带（7 进程 → 1 个组合容器） | 32.8% | 18.6% | 632 MB | 168 MB |
| EKF（30 → 20 Hz） | 7.8% | 6.6% | 79 MB | 79 MB |
| micro-ROS agent（docker → 原生） | 3.4% | 2.7% | 69 MB | 36 MB |
| docker 守护进程（已停用） | 0.2% | 0 | 183 MB | 0 |
| **整机** | **47.0%** | **19.4%** | 已用 1746 MB | 已用 1349 MB（另停掉 ros2 daemon） |

- 系统服务瘦身（P6）在基准之前已做：空闲已用内存 704 → 559 MB。
- 内核 CPU 压力（PSI some avg60）：约 12.7% → 5.9%。体检改用它做判据，负载只作参考（负载被 SLAM/DDS 线程同时唤醒抬高，CPU 只用 20% 时仍在 1.3~4.2 之间跳）。
- 功能验证：L3 体检 12 项全过（/scan 11.1 Hz、/odom 20.0、/imu 20.0、/odometry/filtered 20.0）；控制台长连接 75 s 内 1088 次请求只建立 1 次连接；原生 agent 下 /fishbot_config 往返正常（下行链路通）；规划器在组合容器内 3/4 个目标点算出路径；未做任何运动。
- 单测：Pi 上 fishbot_autonomy 154、fishbot_description 9、tools 137、test_stack_pid 10 全过；VM 上 ydlidar 25 项（含新旧解析逐点比对）全过。

### 回滚开关

- `FISHBOT_EXECUTOR=single`：Python 节点退回单线程执行器。
- `NAV_COMPOSE=false bash fishbot_stack.sh up ...`：Nav2 退回独立进程。
- `rm ~/.fishbot/agent_mode && sudo systemctl enable --now docker.socket docker.service containerd.service`：agent 回到 docker。
- `bash tools/rpi/pi_slim.sh --undo`：恢复系统服务。
