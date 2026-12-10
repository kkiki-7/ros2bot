# FishBot 4WD 软件集成批次记录（2026-11-22）

- RUN_ID：`software_20261122_214402`。
- 开始：2026-11-22 21:44:02，Asia/Shanghai（UTC+08:00）。结束时间见 `summary.json` 和 `manifest.json`。
- 阶段：真实 ROS 静止联调前的软件准备与隔离验证；未进入实车验收。
- Windows：`E:/ROS2开发/fishbot4wd_v2/`；权威 ROS 源码：`/home/kiki/fishbot_ws/src/`；运行安装：`/home/kiki/fishbot_ws/install/`。
- SSH：`kiki@192.168.1.126`，使用已有可信主机记录和严格主机校验；Ubuntu 26.04 / ROS 2 Lyrical。
- 正常域 0；测试域 91，`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`。测试脚本在域不匹配时于创建 ROS 节点和输出目录前拒绝运行。
- 本地没有 `.git` 元数据，本轮采用逐文件 SHA256、源码快照、备份及构建日志留证，不宣称 Git 版本冻结或干净构建复现。

## 已继承的证据

新版 recovery 部署/单包构建/源码和 install 一致、21 项纯 Python、8 项旧工作空间测试及原 8 项假 Nav2 恢复传输测试均继承历史结果，本轮未重跑。核实了 Gate 的 `MotionWatchdog` 与 Explorer 的 `ObstaclePersistence` 实际来自安装的 `fishbot_autonomy.recovery`。

## 本轮修改与产出

| 项目 | 文件 | 完成边界 |
|---|---|---|
| 可复用只读静止检查 | `tools/verify_static_chain.py`、`tools/test_static_chain.py` | 订阅 scan/odom/imu/轮速/速度/状态/地图/TF；读取生命周期、参数、ROS 服务端点、进程、CPU、Agent。没有速度发布器、SetBool 或运动使能客户端。输出 PASS/FAIL/BLOCKED/NOT_TESTED、JSONL、参数/配置及 manifest；不输出运动放行结论 |
| 检查点保存 | `tools/mapping_checkpoint.py`、`tools/test_mapping_checkpoint.py` | 门控禁用和新鲜零速证据前置；保存独立 YAML/PGM 与 posegraph/data；唯一目录、哈希、失败保留、失败停止；支持有界次数的周期尝试，不负责停车或自动恢复运动 |
| 静态地图软件入口 | `extra_packages/fishbot_bringup/launch/localization.launch.py`、`config/localization.yaml`、`package.xml` | 默认 map_server+AMCL+规划器，无 Controller/BT/Explorer；显式 `navigation:=true` 复用已有 Nav2+Gate+Explorer 默认禁用链路。没有自动初始位姿、自动目标或使能调用。AMCL 为已安装 Lyrical 示例基线，未宣称完成实车调优 |
| 模式冲突检查 | `fishbot_bringup/launch/mapping.launch.py`、上述 localization launch | 已发现 AMCL/SLAM/地图服务或重复实例时拒绝启动；只是一道启动检查，不是分布式互斥锁；同时竞争启动或未知名称 TF 源仍须依靠端点/TF 检查拦截 |
| F17 晚订阅 | `tools/map_to_cloud.py`、Windows `mapping.rviz` 和 Ubuntu 项目中现场 RViz 配置的 MapCloud 项 | 发布端及接收端均采用 TRANSIENT_LOCAL；未覆盖 Ubuntu 现场布局。Ubuntu 工作空间的 RViz 文件使用 NativeMap、原本无 MapCloud，因此保留原文件 |
| F09/F12 局部算术修复 | `lib/Kinematics/Kinematics.cpp/.h`、`test/native_kinematics/` | 除法前转浮点、轮速保留小数、零 dt 不除零且不吃掉脉冲、积分不先截到毫秒。不改变标定和 PID。未实现长 dt 保护、PCNT 异常保护、跨核快照或板端安全闭环 |
| 新隔离验证工具 | `tools/verify_software_workflows.py` | 合成传感器、真实 SLAM/保存器/AMCL/Nav2，域 91；与原恢复测试是不同测试集 |

Windows 文件仅将对应增量部署到 Ubuntu 权威工作空间或工具目录；没有用 Ubuntu 工程中的旧 `extra_packages` 整包覆盖工作空间。修改前资料在 `before/`、`before.json`、`before_kinematics.json`、`native_before/`；实际部署源码及配置在 `sources/`，路径和 SHA256 在 `source_ledger.json`。

## 验证结果

| 层级 | 结果 | 证据 |
|---|---|---|
| 新静止判据单元测试 | 8/8 PASS：缺失为 null、均值掩盖断流、尾部静默、过期/未来时间戳、时间倒退、非零历史不能被末条零覆盖 | `static_unit.log` |
| 检查点完整性 | 4/4 PASS：完整、缺 data、空 posegraph、地图图片逃出目录 | `checkpoint_unit.log` |
| 新 ROS 软件流程 | 8/8 PASS，全部域 91、合成传感器；SLAM/保存器/AMCL/后续 Nav2 使用真实组件，前段静止采集的三个 Nav2 生命周期由 fixture 提供 | `workflows_full_final/result.json`、同目录日志 |
| 故障注入 | 5 类正确拒绝：非零命令、同名节点、两个 odom 发布者、两个 ROS 配置服务端、同一 TF 边两发布者 | `negative_cases/result.json` |
| 建图模式启动检查 | 2/2 PASS：已有 AMCL 拒绝建图、无冲突时 SLAM 可 active | `mode_guards/result.json` |
| 原生轮速回归 | 修改前样例得到 12、正确期望 13.7506666 mm/s；修改后 6 类算术验证 PASS，含 UBSan | `native_before.log`、`native_after.log`、`native_test/` |
| 构建 | fishbot_bringup 构建 PASS；ESP32-S3 PlatformIO 构建 PASS | `bringup_mode_guard_build.log`、`firmware_build.log` |
| 固件部署 | NOT_TESTED；仅生成固件，未烧录 | 二进制 SHA256 见 `summary.json` |
| 域 0 无硬件观察 | BLOCKED，不能把收不到消息当成零速度或传感器正常 | `domain0_no_hardware/check.json` |
| 真实传感器静止链路 | BLOCKED：硬件保持关闭，没有本轮实测 | 真实 scan/odom 频率、当前板端固件身份、电量均为 null |
| 实车恢复、A/B、长时建图、实车静态导航及搬动续建 | NOT_TESTED | 本轮没有产生实车运动 |

8 项新流程包括：完整合成链路静止采集；真实 SLAM 栅格/位姿图写入；真实反序列化；已有 SLAM 时拒绝定位；真实 AMCL 初始位姿与 Nav2 规划；真实 Controller 内部请求不能绕过禁用 Gate；真实 NavigateToPose 取消到 CANCELED；单次地图发布后晚订阅点云缓存。

**这些地图全部来自合成扫描，只用于软件验证，不能作为实车场地地图加载。** 恢复测试、真实数据静止联调和实车运动验收仍是三种独立证据。

失败尝试未删除：`workflows_attempt1` 至 `workflows_attempt8` 和 `workflows_full` 记录了新工具对 Lyrical GID/服务端点格式、发现就绪、独立 context 执行器、规划器生命周期及同进程 ActionClient 清理的修正过程。最终成功记录为 `workflows_full_final`，不得以失败尝试中的中间版本放行实车。

## 本轮结束时的真实状态

- Domain 0 的最终业务节点列表为空；无实时 scan/odom/map/cmd_vel 数据，不能描述为“当前 cmd_vel 已测得为零”。
- 原有 `micro_ros` Agent 容器一直运行，host 网络、UDP 8888、jazzy 镜像；PID 2315 包装进程和 PID 2598 子进程保留，没有重启 Agent。
- 所有本轮隔离 SLAM、AMCL、Nav2、Gate、Explorer 和假传感器进程已退出，见 `final_processes.txt`。
- 未操作硬件供电、未启用真实 Gate/Explorer、未发送实车运动命令、未烧录固件。
- navigation.yaml、slam.yaml、velocity_gate.py、frontier_explorer.py、recovery.py、Agent 版本、板端 NVS/标定值未被本轮修改。

## 当前没有闭环的项目

1. 真实 scan/odom/imu/轮速/TF 的频率、最大间隔、时间戳年龄和端点唯一性：需电机物理禁动、传感器通信供电后实测。
2. V01—V03：不接触的雷达可见持续受阻、保持零速、旧 Action 终态、黑名单、新目标方向差、次数上限及失败停车，仍需实车记录；方向差当前只是优先策略，并非所有情况强制 ≥45°。
3. F01/F02/F03：控制任务阻塞、完整板端故障保护、严重故障再授权仍未闭环；主机 Gate 不能替代板端和机械保护。
4. F07/F19：四轮在线配置和服务应答仍有源码缺口；本轮未修改配置服务。需要对跨核应用、NVS 写入、应答内存和范围规则做独立修补/验证。
5. F09/F12：本轮只修复已复现算术问题；长/异常 dt、计数边界、跨核一致性、板端部署和外部实际精度仍未验收。禁止把构建通过当成板端更新完成。
6. F05/F06/F10/F11/F13—F16/F20：会话残留根因、初始化、计数快照、PID dt、真实时间语义、传输边界、IMU 单位/轴向、规模与可达性、依赖锁定和干净重建仍需分项闭环。
7. U04—U06：静态导航与 SLAM 检查点有软件证据，但真实地图定位/运动、搬动后重定位续建、重启恢复、周期运行和磁盘/写入故障恢复尚未完成；当前周期保存工具只在已有禁动证据时保存，不会自己停车或自动恢复系统。
8. 有效 300 s A、600 s B、效率/漂移对比、8/20 分钟建图及完整地图未完成，仍须按 EXECUTION_PLAN 与安全门槛依次执行。
9. 低矮障碍、真实碰撞检测、碰撞后倒退没有新增硬件支持；本轮没有实现盲退。用户仍选择不加硬件时，只能接受雷达可见障碍和现场清障边界。

## 回滚与下一步

停止本轮启动的进程已经完成。若回滚新增软件入口，仅停用新增工具/launch；现有 EXPLORATION 与 SLAM 参数未改。回滚已有文件时，只从对应 `before/` 或 `native_before/` 恢复列出的文件，再按所属包构建；不要整包覆盖工作空间。固件没有烧录，无需对板子回刷；若回退候选源码，使用 `native_before/` 重建。保存目录、历史地图及失败日志不删除。

下一项是**真实数据链路的静止联调**。需现场先确认电机驱动电源物理断开，再仅给运控板、雷达板和雷达供传感器/通信电源，并回传当前 OLED IP。收到这项确认之前保持硬件关闭；不自动恢复自主运动。具体步骤见同目录 `HARDWARE_STATIC_CHECK_CARD.md`。
