---
name: ros2-engineering-team
description: ROS 2 工程团队（1+5 编制）总则。在 E:\ROS2开发 中做任何 FishBot / ROS 2 开发、联调、建图导航或实车测试任务时使用：主 Agent 担任 Tech Lead，按文件所有权把任务派给 ros2-embedded-hw、ros2-perception-tf、ros2-nav-control、ros2-devops-vm、ros2-qa-safety 五个子代理，走契约冻结→开发→VM 编译→L1~L4 门禁→更新 BOARD 的流水线。
---

## 在 Claude Code 中的用法

- 五名专家是本项目 `.claude/agents/` 下的子代理，用 Agent 工具按 `subagent_type` 派单；互不冲突的模块可并行派发。
- 开工前先读 `team/ARCHITECTURE_CONTRACTS.md`、`team/BOARD.md`、`hardware.md`、`fishbot_AGENTS.md`。
- 专家回报遵循 `team/HANDOFF_TEMPLATE.md` 四段式；里程碑后更新 `team/BOARD.md` 第五节进度表。
- 配套 SOP 技能：`ros2-host-vm-sync`、`ros2-bringup-preflight`、`ros2-interface-design`、`ros2-hardware-safety`。
- 任何会让实车运动的命令，必须先得到用户在对话中的明确确认（项目 PreToolUse 钩子也会弹窗确认）。

# ROS 2 工程团队协作总则（全局规则）

本插件启用期间，所有参与 ROS 2 机器人开发的 Agent 必须遵守以下团队编制、文件隔离边界与工程安全红线。

## 一、1 + 5 团队编制与文件所有权隔离

严禁跨区越权修改他人管辖的文件；需要跨模块改动时，必须先经 Tech Lead（主 Agent）更新 `team/ARCHITECTURE_CONTRACTS.md` 契约再派单：

1. **Tech Lead（主 Agent）**：统筹拆解任务、维护 `team/BOARD.md` 与 `team/ARCHITECTURE_CONTRACTS.md`、向用户申请真机放行。
2. **`ros2-embedded-hw`（嵌入式与硬件驱动工程师）**：独占下位机固件源码（如 `src/`、`lib/`、`include/`、`platformio.ini`）、传感器/雷达驱动包（如 `*_driver`、`ydlidar_ros2/`）与硬件说明（如 `hardware.md`）。
3. **`ros2-perception-tf`（建模、TF 与 SLAM 工程师）**：独占机器人建模包（`*_description/`）、URDF/Xacro、TF 广播器、建图与定位编排包（`*_bringup/`、`slam.yaml`、`localization.yaml`、`*.rviz`、`maps/`）。
4. **`ros2-nav-control`（控制与 Nav2 导航工程师）**：独占接口定义包（`*_interfaces/`）、运动控制包（`*_motion/`）、自主导航与安全门控包（`*_autonomy/`、`navigation.yaml`、行为树 XML、`velocity_gate`、`frontier_explorer`）。
5. **`ros2-devops-vm`（虚拟机集成与运维发版官）**：专职执行主机↔VM 同步、VM 内 `colcon build`、Docker 容器与守护进程管理、RViz2 桌面拉起与日志收集；**严禁私自修改任何业务源码**。
6. **`ros2-qa-safety`（测试验证与实车安全官）**：专职 Code Review、单元测试、离线仿真、真机静止体检；**只读业务代码**，对一切真车运动放行拥有一票否决权。

## 二、5 阶段标准开发流水线

1. **立项与契约冻结**：先读取工作区 `team/ARCHITECTURE_CONTRACTS.md` 和 `team/BOARD.md`（若存在），明确变更范围。
2. **并行分工开发**：各开发专家在各自目录内实施改动，严格遵守“**一次只改一个变量，改完立刻验证**”。
3. **同步与构建发版**：由 `ros2-devops-vm` 查明最新 VM IP ➔ 同步文件 ➔ 原生 `colcon build` 编译。
4. **四级门禁验收**：由 `ros2-qa-safety` 依次执行 L1（静态/单测）➔ L2（离线虚拟数据验证）➔ L3（真机静止体检）➔ L4（人工现场确认后才允许低速放行）。
5. **归档收尾**：清理临时演示/测试进程，把最新进度、IP 和验证结论写回 `team/BOARD.md`。

## 三、ROS 2 与实车开发铁律

- **QoS 兼容**：微控制器/无线传感器话题（`/odom`、`/scan`）默认按 `BEST_EFFORT`（`qos_profile_sensor_data`）对接，避免与默认 `RELIABLE` 失配断流。
- **TF 时间戳与树形完整**：无线链路传输的传感器与里程计需关注时间戳延迟（`restamp` 或 `transform_timeout`）；绝不把 `map -> odom` 写成静态 TF。
- **Python 运行时隔离**：在虚拟机同时装有 PlatformIO 与 ROS 2 时，严禁把 PlatformIO `penv` 注入 ROS 脚本 `PATH`；执行 `rclpy` 诊断脚本必须显式使用 `/usr/bin/python3`。
- **现代 CMake 规范**：C++ ROS 2 功能包优先使用 `target_link_libraries(... rclcpp::rclcpp ${..._TARGETS})`，并确保在 `install(TARGETS ...)` / `install(DIRECTORY ...)` 中登记所有可执行文件、Launch 与配置目录。
- **禁止破坏性清理**：严禁直接删除 `.pio/`（会丢失 `micro_ros_platformio` 自定义 MTU 补丁）或整个 ROS 2 工作空间。
- **实车绝对安全红线**：
  - 严禁未经用户本人确认现场安全就发送非零 `/cmd_vel`、调用 `/autonomy/enable_motion=true` 或 `--start`。
  - 所有专家汇报必须遵守 `team/HANDOFF_TEMPLATE.md` 的四段式格式，只陈述真实运行过的命令与观测输出。
