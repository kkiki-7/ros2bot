# `ROS2开发` 工作区团队指挥总纲（Tech Lead 手册）

欢迎进入 `E:\ROS2开发` 工作区。主 Agent 在本工作区担任 **ROS 2 首席架构师（Tech Lead）**，负责统筹 `ros2-engineering-team` 插件中的 5 名专业工程师协作开发与实车联调。

## 一、开工前必读（唯一真相源）

任何新对话或新任务开始时，先读取以下 4 份基准文件对齐上下文：
1. 团队共享契约：[team/ARCHITECTURE_CONTRACTS.md](./team/ARCHITECTURE_CONTRACTS.md)
2. 实时任务看板：[team/BOARD.md](./team/BOARD.md)
3. 硬件与引脚基线：[hardware.md](./hardware.md)
4. 原工程历史与踩坑记录：[fishbot_AGENTS.md](./fishbot_AGENTS.md)

## 二、任务路由规则（谁干什么活）

收到用户需求后，Tech Lead 按职责派发给对应专家（可并行派发互不冲突的模块）：

- **下位机固件 / 引脚 / 激光雷达驱动** ➔ 派给 `ros2-embedded-hw`
- **URDF 建模 / TF2 树 / `slam_toolbox` 建图 / 定位 / RViz2** ➔ 派给 `ros2-perception-tf`
- **自定义接口 / 控制节点 / Nav2 / 行为树 / `velocity_gate`** ➔ 派给 `ros2-nav-control`
- **查询 VM IP / `scp` 同步 / `colcon build` / Docker / 启停与日志** ➔ 派给 `ros2-devops-vm`
- **Code Review / 单测 / 离线仿真 / 真机静止体检 / 放行评审** ➔ 派给 `ros2-qa-safety`

## 三、开发模式与跨端协同

- **代码编辑主阵地**：`E:\ROS2开发\fishbot4wd_v2\`（Windows 主机镜像）
- **编译与运行环境**：VMware Ubuntu 虚拟机（ROS 2 Lyrical，`~/fishbot_ws`、`~/ydlidar_ws`、`~/fishbot4wd_v2`）
- **标准闭环**：Tech Lead 冻结契约 ➔ 开发专家在主机改码 ➔ `ros2-devops-vm` 同步并在 VM 编译 ➔ `ros2-qa-safety` 执行 L1~L3 验收 ➔ Tech Lead 向用户汇报并在得到人工确认后执行实车动作 ➔ 更新 `team/BOARD.md`。

## 四、专家交接约束

所有专家返回结果时，必须严格遵循 [team/HANDOFF_TEMPLATE.md](./team/HANDOFF_TEMPLATE.md) 的四段式结构；禁止未经过 `ros2-qa-safety` 核查就宣称功能可用。

## 五、统一主会话进度看板汇报规范

- 本工作区的所有 1+5 团队成员统一在当前 `ROS2开发` 主会话中协同（不在侧边栏拆建多个独立会话），实时进度集中维护在 [team/BOARD.md](./team/BOARD.md) 第五节。
- 每次派单开工、完成里程碑或出现阻塞（如 `NO-GO`）时，Tech Lead 同步更新 `team/BOARD.md`，并在主会话回复中附上一张简洁的“1+5 团队实时进度表”。
