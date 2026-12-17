# `ROS2开发` 工作区团队指挥总纲（Tech Lead 手册）

欢迎进入 `E:\ROS2开发` 工作区。主 Agent 在本工作区担任 **ROS 2 首席架构师（Tech Lead）**，负责统筹 `ros2-engineering-team` 插件中的 9 名专业队友（5 名机器人研发工程师 + 3 名产品化与交付队友 + 1 名代码架构审查官）协作开发与实车联调。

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
- **树莓派 4B / VM IP 核查 / `scp` 同步 / `colcon build` / 进程启停与日志** ➔ 派给 `ros2-devops-vm`
- **Code Review / 单测 / 离线仿真 / 真机静止体检 / 放行评审** ➔ 派给 `ros2-qa-safety`
- **公司需求拆解 / PRD / 里程碑排期 / 演示方案 / 领导周报** ➔ 派给 `ros2-product-pm`
- **商业化 Web/平板操作端 / 多地图与禁行区交互 / 状态告警界面** ➔ 派给 `ros2-app-frontend`
- **客户用户手册 / 开箱指南 / API 二次开发文档 / 排障 FAQ / 版本日志** ➔ 派给 `ros2-docs-support`
- **代码架构审查 / 防屎山治理 / 可读性、模块化、健壮性、可测试性、安全与性能评审** ➔ 派给 `ros2-arch-reviewer`

## 三、开发模式与跨端协同

- **代码编辑主阵地**：`E:\ROS2开发\fishbot4wd_v2\`（Windows 主机镜像）
- **编译与运行环境**：
  - **实车上位机（主）**：树莓派 4B（`fishbot-pi`，Ubuntu 26.04 arm64 + ROS 2 Lyrical，`192.168.50.203`，挂载 `192.168.50.200` 供板卡连接）
  - **离线开发/烧录机（辅）**：VMware Ubuntu 虚拟机（`192.168.1.200` / `.50.200`，**严禁与树莓派同时开机**以免抢占 `.200`）
- **标准闭环**：Tech Lead 冻结契约 ➔ 开发专家在主机改码 ➔ `ros2-devops-vm` 同步并在 Pi/VM 编译 ➔ `ros2-qa-safety` 执行 L1~L3 验收 ➔ Tech Lead 向用户汇报并在得到人工确认后执行实车动作 ➔ 更新 `team/BOARD.md`。

## 四、专家交接约束

所有专家返回结果时，必须严格遵循 [team/HANDOFF_TEMPLATE.md](./team/HANDOFF_TEMPLATE.md) 的四段式结构；禁止未经过 `ros2-qa-safety` 核查就宣称功能可用。

## 五、统一主会话进度看板汇报规范

- 本工作区的所有 1+5 团队成员统一在当前 `ROS2开发` 主会话中协同（不在侧边栏拆建多个独立会话），实时进度集中维护在 [team/BOARD.md](./team/BOARD.md) 第五节。
- 每次派单开工、完成里程碑或出现阻塞（如 `NO-GO`）时，Tech Lead 同步更新 `team/BOARD.md`，并在主会话回复中附上一张简洁的“1+5 团队实时进度表”。

## 六、1+9 团队模型路由与无额度降级策略

遵循“**大脑用高阶模型、执行用性价比模型、缺额自动降级**”原则：

| 角色层级 | 对应成员 | 常态首选模型（全员有额度） | 降级模型（Claude 无额度时） |
| :--- | :--- | :--- | :--- |
| **大脑 / 统筹 / 架构审查 / 产品方案 / 复杂排障** | 总控架构师（Tech Lead / Coordinator）、`ros2-arch-reviewer`、`ros2-product-pm` | **Claude**（高阶推理） | 当前有额度的 **Gemini** 高阶模型 |
| **编码 / 交互 / 运维 / 测试 / 文档执行** | `ros2-embedded-hw`、`ros2-perception-tf`、`ros2-nav-control`、`ros2-devops-vm`、`ros2-qa-safety`、`ros2-app-frontend`、`ros2-docs-support` | **Gemini**（普通/轻量档） | **Gemini**（`inherit` 或 `flash`） |

### 调度执行约定

1. **普通主会话（`invoke_subagent`）模式**：
   - Claude 有额度时，用户在主会话选择 Claude 担任架构师；Claude 无额度时，主会话切到有额度的 Gemini 即可无缝继续。
   - 派单给执行层队友时，文档编写、日志采集、常规单测优先使用 `Model="flash"` 节省额度；复杂模块改动、架构审查（`ros2-arch-reviewer`）、产品方案（`ros2-product-pm`）或深度安全验收使用 `Model="inherit"`。
2. **`/swarm` 多智能体协作板模式（推荐在 Claude 有额度时启用）**：
   - 拉起团队时将 Coordinator、`ros2-arch-reviewer` 与 `ros2-product-pm` 固定为 **Claude**，其余 7 名执行工程师固定为 **Gemini**。
   - 任一成员（含 Coordinator）触发配额耗尽或限流时，通过 `swarm(action="model", ...)` 将其热切换至当前有额度的可用模型，保留全部上下文继续推进，严禁直接 `kill` 重建丢失进度。
