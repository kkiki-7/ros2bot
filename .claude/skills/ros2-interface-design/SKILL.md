---
name: ros2-interface-design
description: 当需要新增或修改跨包 ROS 2 Topic、Service、Action、参数契约或 TF 坐标系连接关系时使用此技能，确保接口变更零冲突落地。
---

# ROS 2 跨包接口与契约变更 SOP

当任意专家需要新增/修改 `.msg`、`.srv`、`.action`、核心话题名、QoS 策略或 TF 父子关系时，必须走以下 RFC 流程。

## 步骤

1. **检查影响范围**：
   - 先查阅 `team/ARCHITECTURE_CONTRACTS.md`，列出该接口的所有发布者、订阅者、服务端、客户端与配置文件（`.yaml` / `.launch.py` / 下位机固件）。
2. **先改契约，再改代码**：
   - 由 Tech Lead 批准并更新 `team/ARCHITECTURE_CONTRACTS.md`，明确消息类型、字段单位（SI 国际单位：m, rad, m/s, rad/s）、QoS（`BEST_EFFORT` 还是 `RELIABLE`）以及向后兼容策略。
3. **接口包先行编译**：
   - 由 `ros2-nav-control` 修改 `*_interfaces/`（如 [FishBotConfig.srv](file:///E:/ROS2开发/fishbot4wd_v2/extra_packages/fishbot_interfaces/srv/FishBotConfig.srv)）并同步更新 `CMakeLists.txt` 中的 `rosidl_generate_interfaces(...)` 与 `package.xml`。
4. **上下游同步适配**：
   - Tech Lead 按文件所有权分别派单给对应专家更新发布端、订阅端、YAML 参数与 `remappings`。
5. **编译与协议验证**：
   - 由 `ros2-devops-vm` 先编译接口包再编译业务包；
   - 由 `ros2-qa-safety` 执行：
     - `ros2 interface show <pkg>/<type>/<Name>` 确认新协议生成成功；
     - `ros2 topic info -v <topic>` 确认两端 `Reliability` 与 `Durability` QoS 匹配无警告。
