# 第二轮架构审查

## 继承结果

上一轮三项改动均仍在调用链中：

- save_mapping.sh 在 map_saver 成功后调用 validate_map.py。
- exploration.launch.py 在创建 Nav2/Gate/Explorer 前执行重复节点 guard。
- start_mapping/start_description/start_autonomy/start_laser 共用 ros_preflight.sh。

## 本轮发现与修复

| 模块 | 发现 | 处理 |
|---|---|---|
| 地图保存/加载 | 保存侧与 localization.launch.py 各自校验，规则不一致；加载侧只检查 image 是否存在 | 新增 fishbot_bringup.map_validation，共用 YAML、路径和 PGM/PNG 内容校验；定位加载先校验再创建 probe/launch action |
| 地图栅格 | 原先“非空”文件可只是任意字节 | 校验 PGM P2/P5 头、尺寸、maxval、样本长度；PNG 校验 IHDR、CRC、IDAT、IEND、zlib 解压长度 |
| Exploration guard | 0.3 秒发现窗口可能漏掉慢发现的重复节点 | 与 localization/mapping guard 统一为 1.5 秒、独立 rclpy Context/Executor |
| Bringup 包 | 没有 Python 包安装入口，无法让 launch 在 install 中导入共享校验模块 | 增加 fishbot_bringup Python 包和 ament_cmake_python 安装声明 |
| 任务管理/监控 | Explorer 已有显式启动/停止、超时、取消、恢复上限和状态话题；尚无统一只读健康汇总 | 本轮不重构任务状态机，保留为 P2 计划，避免引入新的 ROS 接口和运行时风险 |

## 未实施

- 没有改变 Gate、Explorer 默认状态、速度限制或授权服务。
- 没有添加多目标任务服务、自动倒车、碰撞传感器或硬件能力。
- 没有启动任何业务节点。

