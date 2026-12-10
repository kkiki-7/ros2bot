# 实施记录

## 已修改文件

### 地图校验

- tools/mapping_checkpoint.py
  - 新增 validate_map_yaml()。
  - 校验 YAML 可解析、根类型、image、正且有限的 resolution、三元素有限 origin、可选阈值和 mode。
  - 解析真实路径后要求图像位于 checkpoint 目录内且非空，拒绝路径逃逸和坏链接。
  - 归档重写时保留相对路径，不再把嵌套图像错误改写为仅 basename。
- tools/validate_map.py
  - 新增无 ROS 的命令行校验入口，输出 JSON PASS/FAIL。
- tools/save_mapping.sh
  - map_saver 成功后调用校验；缺少 ROS setup、map_saver 或 Python 时提前报出明确路径错误。

### 启动防护

- extra_packages/fishbot_autonomy/launch/exploration.launch.py
  - 新增 _guard_existing_nodes 和 OpaqueFunction。
  - 启动前发现 controller、planner、BT、lifecycle manager、Gate 或 Explorer 同名节点即拒绝创建任何本次 launch 节点。
  - 默认速度、Gate/Explorer 行为和 remapping 未改变。
- tools/ros_preflight.sh
  - 新增共享只读预检：ROS setup、workspace install、Python 解释器、可选雷达 executable。
- tools/start_mapping.sh、start_description.sh、start_autonomy.sh、start_laser.sh
  - 复用共享预检；launch 命令、domain 0、端口和 supervisor 逻辑保持不变。

### 测试

- tools/test_mapping_checkpoint.py
  - 新增 malformed YAML、非法 resolution、缺失 image、非有限 origin 测试；无 PyYAML 时显式 skip。
- tools/test_exploration_guard.py
  - 新增无 ROS runtime 的清洁图/重复 Gate 两个单元测试。

## 回滚

无 Git 元数据；使用 baseline.json 中修改前 SHA256 和本报告中的修改后 SHA256 进行人工回滚。回滚前应保留本 RUN 目录，不应覆盖历史报告。
