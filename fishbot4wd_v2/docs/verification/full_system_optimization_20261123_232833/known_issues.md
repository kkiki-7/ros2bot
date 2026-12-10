# 已知问题与风险

## 仍未解决

1. 没有独立且经验证的电机电气禁动路径；软件发布零速不等于切断动力。
2. F10 legacy PCNT 多次越限、事件合并、ISR 延迟、四路一致快照和 exactly-once 仍无证明，trusted=false/coherent=false 必须保持。
3. F03 独立人工授权输入、操作者身份和防重放仍无板端证据。
4. ESP32-S3 固件完整构建、ASan/UBSan、C++ 测试和 ROS 2 构建仍受环境阻塞。
5. Ubuntu 源/install parity、Agent/雷达运行时和真实端点未核实。
6. YDLIDAR 单平面雷达对雷达扫描平面以下障碍存在盲区；软件校验不能替代碰撞传感器。
7. 地图保存增强已写入 Windows 工程，但必须在具有 PyYAML/Nav2 的 Ubuntu 工作空间做一次实际 map_saver 集成验证。
8. 启动冲突 guard 依赖 ROS graph discovery；本轮仅 mock 测试，需在隔离 ROS domain 运行一次正/负集成测试。

## 新增代码注意事项

- tools/save_mapping.sh 现在在 map_saver 成功后执行 Python 校验；若目标 Ubuntu 的 Python 环境没有 PyYAML，会明确失败而不会误报保存成功。
- 启动预检会故意在缺少 setup/install/executable 时拒绝启动；这可能暴露此前被底层 source 错误掩盖的部署问题。
