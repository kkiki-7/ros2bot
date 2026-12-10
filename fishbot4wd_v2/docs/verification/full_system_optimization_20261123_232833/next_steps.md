# 下一步

按门禁顺序执行，不跳级：

1. 在 Ubuntu/ROS 环境安装或确认与现有发行版匹配的 PyYAML，并运行 python3 tools/test_mapping_checkpoint.py；用真实临时地图验证保存后校验，再做一次不启动运动的 map_saver 集成检查。
2. 在隔离 ROS_DOMAIN_ID、Gate 禁用和物理禁动条件下，运行 exploration guard 的正/负启动验证：已有任一目标节点时必须拒绝，清洁图才允许继续生成 launch；不启动底盘运动。
3. 在 Ubuntu 侧逐个比较 Windows 源与 ~/fishbot_ws/src、install 的 SHA256；确认预检脚本路径和 YDLIDAR executable。
4. 优先解决 PRE-HARDWARE-SAFETY：取得驱动器型号/原理图/供电与 EN 真值表，建立独立电机动力隔离和外部急停；未验证前不允许上电运动。
5. 在安全台架和芯片 revision/TRM/Errata 齐全后进行 PCNT bench；保持 F10 trusted/coherent 为 false，直到 exactly-once 和四路采样契约有原始数据。
6. 恢复固定提交的 PlatformIO 依赖后再构建 F03/F10 候选；记录 ELF/MAP/BIN、资源用量和新 SHA256。
7. 只有硬件安全、PCNT 台架、静态链路和运行时 ROS 证据齐全后，才规划受控运动验收。
