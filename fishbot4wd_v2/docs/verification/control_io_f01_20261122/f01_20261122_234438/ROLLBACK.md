# 回滚边界

1. 本轮仅两个生产文件：src/fishbot.cpp、src/main.cpp。Windows before/ 与Ubuntu ubuntu_before/ 已在覆盖前保存并逐文件核对SHA。
2. 如需回滚，作为同一组恢复这两个文件到对应工程，再用 /home/kiki/.platformio/penv/bin/pio run 重建；不要只还原快照类型、epoch或main调度的半组变更。
3. 不执行upload、不连接串口；firmware_f01/仅候选留证，不是板端部署授权。
4. 测试/工具/进度文档可按changes.json逐文件恢复；新增入口可停用。F09后续只改测试判据和新增边界测试，没有改Kinematics生产算法。
5. 不覆盖ROS工作空间，不动NVS/标定、地图/日志、Agent或SSH信任记录。保留本轮失败日志与旧批次证据，不整树回滚。
6. 已知回滚将恢复控制侧慢I/O和等待锁风险；不能视为安全升级。
