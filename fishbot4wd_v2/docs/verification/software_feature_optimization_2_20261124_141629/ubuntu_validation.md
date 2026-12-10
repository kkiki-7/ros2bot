# Ubuntu 离线验证

- Ubuntu VM：192.168.1.126
- SSH：BatchMode 只读连接成功；主机密钥与 Windows 已有记录匹配。
- ROS：/opt/ros/lyrical/setup.bash 存在。
- Python/PyYAML：Python 3.14.4，PyYAML 6.0.3。
- 工作空间路径：/home/kiki/fishbot4wd_v2、/home/kiki/fishbot_ws/src、/home/kiki/fishbot_ws/install、/home/kiki/ydlidar_ws/install 均存在。
- 运行时图：ros2 node list 为空；ros2 topic list 仅 /parameter_events、/rosout。已存在 micro-ROS Agent 进程，未重启、未停止。
- Ubuntu 当前源码/安装版本仍是上一轮旧版本：`~/fishbot4wd_v2/tools/mapping_checkpoint.py` SHA256 为 `6deede2eaeec47535d4cec41b06e6149f187bcada97d81d9ce0697b974aea1ba`；`validate_map.py` 不存在；Ubuntu src/install exploration SHA 为 `ebcaa9137ac53ceccfdd532c9a7bfbbf42c4638ef715dd36564f89cac808c033`，localization SHA 为 `4acfde66cbdc3659cafc0a39024db9d02a0d2258f44c18f2ebbc0958d781ec77`。不能视为部署了本轮改动。
- 临时验证目录：/tmp/fishbot_feature_opt2，不属于工程 workspace。

## 临时目录测试

| 检查 | 结果 |
|---|---|
| PyYAML 地图测试 | PASS，12/12 |
| Exploration guard mock | PASS，2/2 |
| Python py_compile | PASS |
| fishbot_autonomy + fishbot_bringup 联合临时 colcon build | PASS；按依赖顺序构建 |
| fishbot_autonomy launch --show-args | PASS；只解析参数，未启动节点 |
| 临时 src/install SHA | PASS；共享模块和 localization launch 源/安装一致 |

这些结果验证的是 /tmp/fishbot_feature_opt2，不是 /home/kiki/fishbot_ws/install。

