# fishbot_description 审计

## 文件与安装

- 源码：`/home/kiki/fishbot_ws/src/fishbot_description`。
- 安装：`/home/kiki/fishbot_ws/install/fishbot_description`。
- `ros2 pkg prefix fishbot_description` 返回安装目录。
- launch、URDF、Python broadcaster 在 install 中均为 symlink，解析后指向 `src/fishbot_description`。
- 本轮未执行构建，因为源码与 install 已由 symlink 保持一致。

## 启动机制

`description.launch.py` 只创建两个节点：

1. `robot_state_publisher`，使用 URDF 发布固定关节；
2. `fishbot_odom_tf_broadcaster`，订阅 `/odom` 并发布 `odom -> base_footprint`。

没有底盘控制、导航、SLAM、Explorer 或速度门控 action。
