# FishBot 模型与 TF

2026-11-16：根据用户尺寸建立模型，不再执行标定复验。

| 参数 | 当前值 | 来源 |
|---|---:|---|
| 车体长、宽 | 0.28 m、0.185 m | 用户测量 |
| 底盘高度 | 约 0.15 m | 用户近似值，暂作模型包络高度 |
| 左右轮中心距 | 0.17 m | 用户数据及原固件轮距 |
| 雷达 x | -0.09 m | 车长 / 2 - 距车头距离 = 0.14 - 0.23 |
| 雷达离地高度 | 暂按 0.145 m | 用户提供的雷达高度 |
| 雷达 y、yaw | 暂按 0、0 | 左右居中、朝前，尚未实测确认 |

base_footprint 位于车体几何中心在地面的投影，x 朝前、y 朝左、z 朝上。
base_link 位于其上方 0.075 m，所以雷达相对 base_link 的 z 是 0.070 m。
轮半径 0.03 m、轮宽 0.02 m、前后偏移 ±0.10 m 只是显示近似，不写入运控板。

## 安装与启动

主机可编辑包：`extra_packages/fishbot_description`。虚拟机源码：`~/fishbot_ws/src/fishbot_description`。

从 Windows 同步后，在 Ubuntu 执行：

```bash
chmod +x ~/fishbot_ws/src/fishbot_description/fishbot_description/odom_tf_broadcaster.py
source /opt/ros/lyrical/setup.bash
cd ~/fishbot_ws
colcon build --packages-select fishbot_description --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID=0
ros2 launch fishbot_description description.launch.py
```

也可执行 `bash ~/fishbot4wd_v2/tools/start_description.sh`。现有后台实例记录 PID 于 `~/fishbot_description.pid`，日志为 `~/fishbot_description.log`，本次未配置开机自启。不要同时启动第二个实例。

雷达安装可通过 launch 参数修改，无需改固件：

```bash
ros2 launch fishbot_description description.launch.py laser_x:=-0.09 laser_y:=0.0 laser_z:=0.145 laser_yaw:=0.0
```

`laser_z` 是扫描平面离地高度，yaw 单位为弧度。模型不需要 xacro。

## TF 所有权

```text
odom                   /odom 转发节点动态发布，沿用原消息时间戳和姿态
└── base_footprint
    └── base_link      robot_state_publisher 发布固定变换
        ├── laser_frame
        └── 四个固定车轮模型
```

`map -> odom` 由后续 slam_toolbox 或 AMCL 提供，不能补成静态变换。
若以后使用 EKF 发布 `odom -> base_footprint`，应关闭本包的 odom TF 转发节点。

## 本次验证

包编译成功，robot_state_publisher 和 odom TF 转发节点已运行。
15 秒检查内收到 300 条 `odom -> base_footprint` 变换（约 20 Hz），通过完整 `odom -> laser_frame` 链查询，组合安装位置为 `[-0.09, 0, 0.145]`。

```bash
source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=0
/usr/bin/python3 ~/fishbot4wd_v2/tools/verify_tf.py
```

验证期间未收到 `/scan`，因此尚未验证扫描点云的实际朝向或扫描时间戳对应的 TF；下一步须恢复雷达数据，再接入 SLAM。检查脚本的 `passed_tf` 仅代表 TF 与里程计链检查通过。
