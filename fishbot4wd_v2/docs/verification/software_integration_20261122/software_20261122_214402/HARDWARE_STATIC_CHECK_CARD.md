# 下一项：真实 ROS 数据链路静止联调

**本卡尚未执行。当前软件测试通过不代表真实数据通过。不允许运动。**

## 现场前置条件

- [ ] 人工确认电机驱动电源物理断开，传感器/通信供电不重新接通电机；仅车身静止不算物理禁动。
- [ ] 上述禁动成立后，仅开启 ESP32-S3 运控板、雷达网络板及雷达的传感器/通信电源。
- [ ] 回传运控板 OLED 当前 IP；如可读，回传雷达板与目标 Ubuntu IP，历史 DHCP 地址不能当作当前地址。
- [ ] 车身未搬动或滑移；场地平坦、无落差，椅子横杆/底座/线缆等低位障碍已现场清除。RViz 看不到不等于已清障。
- [ ] 现场保留看护及停车手段。不启用 Gate/Explorer、不发送目标、不操作 RViz 导航目标工具。

以下操作只在现场确认后实施。已有实例只复用，不重复启动；异常不自动重启 Agent、不刷固件。

## 终端 V：环境与现有实例

```bash
source /opt/ros/lyrical/setup.bash
source /home/kiki/fishbot_ws/install/setup.bash
export ROS_DOMAIN_ID=0
unset ROS_AUTOMATIC_DISCOVERY_RANGE
hostname
ip -br address
docker ps --filter name=micro_ros
pgrep -af 'micro_ros_agent|micro-ros-agent|ydlidar|slam_toolbox|controller_server|planner_server|velocity_gate|frontier_explorer'
ros2 node list --no-daemon
ros2 topic info /odom --verbose
ros2 service info /fishbot_config --verbose
```

预期：单个既有 Agent，正确的一组底盘节点/服务/odom 发布端点。CLI 查询不是数据持续性证明；订阅者列表中出现检查器/记录器是正常现象，应单独计算底盘订阅端点。服务 request/reply DDS 两端点不代表两个 ROS 服务端，检查器使用 Lyrical `count_services`。

发现重复底盘端点、网络地址不明或服务异常即停在本步保存输出；不得重启掩盖现场。

## 终端 L：仅当驱动不存在时启动雷达接收

```bash
source /opt/ros/lyrical/setup.bash
source /home/kiki/ydlidar_ws/install/setup.bash
export ROS_DOMAIN_ID=0
unset ROS_AUTOMATIC_DISCOVERY_RANGE
/usr/bin/python3 /home/kiki/ydlidar_ws/install/ydlidar/lib/ydlidar/ydlidar_node \
  --ros-args -p protocol:=net -p socket_port:=8889 -p laser_type:=2
```

这与既有 start_laser.sh 的驱动参数一致。此次前台启动不触发旧 supervisor 对历史 laser.log 的轮换。将终端输出另存到本轮记录目录；没有数据不能宣称雷达正常。

## 终端 D/M/N：按顺序、仅启动缺失实例

```bash
bash /home/kiki/fishbot4wd_v2/tools/start_description.sh
```

独立终端 M，确认没有 SLAM/AMCL 后：

```bash
bash /home/kiki/fishbot4wd_v2/tools/start_mapping.sh
```

独立终端 N，确认没有已有 Nav2/Gate/Explorer 后：

```bash
bash /home/kiki/fishbot4wd_v2/tools/start_autonomy.sh \
  max_linear_speed:=0.15 max_run_seconds:=60
```

以上只建立默认禁用业务栈，不调用任何使能服务，不运行 observe_autonomy.py 的 `--start`。电机物理禁动始终保留。若有已有实例，仅记录参数并复用，不执行上述重复启动。

## 终端 V：有界采集

物理禁动完成后才可带 `--physical-inhibit-confirmed`；它仅记录人工确认，不是软件急停。

```bash
source /opt/ros/lyrical/setup.bash
source /home/kiki/fishbot_ws/install/setup.bash
export ROS_DOMAIN_ID=0
unset ROS_AUTOMATIC_DISCOVERY_RANGE
RUN_ID="stationary_$(date +%Y%m%d_%H%M%S)"
/usr/bin/python3 /home/kiki/fishbot4wd_v2/tools/verify_static_chain.py \
  --seconds 30 --mode mapping --physical-inhibit-confirmed \
  --output-dir "/home/kiki/fishbot4wd_v2/docs/verification/real_static_chain_$(date +%Y%m%d)/$RUN_ID" \
  --config /home/kiki/fishbot_ws/src/fishbot_autonomy/config/navigation.yaml \
  --config /home/kiki/fishbot_ws/src/fishbot_bringup/config/slam.yaml \
  --config /home/kiki/fishbot_ws/src/fishbot_autonomy/launch/exploration.launch.py
```

- `PASS`：仅表示本轮静止观测判据满足；`motion_ready` 始终为 false。IMU 单位/轴向、地图质量、真实碰撞能力和板端保护没有因此通过。
- `FAIL`：发生非零命令、使能状态、类型/时间/频率/间隔异常、重复端点/TF、模式冲突等；保留记录，不继续实车验收。
- `BLOCKED`：缺数据、缺服务、缺参数、物理确认缺失等；未知数值为 null，不能用零代替。
- `NOT_TESTED`：没有目标时 raw 命令可以没有消息，但这不是测得零速；恢复/运动分支依然未触发。
- 退出码分别为 0/1/2（PASS/FAIL/BLOCKED）；读取 check.json 的分项，不以退出码代替现场核验。

若启动未就绪，先查看对应前台日志；采集器不负责修复、不停止机器人、不自动重试。出现任何实际移动立即现场切断驱动/急停，禁止继续软件试探。

## 回传与结论

- [ ] 整个 RUN_ID 目录：`check.json`、`messages.jsonl`、`events.jsonl`、`configs/`、`manifest.json`。
- [ ] Agent/驱动/description/SLAM/Nav2 启动日志，现有实例启动时间与实际参数。
- [ ] 车身静止、电机物理禁动、供电、运控板 IP、地面低位清障的现场记录或照片。
- [ ] RViz 地图/扫描对齐截图；该截图不能替代最大间隔和时间戳统计。
- [ ] 电量、载荷、是否搬动车身；未知项写 null 与原因。

真实静止链路全部通过后，才评估 V01—V03 的不接触恢复验收；本卡不授权运动，不自动进入 A/B、长时建图或固件烧录。
