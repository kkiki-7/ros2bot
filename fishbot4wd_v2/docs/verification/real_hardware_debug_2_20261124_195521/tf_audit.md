# TF 审计

## 实际观测

检查了 `/tf`、`/tf_static`、端点信息，并运行现有 `tools/verify_tf.py` 进行 15 秒只读订阅：

```json
{
  "odom_count": 300,
  "scan_count": 167,
  "dynamic_tf_counts": {},
  "tf_publishers": [],
  "scan_frames": ["laser_frame"],
  "last_scan_stamp_transformable": false,
  "passed_tf": false
}
```

错误为 `odom passed to lookupTransform argument target_frame does not exist`。当前不存在 `/tf` 或 `/tf_static` 话题。

## 责任定位

现有 `fishbot_description/launch/description.launch.py` 负责启动：

- `robot_state_publisher`：发布 `base_footprint -> base_link -> laser_frame` 固定链。
- `fishbot_odom_tf_broadcaster`：从 `/odom` 发布 `odom -> base_footprint`。

本轮没有启动该 description launch，因此 TF 缺失原因已定位为 TF 发布组件未运行；没有擅自新增静态变换或修改外参。

TF 状态：**BLOCKED**。下一步需在独立、禁动的条件下启动 description 组件并重新验证，不能把当前 `/scan` PASS 直接扩展为 TF PASS。

## 20:12 复测

启动既有 `/home/kiki/fishbot4wd_v2/tools/start_description.sh` 后，节点为 `robot_state_publisher` 和 `fishbot_odom_tf_broadcaster`。`verify_tf.py` 15 秒输出：

- `odom_count=253`，`scan_count=168`；
- `dynamic_tf_counts: odom->base_footprint=299`；
- TF 发布者：`robot_state_publisher`、`fishbot_odom_tf_broadcaster`；
- `odom->base_footprint`、`base_footprint->base_link`、`base_link->laser_frame`、`base_footprint->laser_frame`、`odom->laser_frame` 均可查询；
- `base_footprint->laser_frame = [-0.09, 0, 0.145]`；
- `last_scan_stamp_transformable=true`，`passed_tf=true`，进程退出码 0。

TF 当前判定：**PASS（本轮静止观察窗口）**。该结论不代表外参已重新实测，也不代表 SLAM/Nav2 或运动通过。
