# SLAM 审计

## 启动命令

```bash
nohup bash /home/kiki/fishbot4wd_v2/tools/start_mapping.sh \
  publish_description:=false rviz:=false \
  >/tmp/real_hardware_debug_3_slam.log 2>&1 &
```

实际进程：`async_slam_toolbox_node`，节点名 `/slam_toolbox`。

## 配置与端点

- `mode=mapping`
- `scan_topic=/scan`
- `odom_frame=odom`
- `base_frame=base_footprint`
- `map_frame=map`
- `restamp_tf=true`
- `minimum_time_interval=0.1`
- `transform_timeout=0.3`
- `/slam_toolbox` lifecycle：`active [3]`
- `/slam_toolbox` 订阅 `/scan`，发布 `/map`、`/map_metadata` 和 `/tf`

## 队列与时间专项诊断

- 运行时参数转储确认：`scan_queue_size=1`、`minimum_time_interval=0.1`、`transform_timeout=0.3`、`throttle_scans=1`、`use_sim_time=false`。
- 工程配置 `extra_packages/fishbot_bringup/config/slam.yaml` 未显式设置 `scan_queue_size`；该值来自当前安装版本的运行时默认值，不能据此声称已完成修复。
- `/scan` 实测约 `11.2 Hz`，帧间隔约 `0.066–0.114 s`；因此输入帧间隔有时小于 `0.1 s`，与最小处理间隔及单元素过滤队列存在直接时间关系。
- `/scan` 发布端为 `RELIABLE/KEEP_LAST(10)`，SLAM 订阅端为 `BEST_EFFORT/KEEP_LAST(5)`；QoS 不同但当前已建立订阅，不能单凭 QoS 差异认定为根因。
- 日志累计约 `172` 条 `queue is full`，约 `4` 条“timestamp earlier than all the data in the transform cache”。
- `use_sim_time=false` 且没有 `/clock` 话题，排除“误启用仿真时钟”这一项。
- `odom -> laser_frame` 在当前扫描时间戳可查询；因此存在持续丢帧/过旧 TF 记录，但不能归因于完全缺失 TF。

## 诊断结论

当前最有证据支持的机制是“输入约 11.2 Hz + `minimum_time_interval=0.1 s` + 运行时 `scan_queue_size=1`”导致过滤队列容易满；TF 缓存过旧记录说明还存在启动/时序边界。尚未通过 A/B 重启或参数变更证明各因素的独立贡献，本轮不修改参数。

## 观察

`/map` publisher 为 1，QoS 为 RELIABLE + TRANSIENT_LOCAL；地图样本已包含已知、空闲和占用栅格。`/scan` 与 `odom -> laser_frame` 的时间戳探针通过，但 SLAM 内部仍有 message filter 队列满日志，说明节点启动不等于所有扫描已被有效处理。
