# URDF 坐标系审计

## 实际定义

- `base_footprint` link 存在。
- `base_link` link 存在。
- `laser_frame` link 存在。
- `base_footprint_to_base_link` fixed joint：`xyz=(0, 0, 0.075)`，单位四元数。
- `base_link_to_laser_frame` fixed joint：URDF 原始 `xyz=(-0.090, 0, 0.070)`，单位四元数。
- launch 参数将雷达离地高度设为 `0.145 m`，并把 `base_link` 高度 `0.075 m` 扣除，因此运行时 `base_footprint -> laser_frame` 为 `(-0.09, 0, 0.145)`。
- 四个车轮 link/joint 均存在且类型为 fixed。

这些数值来自当前 URDF 与 launch 参数；本轮没有重新测量或修改硬件外参。
