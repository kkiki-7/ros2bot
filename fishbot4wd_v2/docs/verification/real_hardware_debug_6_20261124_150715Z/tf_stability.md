# TF 稳定性

## 发布者归属

- `/tf_static`：`robot_state_publisher` 发布，负责描述中的固定边 `base_footprint -> base_link` 与 `base_link -> laser_frame`。
- `/tf`：`fishbot_odom_tf_broadcaster` 发布里程计边 `odom -> base_footprint`；`slam_toolbox` 发布 `map -> odom`。
- `/tf` 还有来自 `robot_state_publisher` 的动态关节变换端点；本轮关注的固定雷达链按 `/tf_static` 查询。

## 持续查询

主 300 秒低频 TF 查询器每 0.25 秒查询一次，`map -> odom` 成功 1140/1143，成功率 99.74%；3 次失败出现在探针启动初始缓冲尚未建立时，随后各进度点持续成功。补充 60 秒窗口查询结果：

| 变换 | 成功/查询 | 成功率 | 时间戳倒退 | 动态时间差（本机 ROS now - TF stamp） |
|---|---:|---:|---:|---|
| `odom -> base_footprint` | 227/227 | 100% | 0 | 均值约 +0.046 s，峰值 +0.240 s |
| `base_footprint -> base_link` | 226/227 | 99.56% | 0 | 固定变换，不用动态延迟判定 |
| `base_link -> laser_frame` | 226/227 | 99.56% | 0 | 固定变换，不用动态延迟判定 |
| `odom -> laser_frame` | 226/227 | 99.56% | 0 | 均值约 +0.046 s，峰值 +0.240 s |
| `map -> odom` | 226/227 | 99.56% | 0 | `ROS now - stamp` 均值 -0.282 s、最大值 -0.241 s；平均领先约 282 ms，至少领先 241 ms；最大领先量未从汇总值确定 |

补充窗口各边的单次失败都发生在 TF listener 启动的首次查询；其后查询持续成功。动态边没有观察到时间戳倒退。

## 判定

坐标变换在查询层面可用，但 `map -> odom` 存在未来时间戳偏差证据。归档日志中的旧缓存错误持续在主观察窗口之外复现；最新一条 scan stamp 比日志事件时间约早 0.905 秒，早期记录约早 0.301 秒。偏差并非固定常量，需厘清 scan、odom TF 和 SLAM restamp 的时钟/时间语义；目前不据此断定具体根因。TF 时间一致性状态为 `PARTIAL`。
