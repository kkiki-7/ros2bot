# FishBot 4WD 实车验证执行方案（修正版）

**【修补】** 本次七点修补仅修改本文、离线统计脚本和对应离线测试。观测脚本沿用已有版本；launch、navigation.yaml、slam.yaml、velocity_gate.py、底盘固件不改，也不启动实车。

**【修补】** 下文diff仅在对应实测条件触发后使用。Windows项目中的更新脚本需先同步到Ubuntu的`/home/kiki/fishbot4wd_v2/tools/`；本轮未远程部署，未执行实车命令。

本次文件：

- 方案：`E:/ROS2开发/fishbot4wd_v2/docs/audits/robot_health_20261119/EXECUTION_PLAN.md`
- 观测：`E:/ROS2开发/fishbot4wd_v2/tools/observe_autonomy.py`
- 完整统计脚本：`E:/ROS2开发/fishbot4wd_v2/tools/analyze_autonomy_run.py`
- 离线回归：`E:/ROS2开发/fishbot4wd_v2/tools/test_autonomy_analysis.py`

**【修补】** 本轮验证：19项离线回归通过，修改后的Python脚本语法检查通过；文档所嵌统计脚本与实际文件逐字一致。未做Ubuntu ROS集成运行或实车试跑；launch、navigation.yaml、slam.yaml、velocity_gate.py、观测脚本和底盘关键源码的SHA256均保持不变。

## 1. 启动后参数核验

**【修正】** 以下命令使用不同 Ubuntu 终端；launch、echo、hz 都可能持续占用终端，不能把它们当作会自动退出的顺序命令。每个终端先执行：

```bash
source /opt/ros/lyrical/setup.bash
source /home/kiki/fishbot_ws/install/setup.bash
export ROS_DOMAIN_ID=0
mkdir -p /home/kiki/fishbot_runs
```

现场沿用已确认的平坦环境，移除雷达扫描平面以下的椅子横杆等低障碍，保持有人看护。先确认 Agent、雷达、description 已运行；本方案不重启它们。

```bash
ros2 node list
ros2 topic info /scan --verbose
ros2 topic info /odom --verbose
/usr/bin/python3 /home/kiki/fishbot4wd_v2/tools/observe_autonomy.py --help
/usr/bin/python3 /home/kiki/fishbot4wd_v2/tools/analyze_autonomy_run.py --help
```

预期脚本帮助中分别存在 `--max-run-seconds`、`--probe-only`；否则先同步脚本。已有导航实例时，先调用本节末尾的两个关闭服务，再到该实例的原启动终端 Ctrl+C，确认子节点退出；不要重复启动，也不要广泛 pkill ROS。

终端 M：仅当 SLAM 尚未运行时启动，保持前台：

```bash
bash /home/kiki/fishbot4wd_v2/tools/start_mapping.sh
```

终端 N：直接启动阶段 A 所需的禁用态导航，保持前台。第 2 节继续使用此实例：

```bash
bash /home/kiki/fishbot4wd_v2/tools/start_autonomy.sh \
  max_linear_speed:=0.15 max_run_seconds:=300 \
  2>&1 | tee /home/kiki/fishbot_runs/nav_A_015.log
```

**【修补】** 点1：终端 N 的 launch 前台阻塞是正常状态，核验必须在独立终端 V 执行。先运行以下有30秒上限的等待片段；不要执行不带时限的无限循环：

```bash
if timeout --kill-after=2s 30s bash -c '
  until ros2 param get /controller_server FollowPath.desired_linear_vel 2>/dev/null; do sleep 1; done
'; then
  echo 'controller_server 参数服务已就绪，继续下方核验'
else
  echo 'controller_server 未就绪：停止试跑，检查终端 N 日志' \
    | tee -a /home/kiki/fishbot_runs/readiness.log
fi
```

**【修补】** 等待超过30秒仍未成功返回时，记录“controller_server 未就绪”，停止后续核验与试跑，查终端 N 的启动日志；不得把未就绪误判为参数未生效。`--kill-after=2s` 只用于终止卡住的CLI，不能延长运动测试。只有等待成功才执行下方命令；B轮重启导航后同样先等待：

```bash
ros2 param get /controller_server FollowPath.desired_linear_vel
ros2 param get /fishbot_velocity_gate max_linear_speed
ros2 param get /controller_server FollowPath.use_regulated_linear_velocity_scaling
ros2 param get /fishbot_velocity_gate max_angular_speed
ros2 param get /fishbot_velocity_gate max_run_seconds
ros2 param get /fishbot_frontier_explorer max_run_seconds
ros2 lifecycle get /slam_toolbox
ros2 lifecycle get /controller_server
ros2 lifecycle get /planner_server
ros2 lifecycle get /bt_navigator
ros2 topic info /speed_limit --verbose
ros2 topic info /autonomy/cmd_vel_raw --verbose
ros2 topic info /cmd_vel --verbose
```

**【修正】** 四个核心参数的预期分别是 `0.15`、`0.15`、`false`、**以实际值为基线记录，不预设**。先记录角速度实际返回值，后续 A/B 均与该值比较。源码当前默认值与允许上限不是同一概念，不能把 0.30 当作实际运行值。

其余判据：

- gate/explorer 时限均为 300；四个生命周期节点均为 active。
- `/autonomy/cmd_vel_raw` 唯一发布者为 `/controller_server`，类型 `geometry_msgs/msg/TwistStamped`。
- `/cmd_vel` 唯一发布者为 `/fishbot_velocity_gate`，类型 `geometry_msgs/msg/Twist`；禁用时持续发布零速度是正常现象。
- `/speed_limit` 初始无发布者；话题不存在也记为“初始无发布者”。出现发布者则记录节点、参数及限速来源，查清后再试跑。

在 V 终端依次作有时限的静止检查（timeout 到时退出码 124 不代表节点故障）：

```bash
timeout 15 ros2 topic hz /scan --qos-reliability best_effort
timeout 15 ros2 topic hz /odom --qos-reliability best_effort
timeout 10 ros2 run tf2_ros tf2_echo odom base_footprint
timeout 10 ros2 run tf2_ros tf2_echo odom base_link
timeout 10 ros2 run tf2_ros tf2_echo map base_footprint
```

预期 `/scan` 约 10–11 Hz、`/odom` 约 20 Hz，TF 连续无跳变或持续外推错误。平均频率合格还需结合门控确认没有 scan/odom/TF 过期。

**【修正】** 在正式试跑前生成不启用运动的真实 JSON，解决“第一次试跑前还没有 A 日志”的字段探测问题：

```bash
/usr/bin/python3 /home/kiki/fishbot4wd_v2/tools/observe_autonomy.py \
  --seconds 12 --output /home/kiki/fishbot_runs/preflight.json
/usr/bin/python3 /home/kiki/fishbot4wd_v2/tools/analyze_autonomy_run.py \
  --probe /home/kiki/fishbot_runs/preflight.json --probe-only
```

预期 gate 的 `enabled=false`、`health_reason=""`，`last_command=[0,0]`；JSON 包含 `gate`、`gate_samples`、`cmd_vel_samples`，采样行包含 `t_s` 和 `phase`。预采样的 `t_s=null/phase=preflight` 是正常值，不用于运动统计。

任一硬检查失败：不运行 `--start`，保存返回值，依次检查安装路径、实际 launch 参数、重复发布者和 TF/通信。关闭命令：

```bash
ros2 service call /autonomy/explore std_srvs/srv/SetBool '{data: false}'
ros2 service call /autonomy/enable_motion std_srvs/srv/SetBool '{data: false}'
```

## 2. 阶段 A：0.15 m/s 低速基线（3–5 分钟）

**【修补】** **点2硬规则：controller 返回0.25、gate返回0.15时，覆盖只到了gate；RPP仍按0.25规划，再被裁为0.15，A基线立即作废。必须停止A，先修 `/home/kiki/fishbot_ws/src/fishbot_autonomy/launch/exploration.launch.py` 的参数同源传递，重启后两条param get都为0.15方可进入A；禁止在混合状态下跑基线。** 本轮只补充作废规则，不直接修改launch。

**【修正】** 本阶段复用第 1 节的导航实例，不再 launch 一次。正式运行前必须重新执行：

```bash
ros2 param get /controller_server FollowPath.desired_linear_vel
ros2 param get /fishbot_velocity_gate max_linear_speed
ros2 param get /fishbot_velocity_gate max_angular_speed
```

两层线速度都必须为 `0.15`，角速度须等于记录的基线。若 controller 不是 0.15，A 基线无效；常见情形是 RPP 仍请求 0.25、被 gate 裁为 0.15。先修 launch 参数传递，再继续。

**【修正】** 当前本地源码已同源传递；若 Ubuntu 实际不符，检查 `/home/kiki/fishbot_ws/src/fishbot_autonomy/launch/exploration.launch.py` 和安装后的实际文件：

```bash
ros2 pkg prefix --share fishbot_autonomy
readlink -f /home/kiki/fishbot_ws/install/fishbot_autonomy/share/fishbot_autonomy/launch/exploration.launch.py
```

修复方向仅为确保同一个 `ParameterValue(LaunchConfiguration("max_linear_speed"), value_type=float)` 同时传到 controller 的 YAML 后覆盖字典 `FollowPath.desired_linear_vel`，以及 gate 的 `max_linear_speed`；不重复修改已正确的本地文件。

两个监测终端分别运行（每个终端一条）：

```bash
timeout 320 ros2 topic echo /autonomy/gate_status \
  | tee /home/kiki/fishbot_runs/gate_status_A_015.log
```

```bash
timeout 320 ros2 topic echo /autonomy/exploration_status \
  | tee /home/kiki/fishbot_runs/exploration_status_A_015.log
```

终端 V 最后运行：

```bash
/usr/bin/python3 /home/kiki/fishbot4wd_v2/tools/observe_autonomy.py \
  --start --seconds 304 --max-run-seconds 300 \
  --output /home/kiki/fishbot_runs/A_015.json \
  | tee /home/kiki/fishbot_runs/observer_A_015.log
```

**【修正】** launch 的 300 s 才是运动时限；observer 多留 4 s 收集到期状态，不会延长门控时限。观测脚本在启用前只读核对两节点实际时限与 `--max-run-seconds`，不相符则拒绝启用，绝不把 `--seconds` 当成实际 launch 时限。

观察：同一墙面有无新增重影/错位、scan 是否贴合地图、scan/odom/TF 是否稳定、现场车身是否实际移动、gate/exploration 停车原因。若 0.15 已明显漂移，停止并进入第 5 节里程计/SLAM 排查，不进入 B。

结束后确认停车、保存地图（新文件名避免覆盖）：

```bash
ros2 service call /autonomy/explore std_srvs/srv/SetBool '{data: false}'
ros2 service call /autonomy/enable_motion std_srvs/srv/SetBool '{data: false}'
timeout 5 ros2 topic echo /cmd_vel --once
bash /home/kiki/fishbot4wd_v2/tools/save_mapping.sh "mapping_A_015_$(date +%Y%m%d_%H%M%S)"
```

预期两个关闭服务 success=true、`/cmd_vel` 全零，并以现场观察确认车已停。

## 3. 阶段 B：0.25 m/s 目标速度（5–10 分钟）

**【修正】** A 停车保存后，在终端 N Ctrl+C 结束该轮导航并确认节点退出。为公平比较，另存 A 后关闭终端 M 中该轮 SLAM；把车放回标记起点，重新启动同一 mapping 命令建立新图。不要搬动车身后继续沿用未核对的旧 map→odom，也不要把 A 充分探索后的地图作为 B 的建图起点。

**【修补】** 点3：记录本次重启时间，终端M的新SLAM启动后、进入B运动前，在独立终端V确认新地图来源：

```bash
date --iso-8601=seconds | tee /home/kiki/fishbot_runs/slam_check_B_025.log
ros2 topic info /map --verbose \
  | tee /home/kiki/fishbot_runs/map_publishers_B_025.log
pgrep -af async_slam_toolbox_node \
  | tee -a /home/kiki/fishbot_runs/slam_check_B_025.log
ps -eo pid,lstart,etime,args | grep '[a]sync_slam_toolbox_node' \
  | tee -a /home/kiki/fishbot_runs/slam_check_B_025.log
```

**【修补】** 判据：`/map`唯一发布者对应新启动的`/slam_toolbox`，记录该实例PID和启动时间，确认A轮旧进程已退出。ROS发布者信息本身不含系统PID，必须与新进程记录交叉核对，不能仅凭相同节点名判定新实例。刷新RViz的Map或当前`/map_cloud`显示，确认新地图已重置、无A轮残留轮廓；若RViz仅有缓存，先关闭再开启对应显示项核对。无法确认就保存实际发布者信息并暂停B，排查旧SLAM/可视化节点残留。

终端 N：

```bash
bash /home/kiki/fishbot4wd_v2/tools/start_autonomy.sh \
  max_linear_speed:=0.25 max_run_seconds:=600 \
  2>&1 | tee /home/kiki/fishbot_runs/nav_B_025.log
```

在 V 终端重新执行第 1 节全部硬检查。两层线速度预期均为 0.25、曲率调节为 false、角速度等于 A 基线、gate/explorer 时限均为 600。

**【修补】** 点5：先记录`/speed_limit`实际发布者及QoS，再在独立终端持续监听；初始无发布者时也记录“无发布者，QoS待发现”：

```bash
ros2 topic info /speed_limit --verbose \
  | tee /home/kiki/fishbot_runs/speed_limit_qos_B_025.log
```

```bash
timeout 600 ros2 topic echo /speed_limit nav2_msgs/msg/SpeedLimit \
  | tee /home/kiki/fishbot_runs/speed_limit_B_025.log
```

**【修补】** echo不硬编码QoS，使用CLI默认的发布者QoS匹配；不得在确认QoS之前硬编码`best_effort`。若`info`已显示reliable发布者而默认echo仍收不到，在该监听终端Ctrl+C后补充下列命令，保留第一段日志；排查期间不延长B的运动时限：

```bash
timeout 600 ros2 topic echo /speed_limit nav2_msgs/msg/SpeedLimit \
  --qos-reliability reliable \
  | tee -a /home/kiki/fishbot_runs/speed_limit_B_025.log
```

**【修补】** 显式消息类型使初始没有发布者时也能等待；运行中新发现发布者后重新执行info记录实际QoS，需要时重启默认echo重新发现。监听启动后立即试跑；observer另存整段`speed_limit_samples`（含接收时间、限速、发布节点），辅助对齐CLI监听边界。运行中一旦出现发布，另开终端执行并保存：

```bash
ros2 topic info /speed_limit --verbose \
  | tee -a /home/kiki/fishbot_runs/speed_limit_publishers_B_025.log
```

两个状态监测终端分别执行（每个终端一条）：

```bash
timeout 620 ros2 topic echo /autonomy/gate_status \
  | tee /home/kiki/fishbot_runs/gate_status_B_025.log
```

```bash
timeout 620 ros2 topic echo /autonomy/exploration_status \
  | tee /home/kiki/fishbot_runs/exploration_status_B_025.log
```

V 终端最后执行：

```bash
/usr/bin/python3 /home/kiki/fishbot4wd_v2/tools/observe_autonomy.py \
  --start --seconds 604 --max-run-seconds 600 \
  --output /home/kiki/fishbot_runs/B_025.json \
  | tee /home/kiki/fishbot_runs/observer_B_025.log
```

**【修正】** 稳定段 `/cmd_vel.linear.x` 中位数判据：

- 排除起步前 2 s、`abs(angular_z)>0.05 rad/s` 的转弯段、gate 障碍/保护段、末尾正常超时段；gate 状态缺失或超过 1.5 s 的样本不用于认证稳定段。
- **【修补】** 点4：先看`stable_sample_count`；只有数量≥30才应用中位数判据。足量时中位数 **≥0.22 m/s**：命令速度达标；**<0.20 m/s**：进入第6节区分控制器请求低速、gate裁剪或持续保护；**0.20–<0.22**：边界结果，记录并复查。
- 以上是速度命令判据；实际底盘是否达到该速度，还需对照 `/odom`、轮速和现场移动。稳定段样本不足时不宣布达标。

结束后按 A 的关闭流程确认停车，保存 `mapping_B_025_时间戳`，再统计：

```bash
ros2 service call /autonomy/explore std_srvs/srv/SetBool '{data: false}'
ros2 service call /autonomy/enable_motion std_srvs/srv/SetBool '{data: false}'
bash /home/kiki/fishbot4wd_v2/tools/save_mapping.sh "mapping_B_025_$(date +%Y%m%d_%H%M%S)"
/usr/bin/python3 /home/kiki/fishbot4wd_v2/tools/analyze_autonomy_run.py \
  --probe /home/kiki/fishbot_runs/B_025.json --target-speed 0.25
```

**【修补】** 点4统计后首先读取`stable_sample_count`。若<30，先检查状态话题频率：

```bash
timeout 15 ros2 topic hz /autonomy/gate_status
```

**【修补】** 若频率<0.8 Hz，记录“样本不足，速度结论不可确认”，优先排查gate状态发布/接收；不能因小样本中位数低就判速度未达标。若≥0.8 Hz但仍不足30，核对直行段时长、转弯与保护段占比，补足稳定样本后再判读。无频率输出也记为不可确认，不按0 Hz或速度失败下结论。脚本始终输出`stable_sample_count`，数量不足时明确提示，并优先覆盖达标/未达标结论。

漂移或转弯拉伸较 A 明显恶化，进入第 5 节；仍走走停停，进入第 6 节。

## 4. 阶段 C：效率、停车与 JSON 统计

```bash
/usr/bin/python3 /home/kiki/fishbot4wd_v2/tools/analyze_autonomy_run.py \
  --probe /home/kiki/fishbot_runs/A_015.json --target-speed 0.15 \
  | tee /home/kiki/fishbot_runs/analysis_A_015.log
/usr/bin/python3 /home/kiki/fishbot4wd_v2/tools/analyze_autonomy_run.py \
  --probe /home/kiki/fishbot_runs/B_025.json --target-speed 0.25 \
  | tee /home/kiki/fishbot_runs/analysis_B_025.log
```

**【修正】** 统计脚本先打印顶层和 gate 首元素 keys；每个必需字段取值前检查，缺失则输出“字段 X 不存在，实际可用字段：…”。兼容别名命中时明确输出“字段名已按实际 JSON 调整”；无法确定的字段输出 null，不猜字段或伪造为零。旧 JSON 没有时间样本时，停车/中位数结论不可确认。

**【修正】** 同一连续非空 gate 原因段计一次停车，原因在阻塞期间切换另记 `gate_reason_switch_count`；持续零指令 ≥0.5 s 的段另列 `cmd_zero_segment_count`，帮助识别控制器主动给零。gate 约 1 Hz，短于状态采样间隔的保护事件可能漏记，不能把 gate 原因段数当作全部物理停车数。

**【修正】** 正常超时与异常分离：新 JSON 的 `run_start_unix_s`、相对起点 `t_s`、实际 `max_run_seconds`、`elapsed_s`、终止原因共同留证。默认最后 1 s 起进入超时窗口；只有时限确实到达且原因为 disabled/明确时间预算结束的末尾停止才归为“正常超时”。启动前 preflight、清理阶段 cleanup 不计异常；提前停止不按“最后几秒”误排除，末尾仍发生的 scan/TF 故障也不掩盖。分别输出 `timeout_stop_count`、`abnormal_stop_count`、`abnormal_stop_reasons`。

对照表（由现场与 JSON 填入，不预填结果）：

| 指标 | A 0.15 | B 0.25 |
|---|---|---|
| 达到同一标记区域/已知面积的时间 | 记录 | 记录 |
| 实际运行 elapsed_s | 记录 | 记录 |
| 稳定段中位数/有效样本数 | 记录 | 记录 |
| **【修补】** stable_sample_sufficient / 样本不足提示 | ≥30才判读 | ≥30才判读 |
| known_area_delta_m2 | 记录 | 记录 |
| timeout_stop_count / abnormal_stop_count | 记录 | 记录 |
| cmd_zero_segment_count / gate_reason_switch_count | 记录 | 记录 |
| run_maximum_odom_displacement_m | 记录 | 记录 |
| 重影、墙体错位、转弯拉伸 | 记录 | 记录 |

`maximum_odom_displacement_m` 是离起点最大距离，不是累计路程；`nonzero_command_count` 也不是已行驶距离。地图已知面积增量只是效率辅助指标。若两轮都未完成同一区域，不能直接用 300/600 s 推断效率；用同一目标面积达到时间或对照图补充判定。

**【修正】** 完整可运行脚本如下，Ubuntu 保存路径为 `/home/kiki/fishbot4wd_v2/tools/analyze_autonomy_run.py`：

```python
#!/usr/bin/env python3
"""Offline statistics for observe_autonomy.py JSON; never imports ROS."""
import argparse
from bisect import bisect_right
from collections import Counter
import json
import math
from pathlib import Path
from statistics import median


# **【修补】** 点4：稳定样本少于30时只展示统计量，不下速度达标结论。
MIN_STABLE_SAMPLES = 30


def numeric(value):
    try:
        result = float(value) if not isinstance(value, bool) else math.nan
    except (TypeError, ValueError, OverflowError):
        return None
    return result if math.isfinite(result) else None


class Fields:
    def __init__(self):
        self.notices = set()

    def get(self, obj, name, *aliases, scope="JSON"):
        for key in (name,) + aliases:
            if key in obj:
                if key != name:
                    self.notice((scope, name, key),
                                f"字段名已按实际 JSON 调整：{scope}.{name} -> {key}")
                return obj[key]
        self.notice((scope, name), f"字段 {scope}.{name} 不存在，实际可用字段：{sorted(obj)}")
        return None

    def notice(self, key, message):
        if key not in self.notices:
            print(message)
            self.notices.add(key)


def objects(value):
    return [item for item in value if isinstance(item, dict)] if isinstance(value, list) else []


def probe(data):
    print("JSON 顶层 keys:", sorted(data))
    print("gate 列表首元素 keys:",
          sorted(data["gate"][0]) if isinstance(data.get("gate"), list)
          and data["gate"] and isinstance(data["gate"][0], dict) else "不存在或为空")
    for key in ("gate_samples", "cmd_vel_samples"):
        rows = objects(data.get(key))
        print(f"{key} 首元素 keys:", sorted(rows[0]) if rows else "不存在或为空")


def timed_rows(value, fields, scope):
    rows = []
    for item in objects(value):
        t = numeric(fields.get(item, "t_s", "elapsed_s", "time_s", scope=scope))
        if t is not None and item.get("phase", "run") == "run":
            rows.append((t, item))
    return sorted(rows, key=lambda row: row[0])


def analyze(data, target_speed=None, timeout_tail=1.0):
    f = Fields()
    result = {}
    for name, aliases in (
        ("maximum_odom_displacement_m", ("max_odom_displacement_m", "odom_displacement_m")),
        ("nonzero_command_count", ("nonzero_commands", "nonzero_cmd_count")),
        ("elapsed_s", ("run_elapsed_s",)),
        ("max_run_seconds", ("run_limit_seconds",)),
    ):
        result[name] = numeric(f.get(data, name, *aliases))
    limit, elapsed = result["max_run_seconds"], result["elapsed_s"]
    if limit is not None and limit <= 0:
        limit = None
    cutoff = max(0.0, limit - timeout_tail) if limit is not None else math.inf
    terminal = data.get("termination_reason", data.get("ended_early", ""))
    reached = elapsed is not None and elapsed >= cutoff and terminal in (
        "", "time_budget_finished", "observer_duration_finished")

    gates = timed_rows(f.get(data, "gate_samples", "gate", scope="JSON"), f, "gate[]")
    valid_gates = []
    for t, row in gates:
        reason = f.get(row, "stop_reason", "reason", scope="gate[]")
        enabled = f.get(row, "enabled", "motion_enabled", scope="gate[]")
        health = f.get(row, "health_reason", scope="gate[]")
        if isinstance(reason, str):
            valid_gates.append((t, reason, enabled, health))

    # One event = one continuous blocked interval; changing reason is a switch.
    events, event, switches, previous = [], None, 0, ""
    for t, reason, enabled, health in valid_gates:
        if reason == "disabled" and t < 2:
            continue  # enable request can precede the first enabled status
        if reason != previous and reason and previous:
            switches += 1
        previous = reason
        if not reason:
            event = None
        else:
            if event is None:
                event = {"t_s": t, "reasons": set()}
                events.append(event)
            event["reasons"].add(reason)
    timeout_reasons = {"disabled", "time_budget_finished", "max_run_seconds", "timeout"}
    normal, abnormal = [], []
    for event in events:
        is_timeout = reached and event["t_s"] >= cutoff and event["reasons"] <= timeout_reasons
        (normal if is_timeout else abnormal).append(event)
    if not normal and terminal == "time_budget_finished" and reached:
        normal.append({"t_s": elapsed, "reasons": {"time_budget_finished"}})
        print("正常超时：由探索器 time_budget_finished 终止事件确认")
    reliable_stops = bool(valid_gates) and limit is not None and elapsed is not None
    result.update(
        timeout_stop_count=len(normal) if reliable_stops or normal else None,
        abnormal_stop_count=len(abnormal) if reliable_stops else None,
        abnormal_stop_reasons=dict(Counter(r for e in abnormal for r in sorted(e["reasons"])))
        if reliable_stops else None,
        gate_reason_switch_count=switches if reliable_stops else None,
    )
    if not reliable_stops:
        print("停车统计不可确认：缺少运行时间、时限或带时间戳的 gate 原因；旧日志不推算超时")
    print("停车次数按连续 gate 原因段计数；gate 约 1 Hz，短于采样间隔的停车可能漏记")

    commands = timed_rows(f.get(data, "cmd_vel_samples", "cmd_samples"), f, "cmd_vel[]")
    gate_times = [item[0] for item in valid_gates]
    stable, zeros, zero_begin, zero_last = [], 0, None, None
    for t, row in commands:
        vx = numeric(f.get(row, "linear_x", "vx", scope="cmd_vel[]"))
        wz = numeric(f.get(row, "angular_z", "wz", scope="cmd_vel[]"))
        if vx is None or wz is None or t < 2 or t >= cutoff:
            continue
        if abs(vx) < 0.0001 and abs(wz) < 0.0001:
            if zero_last is None or t - zero_last > 0.5:
                if zero_begin is not None and zero_last - zero_begin >= 0.5:
                    zeros += 1
                zero_begin = t
            zero_last = t
        else:
            if zero_begin is not None and zero_last - zero_begin >= 0.5:
                zeros += 1
            zero_begin = zero_last = None
        index = bisect_right(gate_times, t) - 1
        if index < 0 or abs(wz) > 0.05:
            continue
        gt, reason, enabled, health = valid_gates[index]
        # Missing/stale/blocked gate data cannot establish a stable segment.
        if t - gt <= 1.5 and reason == "" and enabled is True and health == "":
            stable.append(vx)
    if zero_begin is not None and zero_last - zero_begin >= 0.5:
        zeros += 1
    result.update(
        cmd_zero_segment_count=zeros if commands else None,
        stable_cmd_vel_median=median(stable) if stable else None,
        stable_cmd_vel_min=min(stable) if stable else None,
        stable_cmd_vel_max=max(stable) if stable else None,
        stable_sample_count=len(stable),
    )
    # **【修补】** 点4：字段始终输出；低速或高速的小样本均不能直接判定。
    result["stable_sample_sufficient"] = len(stable) >= MIN_STABLE_SAMPLES
    if not result["stable_sample_sufficient"]:
        result["stable_sample_note"] = (
            f"样本不足，速度结论不可确认：stable_sample_count={len(stable)} < "
            f"{MIN_STABLE_SAMPLES}；先运行 ros2 topic hz /autonomy/gate_status，"
            "若 < 0.8 Hz 先排查状态发布/接收；补足稳定样本后再判读速度")
        print(result["stable_sample_note"])
    else:
        result["stable_sample_note"] = "稳定样本数达到30；可按目标速度判据判读"
    if target_speed == 0.25:
        value = result["stable_cmd_vel_median"]
        result["speed_verdict"] = (
            # **【修补】** 点4：此分支优先于0.22/0.20中位数阈值。
            "样本不足，速度结论不可确认" if not result["stable_sample_sufficient"] else
            "达标 >= 0.22 m/s" if value >= 0.22 else
            "未达标 < 0.20 m/s，进入第6节排查" if value < 0.20 else
            "边界结果 0.20–<0.22 m/s，检查门控和障碍保护")

    speed_limits = data.get("speed_limit_samples")
    result["speed_limit_message_count"] = (
        len(objects(speed_limits)) if isinstance(speed_limits, list) else None)

    maps = timed_rows(data.get("map_samples"), f, "map_samples[]")
    if len(maps) >= 2:
        areas = []
        for t, row in maps:
            known = numeric(f.get(row, "known_cells", scope="map_samples[]"))
            res = numeric(f.get(row, "resolution", scope="map_samples[]"))
            if known is not None and res is not None and res > 0:
                areas.append(known * res * res)
        if len(areas) >= 2:
            result["known_area_delta_m2"] = areas[-1] - areas[0]
    odom = timed_rows(data.get("odom_samples"), f, "odom_samples[]")
    positions = []
    for t, row in odom:
        x = numeric(f.get(row, "x", scope="odom_samples[]"))
        y = numeric(f.get(row, "y", scope="odom_samples[]"))
        if x is not None and y is not None:
            positions.append((x, y))
    if positions:
        x0, y0 = positions[0]
        result["run_maximum_odom_displacement_m"] = max(
            math.hypot(x - x0, y - y0) for x, y in positions)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--probe", required=True, type=Path)
    parser.add_argument("--probe-only", action="store_true")
    parser.add_argument("--target-speed", type=float, default=None)
    parser.add_argument("--timeout-tail", type=float, default=1.0)
    args = parser.parse_args()
    if not math.isfinite(args.timeout_tail) or args.timeout_tail < 0:
        parser.error("--timeout-tail 必须为非负有限秒数")
    try:
        data = json.loads(args.probe.read_text(encoding="utf-8-sig"))
    except (OSError, ValueError) as exc:
        parser.error(f"无法读取 JSON：{exc}")
    if not isinstance(data, dict):
        parser.error("JSON 顶层必须为对象")
    probe(data)
    if not args.probe_only:
        print(json.dumps(analyze(data, args.target_speed, args.timeout_tail),
                         indent=2, ensure_ascii=False, allow_nan=False))


if __name__ == "__main__":
    main()
```

## 5. 漂移恶化：条件触发的单变量决策树

以下步骤均先停车、保存日志与地图；每次只改变表中一项，再按相同区域和测试时长重测。没有对应实测证据时不改参数。

**【修正】** 第一步，只改同源线速度这一项，不改 YAML。结束现有导航实例后重新启动：

```bash
bash /home/kiki/fishbot4wd_v2/tools/start_autonomy.sh \
  max_linear_speed:=0.20 max_run_seconds:=300
```

核验 controller 与 gate 都为 0.20，角速度仍等于 A 基线，再复测。漂移改善则记为速度敏感；仍漂移才继续下一步。

**【修正】** 第二步先记录 SLAM CPU：

```bash
ps -eo pid,pcpu,pmem,cmd | grep '[s]lam_toolbox'
```

记录真正 `async_slam_toolbox_node` 的 PID/CPU，区分 Python launch 进程。若其单核等价占用已 >80%，不降低触发阈值，先排查 CPU 竞争或降低 RViz 等负载。`ps` 为进程平均值；可用 `pidstat -u -p 实际PID 1 10` 补充当前负载，不能以一次低读数认定有余量。

确认有余量后，先核对实际生效文件：

```bash
ros2 pkg prefix --share fishbot_bringup
readlink -f /home/kiki/fishbot_ws/install/fishbot_bringup/share/fishbot_bringup/config/slam.yaml
```

预期实际指向 `/home/kiki/fishbot_ws/src/fishbot_bringup/config/slam.yaml`；若不同，先记录真实路径，不能只改一个不生效的源码副本。以下 diff 都是待触发建议，本轮未应用：

```diff
# 文件 /home/kiki/fishbot_ws/src/fishbot_bringup/config/slam.yaml
# 条件：0.20 仍漂移且 CPU 有余量；本轮只改 distance
-    minimum_travel_distance: 0.10
+    minimum_travel_distance: 0.07
```

停车保存后重启 mapping，使配置生效；不重启 Agent/底盘、不重置标定。复测 CPU、scan/odom 频率、重影及停车；CPU 超过 80% 或丢帧/漂移恶化则恢复 0.10。只有该项结论确定后，下一轮才单独测试：

```diff
# 同一 slam.yaml；另一次试验，只改 heading
-    minimum_travel_heading: 0.10
+    minimum_travel_heading: 0.07
```

**【修正】** 第三步检查已有直线运动的 odom 与实测距离，不自动再做标定、不改固件：

```bash
timeout 5 ros2 topic echo /odom --once --qos-reliability best_effort
```

直线段起止各记录 `(x,y)`，与卷尺测得的同一段距离对照；如选择 2 m 段，计算 `sqrt((x1-x0)^2+(y1-y0)^2)`。需要数据：实测距离、odom 起止、轮速、地面/打滑情况、电池状态。无实测距离就标记“待数据”，不直接改轮径/`calib_dx`。

**【修正】** 第四步仅当漂移集中在转弯，才降低角速度。当前实际角速度为基线 `w0`；若 `w0>0.25`，目标为 0.25；若已为 0.25，可另试 0.20。先读取确认，启动参数只新增这一项：

```bash
ros2 param get /fishbot_velocity_gate max_angular_speed
# 示例仅适用于实际基线为 0.30 的情形：0.30 -> 0.25
bash /home/kiki/fishbot4wd_v2/tools/start_autonomy.sh \
  max_linear_speed:=0.20 max_angular_speed:=0.25 max_run_seconds:=300
```

文件：`/home/kiki/fishbot_ws/src/fishbot_autonomy/launch/exploration.launch.py`（只用它已有的启动参数覆盖，不改文件）。复测判据：同一转弯处重影减轻且无新增控制失败；无改善恢复记录的 `w0`。线速度和已选定的 SLAM 参数保持上轮值。

第五步，只有“全局累积错位、确实重访同一区域、日志提示当前回环候选范围不足”时才单改：

```diff
# 文件 /home/kiki/fishbot_ws/src/fishbot_bringup/config/slam.yaml
-    loop_search_maximum_distance: 3.0
+    loop_search_maximum_distance: 5.0
```

保持 do_loop_closing=true；重启 mapping 后按同一闭环路线复测全局错位和 CPU。无改善恢复 3.0；不能仅因房间大就直接扩大搜索半径。

## 6. “走走停停”专项排查

**【修正】** `hz` 只能查看发布频率，不能识别零速值；生命周期 transition_event 也不会覆盖每次 FollowPath 失败。以下持续采样命令在独立终端同时运行，每块一个终端：

```bash
timeout 60 ros2 topic hz /cmd_vel
```

```bash
timeout 60 ros2 topic echo /cmd_vel \
  | tee /home/kiki/fishbot_runs/cmd_vel_stop.log
```

```bash
timeout 60 ros2 topic echo /autonomy/cmd_vel_raw \
  | tee /home/kiki/fishbot_runs/raw_cmd_vel_stop.log
```

```bash
timeout 60 ros2 topic echo /autonomy/gate_status \
  | tee /home/kiki/fishbot_runs/gate_stop.log
```

```bash
timeout 60 ros2 topic echo /controller_server/transition_event
```

其他终端按需采集：

```bash
timeout 30 ros2 topic hz /plan
timeout 30 ros2 topic hz /local_costmap/costmap
timeout 30 ros2 topic hz /global_costmap/costmap
ros2 param get /planner_server expected_planner_frequency
ros2 param get /controller_server controller_frequency
ros2 param get /local_costmap/local_costmap update_frequency
ros2 param get /local_costmap/local_costmap publish_frequency
ros2 param get /global_costmap/global_costmap update_frequency
ros2 param get /global_costmap/global_costmap publish_frequency
ros2 param get /local_costmap/local_costmap inflation_layer.inflation_radius
ros2 param get /global_costmap/global_costmap inflation_layer.inflation_radius
```

**【修正】** 当前 BT `/home/kiki/fishbot_ws/src/fishbot_autonomy/config/exploration_tree.xml` 的 `RateController hz=1.0`；`expected_planner_frequency=5.0` 是耗时监测阈值，不会使 BT 每秒请求 5 次规划。因此 `/plan` 约 1 Hz 不能单凭该值判故障。controller 预期 15 Hz；local/global costmap 的发布频率预期约 2/1 Hz，更新频率约 8/2 Hz，两者不可混淆。

**【修补】** 点6：日志排查先做宽泛扫描，再按实际措辞收窄，不直接依赖精确表达式：

```bash
grep -Ein 'fail|timeout|took|exceeded|missed' /home/kiki/fishbot_runs/nav_B_025.log | head -50
```

**【修补】** 只有确认日志文件存在、非空、覆盖实际B运行时段，且上述宽泛扫描无输出，才可记录“日志中无明显失败（本次关键词范围）”。读取报错、空文件或单次精确grep无输出均不构成结论。出现命中后先核对实际措辞，必要时使用以下可选rg表达式进一步提取：

```bash
rg -n -i 'failed|timeout|missed|transform|progress|exceeded|planning.*took|control.*rate' \
  /home/kiki/fishbot_runs/nav_B_025.log
```

**【修补】** 如果Ubuntu没有rg，用`grep -Ein`配合现场校准后的表达式和同一日志文件；精确检索无输出时仍以宽泛扫描和原始日志为据。

判读与下一步：

- raw 请求约 0.25、输出低、gate 原因为空：核对 max_linear_speed、实际转弯、加速段及 raw/输出时间对齐；不要把加速度限制误认作 0.15 限速。
- raw 非零、输出为零、gate 有 obstacle/scan/odom/TF 原因：优先定位对应障碍或数据中断，保留保护阈值。
- raw 本身低速/零速、gate 健康：查 RPP 目标接近/转向、路径可行性、FollowPath 结果及导航日志；不直接归因于 planner。
- `/speed_limit` 有消息：关联 `speed_limit_samples`、发布节点和时间，与低速/停车段对照。
- 控制请求与反馈不符：对照 odom/轮速及电池；指令达到 0.25 不能当作底盘实速达标。
- costmap/TF 数据停更或失败：先恢复数据和 CPU，再重测；不放宽超时强迫运动。

需要反馈的最小数据：A/B 两份 JSON、两轮导航日志、speed_limit 日志、前述参数快照、相同区域完成时间、重影截图对应时间，以及实测距离（如已有）。

## 执行前一次性快照

**【修补】** **点7前置条件：快照只能在终端M的SLAM已启动、终端N的Nav2已启动且就绪，但尚未执行`observe_autonomy.py --start`之后执行。** 先在独立终端V检查：

```bash
pgrep -af async_slam_toolbox_node
```

**【修补】** 无输出立即暂停快照，记录“SLAM 未启动，快照无效”；不得从空`ps/grep`输出推断CPU有余量。存在进程还需核对第1节生命周期、`/map`发布者和Nav2参数服务，完成30秒就绪等待及被动预采样后再执行下方快照。

**【修正】** 置于阶段 A 正式 `--start` 之前；先完成第 1 节被动预采样。所有输出写入同一个文件：

```bash
{
  date --iso-8601=seconds
  ros2 param get /controller_server FollowPath.desired_linear_vel
  ros2 param get /fishbot_velocity_gate max_linear_speed
  ros2 param get /controller_server FollowPath.use_regulated_linear_velocity_scaling
  ros2 param get /fishbot_velocity_gate max_angular_speed
  ros2 topic info /speed_limit --verbose
  pgrep -af async_slam_toolbox_node
  ps -eo pid,pcpu,pmem,cmd | grep '[s]lam_toolbox'
  /usr/bin/python3 /home/kiki/fishbot4wd_v2/tools/analyze_autonomy_run.py \
    --probe /home/kiki/fishbot_runs/preflight.json --probe-only
} 2>&1 | tee /home/kiki/fishbot_runs/baseline_snapshot.txt
```

| 记录项 | 预期/记录方式 |
|---|---|
| controller desired_linear_vel | 阶段 A 为 0.15；B 启动后重新核验 0.25 |
| gate max_linear_speed | 同上，两层必须一致 |
| RPP regulated scaling | false，临时对比测试，是否恢复由实测决定 |
| gate max_angular_speed | 记录实际 `w0`，A/B 一致，不预设 |
| speed_limit publishers | 初始 0；不存在也记录；B 运行时持续监听 |
| slam_toolbox CPU | 记录实际 node PID/CPU；>80% 禁止降低扫描触发阈值 |
| **【修补】** SLAM进程与快照时序 | pgrep有实际进程；M/N已就绪、从未执行本轮--start |
| JSON 顶层 keys | 存在 gate/gate_samples/cmd_vel_samples 等真实字段 |
| gate / gate_samples 首项 keys | 存在 stop_reason/health_reason/enabled；新样本有 t_s/phase |

**【修正】** 一次性快照不能代替阶段 A/B 每次重启后的参数硬检查。预采样只证明字段格式，不会产生运动速度结论。

## 执行前7点口头检查清单

1. **【修补】** 独立V终端等controller就绪，超过30秒记未就绪并停试查N日志。
2. **【修补】** A轮controller与gate都为0.15，0.25/0.15混合状态立即作废。
3. **【修补】** B轮确认新SLAM的PID/启动时间、唯一map发布者及RViz无A轮残图。
4. **【修补】** 先看stable_sample_count，少于30查gate频率，低于0.8 Hz不下速度结论。
5. **【修补】** speed_limit先查QoS、默认echo，确认reliable且收不到再显式reliable。
6. **【修补】** 日志先宽扫fail/timeout/took/exceeded/missed，再按实际措辞精查。
7. **【修补】** 快照在M/N就绪且未--start时做，pgrep无SLAM进程就判快照无效。
