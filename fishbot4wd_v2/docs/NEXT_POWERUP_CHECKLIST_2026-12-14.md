# 下次上电清单（2026-12-14 离线加固之后）

本轮在设备断电的情况下完成了全项目审查与修复，所有改动只在 VM 上做了离线验证。下次上电按下面顺序执行，**每一步通过再进下一步**。L4（车动）每次都要用户明确确认。

## 0. 本轮改了什么（一句话版）

| 范围 | 改动 | 离线证据 |
|---|---|---|
| 网页控制台 | 访问口令（`/?t=口令`，存 `~/.fishbot/console_token`，重启沿用）；POST 只收 JSON、限 4 KB；发布者加锁；ROS 执行器崩溃自动重启/退出；进遥控前确认门控已锁；导航前确认禁行带在位；启动复位门控时限 | 控制台单测 30 项 |
| 门控 | 锁死后 0.5 s 让出 /cmd_vel；锁死 10 s 后复位被调高的时限；**运行时监督**：禁行带节点消失→锁死并拒绝放行，放宽时限期间控制台消失 3 s→锁死 | 门控相关单测（全量 132 项） |
| 启动脚本 | 禁行带激活失败→停导航栈并中止；pid 文件带启动时刻、放运行时目录；`--keepout` 文件必须属于本次 SLAM 会话；控制台崩溃自动拉起；体检加禁行带在位检查；部署脚本编译失败不再被吞 | `test_stack_pid.sh` 10 项 |
| 固件 | 静摩擦前馈：PWM = PID + sign(v)·min(25+0.1·\|v\|, 60)（只在目标非零时），治原地转向“停-走” | `pio run` 成功；故障管理验证 PASS；控制边界 11 项 PASS；前馈单测 8 组（ASan/UBSan） |
| 配置 | SLAM 地图发布 1 s→2 s；EKF 关闭诊断打印 | — |

## 1. 部署上位机（Pi，车不动）

```bash
# 主机 git-bash
bash fishbot4wd_v2/tools/rpi/deploy_from_host.sh ubuntu@192.168.50.203
# Pi 上
bash ~/fishbot4wd_v2/tools/rpi/test_stack_pid.sh
bash ~/fishbot4wd_v2/tools/rpi/fishbot_stack.sh up --step-bearing <台阶相对车头角度>
bash ~/fishbot4wd_v2/tools/rpi/fishbot_stack.sh status   # 打印带口令的控制台链接
bash ~/fishbot4wd_v2/tools/rpi/pi_health.sh              # 新增“禁行带在位”一项
```

验收：控制台必须用带 `?t=` 的链接打开（不带口令的 `/api/*` 返回 403）；页面无“与 ROS 断开”红条。

## 2. 安全功能静态验证（车不动，门控锁死）

1. 只停掉禁行带节点（`pkill -f filter_mask_server`）→ 约 2 s 内门控日志出现“禁行带节点缺失”，`/autonomy/enable_motion true` 被拒绝；控制台点选导航被拒绝（“禁行带未生效”）。之后 `fishbot_stack.sh restart-nav` 恢复。
2. `kill -9` 控制台 python 进程 → 2 s 内自动重新拉起，口令不变。

## 3. 烧录固件（需要 USB 连运控板到 VM；烧录前 MTU 必须为 2048）

```bash
cd ~/fishbot4wd_v2 && export PATH="$HOME/.platformio/penv/bin:$PATH"
pio run -t upload --upload-port /dev/ttyUSB0      # 不要删 .pio（MTU=2048 补丁在里面）
```
VM 上已有改动前的备份：`~/fw_backup_20261214/`；主机备份：`backups/turn_ff_20261214/`。

## 4. 前馈实机验证（L4，需用户确认，按顺序）

1. **抬轮**（四轮离地）：遥控原地转 wz=0.5 → 起步延迟 < 0.1 s、轮速稳定约 42 mm/s、松手立即停、断开控制台 500 ms 内停。
2. **地面原地转**：wz 0.3 / 0.5 / 0.65，看是否还“停-走”，记录实测 wz（本轮前：指令 0.5 实测约 0.23）。
3. **地面直行**：0.1 与 0.23 m/s，看有无超调/抖动。
4. 若仍偏慢：`include/turn_feedforward.h` 里 `kFfPwmMin` 每次 +5（上限 40），一次只改一个，重新编译烧录。

## 5. 仍未解决 / 待定

- 里程计尺度：板上 `calib_dx` 现值待确认（文档有 1.24 与 1.457 两种记录）；要改先按 2 m 胶带 × 3 种速度 × 3 次的方法测，离散度 < 3% 才改。
- Pi 负载在门槛边缘（稳定 3.0~3.7 / 4 核）：下一步候选是 Python 节点改用 rclpy 的 EventsExecutor、雷达驱动解析向量化，需上电实测对比后再定。
- 口令经明文 HTTP 传输（同网段可嗅探）；如需更高安全，下一步加 HTTPS 或只在热点网络使用。
