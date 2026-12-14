# 原地转向出力不足：静摩擦前馈补丁草案（2026-12-14，仅草案，未应用、未编译、未烧录）

## 结论摘要
- 控制周期实为 10 ms（main.cpp `pdMS_TO_TICKS(10)`），不是 50 ms。积分每 10 ms 累加一次，等效 ki_eff = ki x 100 /s。
- 原地转目标仅 +-42 mm/s：P 项 = 0.8 x 42 = 34 %PWM，不足以克服 4WD 滑移转向的静摩擦；只能靠积分爬升
  （0.05 x 42 x 100 = 210 %/s），约 0.3 s 后才越过起动点，这与"起步延迟 0.3 s"吻合。
- 一旦起动，动摩擦小，轮速冲过目标，积分回退、轮又停下，形成停-走（stick-slip）极限环，平均轮速约一半。
  直行 230 mm/s 时 P 项直接饱和到 100 %，没有此问题。
- 速度量化：dspeed_factor 约 103 对应每 10 ms 一个脉冲 约 10 mm/s，目标 42 mm/s 时测速只有 0/10/20/31/41 几档，
  误差始终抖动 +-25 %，进一步加剧 PI 在低速的不稳定。
- 以上为代码推理，转向实际所需 PWM 未实测（估计起动 70~95 %，维持 40~60 %，待实测）。

## 补丁（针对当前 src/fishbot.cpp，git apply 可用；参数为编译期常量，不新增 /fishbot_config 键）

```diff
--- a/src/fishbot.cpp
+++ b/src/fishbot.cpp
@@ -59,5 +59,11 @@
 // command snapshot; the motor task independently enforces the timeout even
 // when WiFi, executor, or the host stops making progress.
 static constexpr uint32_t CMD_VEL_TIMEOUT_MS = 500;
+// 静摩擦/速度前馈（仅目标非零且已通过 command_fresh、故障闸门之后才叠加；目标为 0 的分支仍直接写 0）。
+// 输出 = PID + sign(target) * min(FF_PWM_MIN + FF_PWM_PER_MMPS * |target|, FF_PWM_MAX)，最终仍被 +-100 钳位。
+static constexpr float FF_DEADBAND_MMPS = 3.0f;   // |目标| 低于此值不加前馈
+static constexpr float FF_PWM_MIN = 25.0f;        // 起动最小 PWM(%)，起步值，需实测整定
+static constexpr float FF_PWM_PER_MMPS = 0.10f;   // 按目标速度的比例前馈 (%/(mm/s))
+static constexpr float FF_PWM_MAX = 60.0f;        // 前馈上限，留足 PID 修正余量
 static_assert(ATOMIC_INT_LOCK_FREE == 2, "Control invalidation requires lock-free atomics");
 static std::atomic<uint32_t> motion_command_epoch{0};
@@ -930,8 +936,17 @@
                 stop_fishbot_motion();
                 return;
             }
             // 使用 pid_controller 控制器对电机速度进行 PID 控制
-            out_motor_speed[index] = pid_controller[index].update(measured);
+            // 静摩擦前馈：低速目标下 P 项太小推不动车，叠加起动 PWM 与按速度的前馈，PID 只做修正。
+            const float ff_target = pid_controller[index].target_;
+            float ff = 0.0f;
+            if (std::fabs(ff_target) >= FF_DEADBAND_MMPS)
+            {
+                ff = FF_PWM_MIN + FF_PWM_PER_MMPS * std::fabs(ff_target);
+                if (ff > FF_PWM_MAX) ff = FF_PWM_MAX;
+                if (ff_target < 0.0f) ff = -ff;
+            }
+            out_motor_speed[index] = pid_controller[index].update(measured) + ff;
         }
         if (!std::isfinite(out_motor_speed[index]))
         {
```
注意：第二个 hunk 的行号按 2026-12-14 读到的 fishbot.cpp 估算（933/934 行附近），应用前以 `git apply --check` 或 `patch --dry-run` 校验，行号漂移可用 `-F3` 容忍。

## 安全性核对（补丁不绕过任何保护）
- 前馈位于 `command_fresh`、`NONFINITE_TARGET`、`NONFINITE_WHEEL` 检查之后，并在 `target_ == 0` 分支之外；目标为 0 时仍直接写 0，PID 复位逻辑不变。
- 后面的 `isfinite` 检查、+-100 钳位、`permits_output()` / `pending_control_faults` / epoch 二次校验、`stop_fishbot_motion()` 全部保持。
- `motion_allowed`、500 ms 指令超时、epoch 作废路径未改动。前馈不改变 `/fishbot_config` 键与话题契约。
- 风险：前馈对低摩擦地面可能冲过目标，故 FF_PWM_MIN 必须从小开始整定；四轮同时得到前馈，空载抬轮测试会转得很快。

## 方案对比
| 方案 | 作用 | 风险 | 评价 |
|---|---|---|---|
| A 仅调 ki/kp（服务 pid_kp/pid_ki，立即生效并存 NVS） | 提高 ki 缩短起动延迟：ki=0.12~0.15 约 0.12 s 起动；kp=1.0 | 历史 kp=2.0/ki=0.2 直行反向振荡；量化噪声被 kp 放大；停-走极限环更强 | 只能缓解起动延迟，治不了停-走；可作为低成本对照，建议不超过 kp=1.0 ki=0.10 |
| B 固件前馈/最小 PWM（本补丁） | 对症：低速也有足够 PWM，PID 只修正小误差，消除极限环 | FF_PWM_MIN 偏大会冲过目标；需实测整定 | 推荐 |
| C 运动学（有效轮距系数/指令放大） | 放大 wz 目标可使 P 项变大，但同时破坏 /cmd_vel 与里程计语义，Nav2、velocity_gate 的限速与 EKF 都按未放大的值 | 与问题根因（静摩擦）无关；改 wheel_dist 同时影响逆解/正解，闭环内相互抵消 | 不建议用于出力问题。滑移转向的真实 yaw 偏差应交给 IMU/EKF 或 calib_dyaw（仅影响 odom 输出）校准 |

## 推荐方案与验证步骤
推荐 B，整定顺序：先用 A 的小幅调整做对照（可选，一次一变），再应用 B。
1. 静止可验证（主机/虚拟机，不动车）：`pio test -e native` 现有 native_control 等测试回归，新增一例"目标 42 mm/s、测速 0 时输出 >= FF_PWM_MIN+PID"和"目标 0 输出恒 0、故障锁存时输出 0"。
2. 静止可验证（上板但轮子离地，QA 门禁 + 人工确认后）：抬轮发 wz=0.5，读四轮速度话题，确认起动延迟 < 0.1 s、稳态轮速约 42 mm/s、停止指令/超时 500 ms 后写零。
3. 需实车：地面原地转 wz=0.3/0.5/0.8，记录 wz 稳态、是否停-走、直行 0.1/0.23 m/s 是否出现超调；FF_PWM_MIN 以 25 起，不够按 5 递增，上限 40。每次只改一个常量。
4. 未做实测前不得宣称有效；必须经 ros2-qa-safety 复核并有人工确认后才可实车。
5. 若整定后确定常量，再向 Tech Lead 申请把 FF 参数做成 NVS 键（ff_min、ff_gain），由 Tech Lead 变更契约。

## 临时手段（不动固件，供 Tech Lead 参考，非我管辖）
遥控端把原地转最小 wz 提到约 0.8 rad/s（轮目标约 68 mm/s，P 项约 54 %），可部分缓解，但不解决根因。

---

## 实施记录（2026-12-14，离线实现，未烧录、未连板、未连 VM）

### 实际改动
- 备份：`backups/turn_ff_20261214/fishbot.cpp`（改动前原件）。
- 新增 `include/turn_feedforward.h`：纯函数 `fishbot_ff::static_friction_feedforward(target)` 与 `pid_with_feedforward(pid_out, target, limit)`；常量 `kFfPwmMin=25`、`kFfGain=0.10`、`kFfPwmCap=60`、`kFfDeadbandMmps=3`（constexpr，唯一调参位置，头部注释含调参步骤：每次只改一个、每次 +5、`kFfPwmMin` 上限 40）。
- `src/fishbot.cpp` 三处：include 该头文件；新增 `live_pid_out_limit`（控制任务内保存当前生效的 pid_outlimit，在 setup 与 `apply_pending_pid_configuration` 同步更新）；PID 调用处改为 `pid_with_feedforward(pid.update(measured), pid.target_, live_pid_out_limit)`。
- 与提案草案的差异：草案只加 `+ ff`，实现时额外按生效的 `pid_outlimit` 钳位（否则 out_limit<100 时前馈可越过配置限幅）；原有 +-100 钳位保留。
- 测试：新增 `test/native_turn_ff/test_turn_ff.cpp`（8 组）；`test_faults.cpp`、`test_control.cpp`、`test_config_service.cpp` 各加一行 `live_pid_out_limit` 桩变量（因 .inc 从 fishbot.cpp 抽取），前两者另 include 头文件。
- 安全链未动：`target_==0` 分支直接写 0、`command_fresh`/500 ms 超时/epoch、`NONFINITE_*`、isfinite、+-100 钳位、`permits_output`、`pending_control_faults`、`stop_fishbot_motion` 原样。前馈只在目标非零且测速有限的分支内计算。

### 验证状态
- 本机无 pio、无 PATH 上的 g++；用 CLion 自带 MinGW g++ 13.1（`D:\Clion\CLion 2025.3.1\bin\mingw\bin`）：
  - `g++ -std=c++17 -Wall -Wextra -Iinclude test/native_turn_ff/test_turn_ff.cpp` -> `native_turn_ff: 8 groups passed`。
  - 用 `tools/verify_fault_management.py` 的副本（仅去掉 `-fsanitize`，MinGW 无 asan；另修路径）跑真实抽取的 `run_control_cycle` 等：74 组 PASS、0 FAIL，含非有限目标/输出锁存、驱动写失败、超时等。
  - `verify_config_service` 在未改动基线上也编译失败（`log_imu_status` 未声明），与本改动无关；`verify_firmware_startup`、`verify_control_boundary` 未重跑（不涉及改动代码 / 脚本参数不明）。
- **固件未编译**（无 pio）。VM 上确切命令：`cd ~/fishbot4wd_v2 && export PATH="$HOME/.platformio/penv/bin:$PATH" && pio run`（不要删 `.pio`，不要加 `-t upload`，烧录须经 QA 与人工确认）。主机测试：`g++ -std=c++17 -Wall -Wextra -Iinclude test/native_turn_ff/test_turn_ff.cpp -o /tmp/t && /tmp/t`。
- 实车效果：待联调验证，不得宣称有效。

### 烧录前 / 后验证步骤
烧录前：(1) VM 上 `pio run` 通过；(2) 上述主机测试与 `verify_fault_management.py` 带 sanitizer 复跑；(3) ros2-qa-safety 复核 diff；(4) 人工确认，车体抬离地面、轮子悬空、急停可达。
烧录后（抬轮，先于地面）：(1) 静止不发 cmd_vel，四轮 PWM/速度为 0；(2) 发 wz=0.5，读四轮速度，期望 < 0.1 s 起动、稳态约 42 mm/s、无明显过冲；(3) 停止指令及 500 ms 超时均写零；(4) 触发故障（断开指令）确认锁存后输出 0。
地面：wz=0.3/0.5/0.8 原地转，看是否停-走；直行 0.1/0.23 m/s 看超调。FF_PWM_MIN 不够每次 +5（上限 40），一次一变。
回滚：`cp backups/turn_ff_20261214/fishbot.cpp src/fishbot.cpp`，并重新编译烧录；头文件可保留不引用。
