#pragma once
// 静摩擦前馈（纯函数，无硬件依赖，主机可原生测试）。
//
// 背景：四驱滑移转向原地转时，轮目标只有约 42 mm/s（wz=0.5），PID 的 P 项输出仅 ~34%，
// 低于电机/地面静摩擦所需 PWM，导致“停-走”极限环。前馈在 PID 之外直接叠加一个
// 与目标同号的最小 PWM，让 PID 只修正小误差。
//
// 公式：|目标| < kFfDeadbandMmps 时返回 0；否则
//       前馈 = sign(目标) * min(kFfPwmMin + kFfGain * |目标|, kFfPwmCap)
// 安全：本函数只算数值；目标为 0、非有限输入一律返回 0。
// 调用方仍必须保留 isfinite、±out_limit/±100 钳位、permits_output、epoch、指令超时等全部检查。
#include <cmath>

namespace fishbot_ff {

// ======== 前馈常量（唯一调参位置） ========
// kFfPwmMin：克服静摩擦的最小 PWM 占空比（百分比，0~100）。起始值 25。
// kFfGain  ：随目标速度增加的前馈斜率（PWM% / (mm/s)）。起始值 0.10。
// kFfPwmCap：前馈绝对值上限（PWM%），防止大目标时前馈过冲。起始值 60。
// kFfDeadbandMmps：|目标| 小于此值（mm/s）不加前馈，避免噪声级目标抖动。
// 调参步骤（每次只改一个常量，改完先抬轮静止验证，再地面测试）：
//   1) 以 kFfPwmMin=25 起；若原地转仍起动慢或停-走，每次 +5；
//   2) kFfPwmMin 上限 40，超过说明机械/供电有问题，不要继续加；
//   3) 若出现冲过目标速度（超调），先减小 kFfPwmMin，再考虑减小 kFfGain；
//   4) 每次改动需重新编译烧录，并经 QA 与人工确认后才能实车。
constexpr float kFfPwmMin = 25.0f;
constexpr float kFfGain = 0.10f;
constexpr float kFfPwmCap = 60.0f;
constexpr float kFfDeadbandMmps = 3.0f;

// 返回应叠加到 PID 输出上的前馈（PWM%，带符号）。非有限目标返回 0。
inline float static_friction_feedforward(float target_mmps)
{
    if (!std::isfinite(target_mmps))
        return 0.0f;
    const float mag = std::fabs(target_mmps);
    if (mag < kFfDeadbandMmps)
        return 0.0f;
    float ff = kFfPwmMin + kFfGain * mag;
    if (ff > kFfPwmCap)
        ff = kFfPwmCap;
    return target_mmps > 0.0f ? ff : -ff;
}

// PID 输出 + 前馈，并按 +-limit 钳位（limit 为当前生效的 pid_outlimit，须为有限正数）。
// pid_out 非有限时原样透传（让调用方的 isfinite 检查触发故障锁存，不在此掩盖）。
// 目标为 0（或非有限）时前馈为 0，输出等于钳位后的 pid_out。
inline float pid_with_feedforward(float pid_out, float target_mmps, float limit)
{
    if (!std::isfinite(pid_out))
        return pid_out;
    float out = pid_out + static_friction_feedforward(target_mmps);
    if (std::isfinite(limit) && limit > 0.0f)
    {
        if (out > limit) out = limit;
        if (out < -limit) out = -limit;
    }
    return out;
}

} // namespace fishbot_ff
