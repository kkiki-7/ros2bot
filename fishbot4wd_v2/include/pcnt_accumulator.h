#pragma once
#include <cstdint>
#include "control_faults.h"

// ESP32-S3 PCNT 累计 tick 的纯逻辑部分（不含任何 IDF 调用，主机可原生测试）。
//
// 方案：不用 ISR、不用限值事件累加。硬件 16 位计数器的限值放到最大(±32767)，软件在每次读取后
// 若 |raw| 超过“回中阈值”就清零回中，因此两次读取之间计数器永远走不到限值，也就不存在回绕：
//   累计 tick(32 位，模 2^32) += (本次 raw - 上次 raw)。
// 唯一代价：回中时“读数→清零”之间(几微秒)内到来的脉冲会丢失，上限见 kRecenterLossBoundTicks。
//
// 控制任务是唯一调用者（单线程，无锁）。
namespace fishbot_safety {

// ---------- 编码器/电机物理量（推导见每行） ----------
// 每圈 tick：dspeed_factor=103.13 -> 0.10313 mm/tick（Kinematics: speed=dticks*factor/dt）；
// 65 mm 轮：65*pi/0.10313 = 1980.1，吻合 11 线 x 4 倍频 x 45 减速比 = 1980。
constexpr uint32_t kEncoderTicksPerWheelRev = 1980;
// 轮子最大转速上界：8 圈/秒 = 480 rpm（65 mm 轮约 1.63 m/s）。这是“物理上不可能更快”的宽松上界，
// 不是电机规格值（仓库内没有电机数据手册）；整车导航限速仅 ~0.15 m/s。取宽松是为了避免误锁存，
// 同时仍能挡住 PCNT 回绕/清零/毛刺造成的成百上千 tick 的跳变。
constexpr uint32_t kMaxWheelRevPerSecond = 8;
constexpr uint32_t kMaxTicksPerSecond = kEncoderTicksPerWheelRev * kMaxWheelRevPerSecond;  // 15840 tick/s
// 允许的 tick 抖动余量：时间戳在寄存器读取前后取，量级 <= 100 us -> <= 1.6 tick；取 8。
constexpr uint32_t kDeltaSlackTicks = 8;
// 两次读取的最大间隔。超过则不再证明“中间没有走到限值”，判不可信。
// 500 ms 内最多 7920 tick，远小于回中后的剩余余量(见下)。与 CMD_VEL_TIMEOUT 同数量级。
constexpr uint32_t kMaxReadGapUs = 500000;

// ---------- PCNT 16 位计数器 ----------
constexpr int32_t kPcntHardwareLimit = 32767;      // 配置给硬件的 h_lim；l_lim = -kPcntHardwareLimit
constexpr int32_t kPcntRecenterAbs = 16384;        // |raw| >= 此值就清零回中（硬件范围的一半）
constexpr int32_t kPcntSuspectAbs = 30000;         // |raw| >= 此值说明回中失效/逼近限值，按限值事件处理
// 每次读取 |Δ| <= kMaxTicksPerSecond*kMaxReadGapUs/1e6 + slack = 7928；
// 回中后 |raw|<16384，下一次最大 |raw| < 16384+7928 = 24312 < 30000 < 32767 -> 两次读取之间不可能碰限值。
static_assert(kPcntRecenterAbs + static_cast<int32_t>(kMaxTicksPerSecond / 2 + kDeltaSlackTicks) < kPcntSuspectAbs,
              "recentered counter plus the worst-case delta in one gap must stay below the suspect threshold");
static_assert(kPcntSuspectAbs < kPcntHardwareLimit, "suspect threshold must sit below the hardware limit");
// 回中窗口内丢失 tick 的上界：窗口按 20 us 估（两次寄存器读 + clear），20 us * 15840 tick/s = 0.32 tick。
constexpr uint32_t kRecenterLossBoundTicks = 1;

// 单次读取允许的最大 |Δ|：ceil(rate * dt) + slack。dt 以微秒计，64 位中间量避免溢出。
inline uint32_t max_plausible_delta_ticks(uint32_t gap_us) {
    const uint64_t scaled = static_cast<uint64_t>(kMaxTicksPerSecond) * gap_us;
    return static_cast<uint32_t>((scaled + 999999ULL) / 1000000ULL) + kDeltaSlackTicks;
}

class PcntAccumulator {
    bool has_baseline_ = false;
    int32_t last_raw_ = 0;
    uint32_t total_ = 0;          // 模 2^32 累计，Kinematics 用无符号模差处理回绕
    uint32_t last_us_ = 0;
public:
    // unit 初始化成功且计数器刚清零后调用。
    void reset() { has_baseline_ = false; last_raw_ = 0; total_ = 0; last_us_ = 0; }
    // 处理一次读取结果。hw_error!=0 表示 IDF 读取失败；limit_flag 为硬件限值事件位。
    // need_recenter 输出：调用方应立即清零计数器，成功后调用 recentered()，失败按读取错误处理。
    EncoderReading step(int32_t hw_error, int16_t raw, bool limit_flag, uint32_t captured_us, bool &need_recenter) {
        EncoderReading r;
        need_recenter = false;
        r.captured_us = captured_us;
        r.error = hw_error;
        r.ticks = static_cast<int32_t>(total_);
        if (hw_error != 0) return r;                 // present=false，不动累计状态
        r.present = true;
        const int32_t value = raw;
        const int32_t magnitude = value < 0 ? -value : value;
        // limit_event：硬件限值事件位，或读数已逼近限值（说明回中没有及时发生）。
        r.limit_event = limit_flag || magnitude >= kPcntSuspectAbs;
        bool time_ok = true, delta_ok = true;
        if (has_baseline_) {
            const uint32_t gap = captured_us - last_us_;
            // 乱序/重复时间戳(gap==0 或半范围以上)与超长间隔都无法证明期间没有碰限值。
            time_ok = gap != 0 && gap < 0x80000000U && gap <= kMaxReadGapUs;
            if (time_ok) {
                const int32_t delta = value - last_raw_;
                const uint32_t abs_delta = static_cast<uint32_t>(delta < 0 ? -delta : delta);
                delta_ok = abs_delta <= max_plausible_delta_ticks(gap);
                if (delta_ok && !r.limit_event) total_ += static_cast<uint32_t>(delta);
            } else {
                delta_ok = false;
            }
        }
        // coherent：单次 16 位寄存器读(无 ISR 累加器、无 raw+累计两段撕裂)，且没有限值/时间乱序。
        r.coherent = !r.limit_event && time_ok;
        // trusted：首次读取只建基线(运动学随后以它 rebase)；之后还要求增量在物理上限内。
        r.trusted = r.coherent && delta_ok;
        r.ticks = static_cast<int32_t>(total_);
        last_raw_ = value; last_us_ = captured_us; has_baseline_ = true;
        need_recenter = magnitude >= kPcntRecenterAbs;
        return r;
    }
    // 调用方已成功 pcnt_counter_clear。
    void recentered() { last_raw_ = 0; }
    // 清零失败：状态不可信，下一次读取重新建基线。
    void invalidate() { has_baseline_ = false; last_raw_ = 0; }
};

} // namespace fishbot_safety
