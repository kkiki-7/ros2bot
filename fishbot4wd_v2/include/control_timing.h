#pragma once
#include <cstdint>
#include "control_faults.h"

// 控制周期时序策略与实测统计。全部为具名常量，禁止在代码里写裸数字。
//
// 依据（均来自本工程源码，不是对硬件的猜测）：
//   - src/main.cpp wait_control_period(): 控制任务用 vTaskDelayUntil(pdMS_TO_TICKS(10)) 绝对节拍调度，
//     名义周期 = 10 ms。读完四路编码器后才进入 run_control_cycle，所以 finished_us 的间隔 ≈ 10 ms。
//   - 控制任务超期（循环体 >= 10 ms）时 wait_control_period 会先把 last_wake 拉到 now 再延时 10 ms，
//     因此单次超期后的 dt 约为 (循环体耗时 + 10 ms)，不会出现“补跑突发”。
//   - FreeRTOS tick 抖动：唤醒点落在 1 ms tick 边界上，正常 dt 约 9~11 ms。
// 这些数值的实板复核方法：烧录后读 `$command=read_timing`，看 dt_min/dt_max/span_max 是否落在策略内
// （见 docs 交接单“烧录后复核判据”）。
namespace fishbot_safety {

constexpr uint32_t kControlPeriodNominalUs = 10000;  // 名义控制周期 10 ms（main.cpp）

// min_dt：名义周期的 1/2。更短意味着两次采样几乎背靠背（补跑/重复执行），速度量化噪声 > 2 倍，拒绝。
constexpr uint32_t kMinSampleDtUs = kControlPeriodNominalUs / 2;          // 5000 us
// max_dt：名义周期的 2.5 倍 = 恰好容忍“一次超期”(约 2 个周期 + 抖动)；更长则速度估计跨度过大。
//   同时也是“批次完成到处理”的新鲜度上限（validate_batch 用同一数值判陈旧）。
constexpr uint32_t kMaxSampleDtUs = kControlPeriodNominalUs * 5 / 2;      // 25000 us
// max_skew：四路读取的总跨度（started→finished）。正常是 4 次寄存器读 + micros，量级几十微秒；
//   这里允许名义周期的 40%。位置由 tick 精确累加，偏斜只会扰动“该拍”的瞬时速度（相对误差 <= skew/dt），
//   不会造成里程累计偏差；留足余量是为了避免偶发的缓存/中断停顿把整车永久锁存（SAMPLE_SKEW 属严重故障）。
constexpr uint32_t kMaxSampleSkewUs = kControlPeriodNominalUs * 2 / 5;    // 4000 us

static_assert(kMinSampleDtUs > 0, "min dt must be positive");
static_assert(kMinSampleDtUs < kControlPeriodNominalUs && kControlPeriodNominalUs < kMaxSampleDtUs,
              "nominal period must lie strictly inside the accepted dt band");
static_assert(kMaxSampleSkewUs <= kMaxSampleDtUs, "skew bound must not exceed the dt bound (validate_batch precondition)");
static_assert(kMaxSampleDtUs < 0x80000000U, "validate_batch requires max_dt below half the 32-bit range");

inline TimingPolicy production_timing_policy() {
    TimingPolicy p;
    p.approved = true;
    p.min_dt_us = kMinSampleDtUs;
    p.max_dt_us = kMaxSampleDtUs;
    p.max_skew_us = kMaxSampleSkewUs;
    return p;
}

// 开机解锁判据：连续多少个“完整有效批次”后才允许 BOOT_LOCKED -> READY。
// 100 个周期 ≈ 1 s：足以覆盖 PCNT 读取、dt 窗口、新鲜度、轮速有限值等所有判据连续成立，
// 又不会让启动等待过长。任何一拍无效/故障都会把计数清零重新来。
constexpr uint32_t kBootReleaseValidCycles = 100;
static_assert(kBootReleaseValidCycles >= 2, "need at least baseline + one measured cycle");

inline BootPolicy production_boot_policy() {
    BootPolicy p;
    p.approved = true;
    p.min_valid_cycles = kBootReleaseValidCycles;
    return p;
}

// 控制任务是唯一写入者；快照由调用方用 try-lock 拷贝给串口诊断。
struct TimingStats {
    uint32_t samples = 0;          // 有效 dt 样本数
    uint32_t min_dt_us = 0, max_dt_us = 0, last_dt_us = 0;
    uint64_t sum_dt_us = 0;
    uint32_t max_span_us = 0;      // started->finished 的最大值（即实测 skew）
    uint32_t order_errors = 0;     // dt==0 或时间倒退（半范围判据）
    uint32_t below_min = 0, above_max = 0;   // 越出策略带的次数（诊断；故障判定仍在 validate_batch）
    bool has_previous = false;
    uint32_t previous_finished_us = 0;

    void add(uint32_t started_us, uint32_t finished_us, const TimingPolicy &policy) {
        const uint32_t span = finished_us - started_us;
        if (span < 0x80000000U && span > max_span_us) max_span_us = span;
        if (has_previous) {
            const uint32_t dt = finished_us - previous_finished_us;
            if (dt == 0 || dt >= 0x80000000U) {
                ++order_errors;
            } else {
                if (samples == 0 || dt < min_dt_us) min_dt_us = dt;
                if (samples == 0 || dt > max_dt_us) max_dt_us = dt;
                last_dt_us = dt; sum_dt_us += dt; ++samples;
                if (policy.approved && dt < policy.min_dt_us) ++below_min;
                if (policy.approved && dt > policy.max_dt_us) ++above_max;
            }
        }
        previous_finished_us = finished_us; has_previous = true;
    }
    uint32_t average_dt_us() const { return samples ? static_cast<uint32_t>(sum_dt_us / samples) : 0; }
};

} // namespace fishbot_safety
