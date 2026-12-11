// 主机原生测试：PCNT 可信累计逻辑 + 时序策略 + 开机放行状态机。
// 只链接头文件里的纯逻辑（pcnt_accumulator.h / control_faults.h / control_timing.h），不依赖 IDF。
// 硬件模型：16 位计数器，到 ±硬件限值时自动复位为 0 并置限值事件位（与 legacy PCNT 行为一致）；
// 软件按 TrustedPcnt::read() 的方式处理：step() 之后若要求回中则清零并调用 recentered()。
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include "control_faults.h"
#include "pcnt_accumulator.h"
#include "control_timing.h"

#define CHECK(x) do { if (!(x)) throw std::runtime_error(std::string(#x) + " @line " + std::to_string(__LINE__)); } while (0)
using namespace fishbot_safety;

namespace {
struct HwPcnt {
    int32_t raw = 0; bool limit_flag = false;
    void add(int32_t n) {            // 到限复位：到达 ±限值时计数器归 0，余下的脉冲继续累加
        int32_t next = raw + n;
        while (next >= kPcntHardwareLimit || next <= -kPcntHardwareLimit) {
            limit_flag = true;
            next = next > 0 ? next - kPcntHardwareLimit : next + kPcntHardwareLimit;
        }
        raw = next;
    }
    void clear() { raw = 0; limit_flag = false; }
};
struct Rig {                          // 模拟 TrustedPcnt::read() 的软件侧流程
    HwPcnt hw; PcntAccumulator acc; uint32_t now_us = 1000; int64_t truth = 0;
    int recenters = 0;
    EncoderReading cycle(int32_t moved, uint32_t dt_us = 10000) {
        hw.add(moved); truth += moved; now_us += dt_us;
        bool need = false;
        auto r = acc.step(0, static_cast<int16_t>(hw.raw), hw.limit_flag, now_us, need);
        if (need) { hw.clear(); acc.recentered(); ++recenters; }
        return r;
    }
};
}

static void constants_are_consistent() {
    CHECK(kEncoderTicksPerWheelRev == 11 * 4 * 45);
    CHECK(kMaxTicksPerSecond == 15840);
    CHECK(max_plausible_delta_ticks(10000) == 159 + kDeltaSlackTicks);   // ceil(158.4)=159
    CHECK(max_plausible_delta_ticks(25000) == 396 + kDeltaSlackTicks);
    CHECK(max_plausible_delta_ticks(kMaxReadGapUs) == 7920 + kDeltaSlackTicks);
    CHECK(max_plausible_delta_ticks(0xFFFFFFFFu) > 0);                   // 64 位中间量，不溢出
}
static void first_read_is_trusted_baseline() {
    Rig r; auto s = r.cycle(37);
    CHECK(s.present && s.coherent && s.trusted && !s.limit_event && s.error == 0 && s.ticks == 0);
    auto t = r.cycle(37);
    CHECK(t.trusted && t.ticks == 37);   // 基线之后的增量才累计
}
static void forward_wraps_recenter_safely() {
    Rig r; r.cycle(0);
    for (int i = 0; i < 5000; ++i) {     // 5000 * 100 = 500000 tick，约 30 次回中，远超 16 位范围
        auto s = r.cycle(100);
        CHECK(s.trusted && s.coherent && !s.limit_event);
        CHECK(s.ticks == static_cast<int32_t>(r.truth - 0));
    }
    CHECK(r.recenters >= 25 && !r.hw.limit_flag);
}
static void reverse_wraps_recenter_safely() {
    Rig r; r.cycle(0);
    for (int i = 0; i < 5000; ++i) {
        auto s = r.cycle(-120);
        CHECK(s.trusted && !s.limit_event && s.ticks == static_cast<int32_t>(r.truth));
    }
    CHECK(r.recenters >= 30 && !r.hw.limit_flag);
}
static void direction_changes_near_recenter() {
    Rig r; r.cycle(0);
    int phase = 1;
    for (int i = 0; i < 20000; ++i) {
        if (i % 330 == 0) phase = -phase;   // 在回中阈值附近来回
        auto s = r.cycle(phase * 150);
        CHECK(s.trusted && s.ticks == static_cast<int32_t>(r.truth));
    }
}
static void worst_case_rate_never_hits_limit() {
    Rig r; r.cycle(0);
    for (int i = 0; i < 20000; ++i) {
        auto s = r.cycle(158);               // 15800 tick/s，接近上界
        CHECK(s.trusted && !s.limit_event);
    }
    CHECK(!r.hw.limit_flag);
}
static void delta_exactly_at_limit_boundary() {
    Rig r; r.cycle(0);
    const int32_t allowed = static_cast<int32_t>(max_plausible_delta_ticks(10000));
    CHECK(r.cycle(allowed).trusted);
    auto bad = r.cycle(allowed + 1);
    CHECK(bad.present && !bad.trusted);
    Rig r2; r2.cycle(0); CHECK(r2.cycle(-allowed).trusted);
    CHECK(!r2.cycle(-(allowed + 1)).trusted);
}
static void over_limit_delta_is_untrusted_and_not_accumulated() {
    Rig r; r.cycle(0); r.cycle(50);
    auto bad = r.cycle(2000);                // 10 ms 内 2000 tick = 200000 tick/s，物理上不可能
    CHECK(bad.present && !bad.trusted && bad.ticks == 50);   // 不把不可信增量混进累计
    auto next = r.cycle(10);                 // 重新对齐后恢复（是否放行由故障状态机决定，不在此）
    CHECK(next.trusted && next.ticks == 60);
}
static void longer_gap_scales_allowance() {
    Rig r; r.cycle(0);
    CHECK(r.cycle(390, 25000).trusted);      // 25 ms 允许 404
    Rig r2; r2.cycle(0);
    CHECK(!r2.cycle(390, 10000).trusted);    // 同样的 390 tick 放在 10 ms 里不可信
}
static void gap_too_long_or_out_of_order_untrusted() {
    Rig r; r.cycle(0);
    auto s = r.cycle(5, kMaxReadGapUs + 1); CHECK(!s.trusted && !s.coherent);
    Rig z; z.cycle(0);
    bool need = false;
    auto same = z.acc.step(0, 0, false, z.now_us, need);            // 与上一次相同的时间戳
    CHECK(!same.trusted && !same.coherent);
    Rig b; b.cycle(0);
    auto back = b.acc.step(0, 0, false, b.now_us - 5, need);        // 时间倒退
    CHECK(!back.trusted && !back.coherent);
}
static void micros_wrap_is_handled() {
    Rig r; r.now_us = 0xFFFFFFFFu - 15000; r.cycle(0);
    for (int i = 0; i < 5; ++i) CHECK(r.cycle(10).trusted);        // 跨越 2^32
}
static void limit_event_and_suspect_raw() {
    PcntAccumulator acc; bool need = false;
    acc.step(0, 0, false, 1000, need);
    auto e = acc.step(0, 5, true, 11000, need);
    CHECK(e.limit_event && !e.coherent && !e.trusted && e.ticks == 0);
    PcntAccumulator a2; a2.step(0, 0, false, 1000, need);
    auto s = a2.step(0, 30000, false, 11000, need);
    CHECK(s.limit_event && !s.trusted);
    PcntAccumulator a3; a3.step(0, 0, false, 1000, need);
    auto n = a3.step(0, -30000, false, 11000, need);
    CHECK(n.limit_event && !n.trusted);
}
static void hardware_wrap_is_detected_if_recenter_missed() {
    // 若软件没回中（例如被长时间阻塞），硬件到限复位后：限值事件 + 巨大负增量，必须不可信。
    Rig r; r.cycle(0);
    r.hw.raw = 32700; r.acc.recentered();           // 伪造“漏回中”：硬件已走到限值附近
    bool need = false;
    r.hw.add(100); r.now_us += 10000;                // 越过限值，硬件复位为 0
    auto s = r.acc.step(0, static_cast<int16_t>(r.hw.raw), r.hw.limit_flag, r.now_us, need);
    CHECK(s.limit_event && !s.trusted && !s.coherent);
}
static void read_error_not_present_and_no_state_change() {
    Rig r; r.cycle(0); r.cycle(10);
    bool need = false;
    auto e = r.acc.step(7, 123, false, r.now_us + 10000, need);
    CHECK(!e.present && e.error == 7 && !e.trusted && e.ticks == 10 && !need);
    // 读取失败期间硬件仍在计数；错误后第一次成功读取在间隔上限内仍可连续累计。
    r.hw.add(30); r.truth += 30; r.now_us += 20000;
    auto ok = r.acc.step(0, static_cast<int16_t>(r.hw.raw), false, r.now_us, need);
    CHECK(ok.trusted && ok.ticks == 40);
}
static void recenter_failure_forces_rebaseline() {
    Rig r; r.cycle(0); r.cycle(100);
    r.acc.invalidate();
    auto s = r.cycle(5000);                 // 重新建基线：不拿旧 raw 比较，不累计
    CHECK(s.trusted);
}
static void int32_accumulator_overflow_is_modular() {
    Rig r; r.cycle(0);
    int64_t expected = 0; uint32_t prev = 0; bool crossed_int_max = false, crossed_wrap = false;
    // 每拍 +160 tick，直到累计越过 2^31 与 2^32；Kinematics 用 uint32 模差，这里按同样公式验证增量恒为 160。
    const int64_t target = (int64_t{1} << 32) + 5000;
    while (expected < target) {
        auto s = r.cycle(160); expected += 160;
        const uint32_t cur = static_cast<uint32_t>(s.ticks);
        const uint32_t delta = cur - prev;
        CHECK(s.trusted);
        const int64_t signed_delta = delta <= INT32_MAX ? int64_t{delta} : int64_t{delta} - (int64_t{1} << 32);
        CHECK(signed_delta == 160);
        if (expected > INT32_MAX) crossed_int_max = true;
        if (expected > (int64_t{1} << 32)) crossed_wrap = true;
        prev = cur;
    }
    CHECK(crossed_int_max && crossed_wrap);
}

// ---- 时序策略 ----
static EncoderBatch good_batch(uint32_t stamp, uint32_t span = 0) {
    EncoderBatch b{}; b.started_us = stamp - span; b.finished_us = stamp;
    for (auto &w : b.wheel) { w.present = w.coherent = w.trusted = true; w.captured_us = stamp; }
    return b;
}
static void production_policy_values() {
    const auto p = production_timing_policy();
    CHECK(p.approved && p.min_dt_us == 5000 && p.max_dt_us == 25000 && p.max_skew_us == 4000);
    CHECK(kBootReleaseValidCycles == 100);
}
static void dt_band_edges() {
    const auto p = production_timing_policy(); const uint32_t base = 1000000;
    CHECK(validate_batch(good_batch(base + 10000), base, true, base + 10000, p).valid());     // 名义
    CHECK(validate_batch(good_batch(base + 5000), base, true, base + 5000, p).valid());       // 下沿
    CHECK(validate_batch(good_batch(base + 25000), base, true, base + 25000, p).valid());     // 上沿
    CHECK(validate_batch(good_batch(base + 20000), base, true, base + 20000, p).valid());     // 一次超期
    auto s = validate_batch(good_batch(base + 4999), base, true, base + 4999, p);
    CHECK(s.reasons == reason_bit(Reason::DT_SHORT));
    auto l = validate_batch(good_batch(base + 25001), base, true, base + 25001, p);
    CHECK(l.reasons == reason_bit(Reason::DT_LONG));
    auto z = validate_batch(good_batch(base), base, true, base, p);
    CHECK(z.reasons == reason_bit(Reason::DT_ZERO));
    auto o = validate_batch(good_batch(base - 1), base, true, base - 1, p);          // 乱序
    CHECK(o.reasons == reason_bit(Reason::TIME_ORDER));
}
static void dt_wrap_is_valid() {
    const auto p = production_timing_policy();
    const uint32_t prev = 0xFFFFFFFFu - 4999;                // 10 ms 之后跨越 2^32
    CHECK(validate_batch(good_batch(prev + 10000), prev, true, prev + 10000, p).valid());
}
static void skew_and_staleness_edges() {
    const auto p = production_timing_policy(); const uint32_t base = 1000000;
    CHECK(validate_batch(good_batch(base + 10000, 4000), base, true, base + 10000, p).valid());
    auto k = validate_batch(good_batch(base + 10000, 4001), base, true, base + 10000, p);
    CHECK(k.reasons & reason_bit(Reason::SAMPLE_SKEW));
    auto st = validate_batch(good_batch(base + 10000), base, true, base + 10000 + 25001, p);   // 处理时批次已陈旧
    CHECK(st.reasons & reason_bit(Reason::SAMPLE_SKEW));
}
static void dt_reasons_are_transient_but_order_skew_are_serious() {
    CHECK(!serious(Reason::DT_SHORT) && !serious(Reason::DT_LONG) && !serious(Reason::DT_ZERO));
    CHECK(serious(Reason::TIME_ORDER) && serious(Reason::SAMPLE_SKEW));
    CHECK(serious(Reason::COUNTER_UNTRUSTED) && serious(Reason::COUNTER_LIMIT) && serious(Reason::TIMING_UNAPPROVED));
}
static void unapproved_policy_still_rejected() {
    TimingPolicy off;                                          // approved=false
    auto v = validate_batch(good_batch(10000), 0, false, 10000, off);
    CHECK(v.reasons & reason_bit(Reason::TIMING_UNAPPROVED));
    TimingPolicy bad = production_timing_policy(); bad.max_skew_us = bad.max_dt_us + 1;
    CHECK(validate_batch(good_batch(10000), 0, false, 10000, bad).reasons & reason_bit(Reason::TIMING_UNAPPROVED));
}
static void untrusted_wheel_blocks_batch() {
    const auto p = production_timing_policy(); auto b = good_batch(1010000);
    b.wheel[2].trusted = false;
    auto v = validate_batch(b, 1000000, true, 1010000, p);
    CHECK((v.reasons & reason_bit(Reason::COUNTER_UNTRUSTED)) && v.wheel_masks[static_cast<size_t>(Reason::COUNTER_UNTRUSTED)] == 4);
}
static void timing_stats_min_max_avg() {
    TimingStats t; const auto p = production_timing_policy();
    t.add(100, 1000, p);                          // 第一个批次只建参考点
    CHECK(t.samples == 0 && t.max_span_us == 900);
    t.add(10000, 11000, p); t.add(19000, 21000, p); t.add(30000, 36000, p);   // dt=10000,10000,15000
    CHECK(t.samples == 3 && t.min_dt_us == 10000 && t.max_dt_us == 15000 && t.average_dt_us() == 11666);
    CHECK(t.last_dt_us == 15000 && t.max_span_us == 6000 && t.below_min == 0 && t.above_max == 0);
    t.add(40000, 40000 + 100, p);                 // dt = 4100 < 5000
    CHECK(t.below_min == 1 && t.min_dt_us == 4100);
    t.add(0, 40100 + 30000, p);                   // dt=30000 > 25000
    CHECK(t.above_max == 1 && t.max_dt_us == 30000);
    t.add(0, 70100, p);                           // dt=0
    t.add(0, 70000, p);                           // 倒退
    CHECK(t.order_errors == 2);
}

// ---- 开机放行状态机 ----
static BootEvidence full_evidence(uint32_t cycles) {
    BootEvidence e; e.consecutive_valid_cycles = cycles;
    e.encoders_trusted = e.timing_approved = e.baseline_established = e.odom_finite =
        e.zero_writes_succeeded = e.command_invalidated = e.no_pending_faults = true;
    return e;
}
static void boot_release_needs_enough_cycles() {
    FaultManager m; const auto policy = production_boot_policy();
    CHECK(m.status().phase == Phase::BOOT_LOCKED && m.locked() && !m.permits_output());
    CHECK(!m.boot_release(full_evidence(policy.min_valid_cycles - 1), policy) && m.locked());
    const auto generation = m.status().generation;
    CHECK(m.boot_release(full_evidence(policy.min_valid_cycles), policy));
    CHECK(m.status().phase == Phase::READY && !m.locked() && m.permits_output() && m.accepts_command());
    CHECK(m.status().generation == generation + 1);
}
static void boot_release_each_condition_required() {
    const auto policy = production_boot_policy();
    for (int n = 0; n < 7; ++n) {
        FaultManager m; auto e = full_evidence(policy.min_valid_cycles);
        bool *flags[] = {&e.encoders_trusted, &e.timing_approved, &e.baseline_established, &e.odom_finite,
                         &e.zero_writes_succeeded, &e.command_invalidated, &e.no_pending_faults};
        *flags[n] = false;
        CHECK(!m.boot_release(e, policy) && m.locked());
    }
}
static void boot_release_policy_must_be_approved() {
    FaultManager m; BootPolicy off;                           // approved=false
    CHECK(!m.boot_release(full_evidence(1000), off) && m.locked());
    BootPolicy zero; zero.approved = true; zero.min_valid_cycles = 0;
    CHECK(!m.boot_release(full_evidence(1000), zero) && m.locked());
}
static void boot_release_never_clears_latch() {
    const auto policy = production_boot_policy();
    for (Reason r : {Reason::ENCODER_READ, Reason::COUNTER_UNTRUSTED, Reason::COUNTER_LIMIT, Reason::DRIVER_WRITE,
                     Reason::NONFINITE_WHEEL, Reason::TIMING_UNAPPROVED, Reason::INIT, Reason::SAMPLE_SKEW}) {
        FaultManager m; m.report(r, 1, 5);
        CHECK(m.status().phase == Phase::FAULT_LATCHED && m.latched());
        CHECK(!m.boot_release(full_evidence(100000), policy));
        CHECK(m.status().phase == Phase::FAULT_LATCHED && m.locked() && !m.permits_output());
        m.healthy_cycle(); CHECK(m.locked());
    }
}
static void boot_release_transient_does_not_latch_nor_release() {
    FaultManager m; const auto policy = production_boot_policy();
    m.report(Reason::DT_SHORT, 0x0f, 1); m.report(Reason::DEADLINE, 0x0f, 2);
    CHECK(m.status().phase == Phase::BOOT_LOCKED && !m.latched());
    CHECK(m.boot_release(full_evidence(policy.min_valid_cycles), policy));    // 瞬态原因不阻止（计数已由调用方清零重来）
    CHECK(m.status().reasons & reason_bit(Reason::DT_SHORT));                  // 历史保留，不被清除
}
static void boot_release_only_from_boot_locked() {
    FaultManager m; const auto policy = production_boot_policy();
    CHECK(m.boot_release(full_evidence(100), policy));
    CHECK(!m.boot_release(full_evidence(100), policy));                        // 已是 READY
    m.report(Reason::DEADLINE, 1, 3); CHECK(m.status().phase == Phase::TRANSIENT_STOP);
    CHECK(!m.boot_release(full_evidence(100), policy));                        // TRANSIENT_STOP 不是开机态
}
static void latched_fault_still_requires_rearm_not_boot_release() {
    FaultManager m; const auto policy = production_boot_policy();
    CHECK(m.boot_release(full_evidence(100), policy));
    m.report(Reason::ENCODER_READ, 1, 10);
    CHECK(m.locked() && m.latched() && !m.boot_release(full_evidence(100), policy));
    RearmEvidence e; e.generation = m.status().generation; e.request_id = 1; e.issued_ms = 10;
    e.cause_cleared = e.encoders_valid = e.encoders_coherent = e.encoders_trusted = e.timing_approved =
        e.driver_initialized = e.zero_writes_succeeded = e.no_old_command = e.command_epoch_invalidated =
        e.pid_reset = e.no_pending_faults = e.control_snapshot_complete = e.no_active_motion_task =
        e.control_baseline_rebuilt = true;
    RearmPolicy rp; rp.approved = true; rp.max_request_age_ms = 10;
    CHECK(!m.begin_rearm(e, 10, rp) && m.locked());                            // 生产构建没有授权来源（Authority::ABSENT）
}

int main() {
    struct Case { const char *name; void (*run)(); };
    const Case cases[] = {
        {"constants_are_consistent", constants_are_consistent},
        {"first_read_is_trusted_baseline", first_read_is_trusted_baseline},
        {"forward_wraps_recenter_safely", forward_wraps_recenter_safely},
        {"reverse_wraps_recenter_safely", reverse_wraps_recenter_safely},
        {"direction_changes_near_recenter", direction_changes_near_recenter},
        {"worst_case_rate_never_hits_limit", worst_case_rate_never_hits_limit},
        {"delta_exactly_at_limit_boundary", delta_exactly_at_limit_boundary},
        {"over_limit_delta_untrusted_not_accumulated", over_limit_delta_is_untrusted_and_not_accumulated},
        {"longer_gap_scales_allowance", longer_gap_scales_allowance},
        {"gap_too_long_or_out_of_order_untrusted", gap_too_long_or_out_of_order_untrusted},
        {"micros_wrap_is_handled", micros_wrap_is_handled},
        {"limit_event_and_suspect_raw", limit_event_and_suspect_raw},
        {"hardware_wrap_detected_if_recenter_missed", hardware_wrap_is_detected_if_recenter_missed},
        {"read_error_not_present_no_state_change", read_error_not_present_and_no_state_change},
        {"recenter_failure_forces_rebaseline", recenter_failure_forces_rebaseline},
        {"int32_accumulator_overflow_is_modular", int32_accumulator_overflow_is_modular},
        {"production_policy_values", production_policy_values},
        {"dt_band_edges", dt_band_edges},
        {"dt_wrap_is_valid", dt_wrap_is_valid},
        {"skew_and_staleness_edges", skew_and_staleness_edges},
        {"dt_transient_order_skew_serious", dt_reasons_are_transient_but_order_skew_are_serious},
        {"unapproved_policy_still_rejected", unapproved_policy_still_rejected},
        {"untrusted_wheel_blocks_batch", untrusted_wheel_blocks_batch},
        {"timing_stats_min_max_avg", timing_stats_min_max_avg},
        {"boot_release_needs_enough_cycles", boot_release_needs_enough_cycles},
        {"boot_release_each_condition_required", boot_release_each_condition_required},
        {"boot_release_policy_must_be_approved", boot_release_policy_must_be_approved},
        {"boot_release_never_clears_latch", boot_release_never_clears_latch},
        {"boot_release_transient_does_not_latch_nor_release", boot_release_transient_does_not_latch_nor_release},
        {"boot_release_only_from_boot_locked", boot_release_only_from_boot_locked},
        {"latched_requires_rearm_not_boot_release", latched_fault_still_requires_rearm_not_boot_release}};
    unsigned failed = 0;
    for (const auto &test : cases) {
        try { test.run(); std::cout << "PASS " << test.name << '\n'; }
        catch (const std::exception &e) { ++failed; std::cout << "FAIL " << test.name << ": " << e.what() << '\n'; }
    }
    return failed ? 1 : 0;
}
