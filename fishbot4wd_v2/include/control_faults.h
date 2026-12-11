#pragma once
#include <cstddef>
#include <cstdint>
#include <limits>

#if defined(FISHBOT_TEST_REARM_SEAM) && !defined(FISHBOT_NATIVE_TEST)
#error "FISHBOT_TEST_REARM_SEAM is only available in native tests"
#endif

// Fixed-size policy and state only. The control task is the sole writer.
// This does not authenticate a human or prove hardware counter correctness.
namespace fishbot_safety {
enum class Phase : uint8_t { BOOT_LOCKED, READY, TRANSIENT_STOP, FAULT_LATCHED, REARM_PENDING, REARM_REJECTED };
enum class Reason : uint8_t {
    INIT, ENCODER_READ, MISSING_WHEEL, COUNTER_UNTRUSTED, COUNTER_LIMIT,
    SAMPLE_SKEW, TIMING_UNAPPROVED, DT_ZERO, DT_SHORT, DT_LONG, TIME_ORDER,
    NONFINITE_TARGET, NONFINITE_WHEEL, NONFINITE_ODOM, NONFINITE_OUTPUT, DRIVER_WRITE,
    DEADLINE, COMMAND_STALE, COMMAND_BUSY, INVALID_COMMAND, REARM_DENIED, COUNT
};
constexpr size_t reason_count = static_cast<size_t>(Reason::COUNT);
static_assert(reason_count < 32, "Pending reason mask is 32-bit");
constexpr uint32_t reason_bit(Reason r) { return uint32_t{1} << static_cast<unsigned>(r); }
inline uint32_t increment_saturated(uint32_t value) { return value == UINT32_MAX ? value : value + 1; }
inline bool serious(Reason r) {
    return r != Reason::DEADLINE && r != Reason::COMMAND_STALE && r != Reason::COMMAND_BUSY &&
        r != Reason::INVALID_COMMAND && r != Reason::DT_ZERO && r != Reason::DT_SHORT && r != Reason::DT_LONG;
}
struct FaultStatus {
    Phase phase = Phase::BOOT_LOCKED;
    uint32_t reasons = 0, generation = 0, first_ms = 0, last_ms = 0, observations = 0;
    uint32_t counts[reason_count] = {};
    uint32_t first_reason_ms[reason_count] = {};
    uint8_t wheel_masks[reason_count] = {};
    bool has_first = false;
};
struct EncoderReading {
    int32_t ticks = 0; // Diagnostic raw count unless trusted is explicitly established.
    uint32_t captured_us = 0;
    int32_t error = 0;
    bool present = false, coherent = false, trusted = false, limit_event = false;
};
struct EncoderBatch { EncoderReading wheel[4]; uint32_t started_us = 0, finished_us = 0; };
struct TimingPolicy {
    // No production values until supported by specifications/measurements.
    bool approved = false;
    uint32_t min_dt_us = 0, max_dt_us = 0, max_skew_us = 0;
};
struct Validation {
    uint32_t reasons = 0;
    uint8_t wheel_masks[reason_count] = {};
    bool valid() const { return reasons == 0; }
    void add(Reason r, uint8_t wheels) {
        reasons |= reason_bit(r); wheel_masks[static_cast<size_t>(r)] |= wheels;
    }
};
inline Validation validate_batch(const EncoderBatch &batch, uint32_t previous_us, bool have_previous,
                                 uint32_t now_us, const TimingPolicy &policy) {
    Validation result;
    const bool approved = policy.approved && policy.min_dt_us > 0 &&
        policy.max_dt_us >= policy.min_dt_us && policy.max_dt_us < 0x80000000U &&
        policy.max_skew_us <= policy.max_dt_us;
    if (!approved) result.add(Reason::TIMING_UNAPPROVED, 0x0f);
    const uint32_t span = batch.finished_us - batch.started_us;
    if (span >= 0x80000000U || now_us - batch.finished_us >= 0x80000000U)
        result.add(Reason::TIME_ORDER, 0x0f);
    else if (approved && (span > policy.max_skew_us || now_us - batch.finished_us > policy.max_dt_us))
        result.add(Reason::SAMPLE_SKEW, 0x0f);
    for (size_t i = 0; i < 4; ++i) {
        const auto &s = batch.wheel[i]; const uint8_t mask = uint8_t{1} << i;
        if (!s.present) result.add(Reason::MISSING_WHEEL, mask);
        if (s.error != 0) result.add(Reason::ENCODER_READ, mask);
        if (!s.coherent || !s.trusted) result.add(Reason::COUNTER_UNTRUSTED, mask);
        if (s.limit_event) result.add(Reason::COUNTER_LIMIT, mask);
        if (s.captured_us - batch.started_us > span) result.add(Reason::SAMPLE_SKEW, mask);
    }
    if (have_previous) {
        const uint32_t dt = batch.finished_us - previous_us;
        if (dt == 0) result.add(Reason::DT_ZERO, 0x0f);
        else if (dt >= 0x80000000U) result.add(Reason::TIME_ORDER, 0x0f);
        else if (approved && dt < policy.min_dt_us) result.add(Reason::DT_SHORT, 0x0f);
        else if (approved && dt > policy.max_dt_us) result.add(Reason::DT_LONG, 0x0f);
    }
    return result;
}

// VERIFIED_LOCAL exists only in host tests. It is not a production credential.
enum class Authority : uint8_t {
    ABSENT
#if defined(FISHBOT_TEST_REARM_SEAM)
    , VERIFIED_LOCAL
#endif
};
struct RearmPolicy {
    bool approved = false;
    uint32_t max_request_age_ms = 0;
};
struct RearmEvidence {
    Authority authority = Authority::ABSENT;
    uint32_t generation = 0, request_id = 0, issued_ms = 0;
    bool cause_cleared = false, encoders_valid = false, encoders_coherent = false,
         encoders_trusted = false, timing_approved = false, driver_initialized = false,
         zero_writes_succeeded = false, no_old_command = false,
         command_epoch_invalidated = false, pid_reset = false,
         no_pending_faults = false, control_snapshot_complete = false,
         no_active_motion_task = false, control_baseline_rebuilt = false;
};
// BOOT_LOCKED -> READY 的“开机放行”判据（方案 B）。
// 只能放行“开机后从未发生过严重故障”的 BOOT_LOCKED；FAULT_LATCHED/REARM_* 永远不能由它解除。
// 它不含 Authority：开机放行表达的是“自检条件连续成立”，不是人工授权，更不是对已锁存故障的恢复。
struct BootPolicy {
    bool approved = false;
    uint32_t min_valid_cycles = 0;
};
struct BootEvidence {
    uint32_t consecutive_valid_cycles = 0;   // 连续“完整有效批次”数，任何无效/故障拍清零
    bool encoders_trusted = false,           // 四轮 present/coherent/trusted 且无 limit_event
         timing_approved = false,            // 时序策略已批准且本拍 dt/skew/新鲜度全部通过
         baseline_established = false,       // 运动学基线已建立（不是刚 rebase 的那一拍）
         odom_finite = false,                // 里程计/轮速均为有限值
         zero_writes_succeeded = false,      // 本拍四轮写零成功（DRIVER_WRITE 未发生）
         command_invalidated = false,        // 旧命令/epoch 已作废，放行后必须收到新的有效命令
         no_pending_faults = false;          // 通信侧无待处理故障通知
};
class FaultManager {
    FaultStatus status_{};
    bool latched_ = false, exhausted_ = false;
    uint32_t pending_generation_ = 0, pending_request_id_ = 0,
             pending_started_ms_ = 0, pending_max_age_ms_ = 0;
    void advance_generation() {
        if (status_.generation == UINT32_MAX) exhausted_ = true;
        else ++status_.generation;
    }
    void clear_pending_rearm() {
        pending_generation_ = pending_request_id_ = pending_started_ms_ = pending_max_age_ms_ = 0;
    }
    void reject_rearm(uint32_t now_ms) {
        clear_pending_rearm();
        report(Reason::REARM_DENIED, 0, now_ms);
        status_.phase = Phase::REARM_REJECTED;
    }
    bool request_is_fresh(const RearmEvidence &e, uint32_t now_ms,
                          const RearmPolicy &policy) const {
        if (!policy.approved || policy.max_request_age_ms == 0 ||
            policy.max_request_age_ms >= 0x80000000U || e.request_id == 0)
            return false;
        const uint32_t age_ms = now_ms - e.issued_ms;
        return age_ms < 0x80000000U && age_ms <= policy.max_request_age_ms;
    }
    bool recovery_evidence(const RearmEvidence &e, uint32_t now_ms,
                           const RearmPolicy &policy) const {
        bool authority_valid = false;
#if defined(FISHBOT_TEST_REARM_SEAM)
        authority_valid = e.authority == Authority::VERIFIED_LOCAL;
#endif
        return authority_valid && !exhausted_ && status_.generation < UINT32_MAX &&
            e.generation == status_.generation && request_is_fresh(e, now_ms, policy) &&
            e.cause_cleared && e.encoders_valid && e.encoders_coherent && e.encoders_trusted &&
            e.timing_approved && e.driver_initialized && e.zero_writes_succeeded &&
            e.no_old_command && e.command_epoch_invalidated && e.pid_reset && e.no_pending_faults &&
            e.control_snapshot_complete && e.no_active_motion_task && e.control_baseline_rebuilt;
    }
public:
    const FaultStatus &status() const { return status_; }
    bool locked() const { return latched_ || status_.phase == Phase::BOOT_LOCKED ||
        status_.phase == Phase::REARM_PENDING || status_.phase == Phase::REARM_REJECTED; }
    bool latched() const { return latched_; }
    bool accepts_command() const { return !locked(); }
    bool permits_output() const { return status_.phase == Phase::READY && !latched_; }
    void report(Reason reason, uint8_t wheels, uint32_t now_ms) {
        const size_t id = static_cast<size_t>(reason);
        if (id >= reason_count) return;
        if (!status_.has_first) { status_.first_ms = now_ms; status_.has_first = true; }
        status_.last_ms = now_ms;
        status_.observations = increment_saturated(status_.observations);
        if (status_.counts[id] == 0) status_.first_reason_ms[id] = now_ms;
        status_.counts[id] = increment_saturated(status_.counts[id]);
        status_.wheel_masks[id] |= wheels;
        status_.reasons |= reason_bit(reason);
        if (serious(reason) || status_.phase == Phase::REARM_PENDING) {
            // A stop arriving during the two-phase grant supersedes that grant,
            // including a normally transient deadline/command stop.
            clear_pending_rearm();
            latched_ = true; advance_generation();
            status_.phase = serious(reason) ? Phase::FAULT_LATCHED : Phase::REARM_REJECTED;
        } else if (!locked()) status_.phase = Phase::TRANSIENT_STOP;
    }
    void healthy_cycle() {
        // 单拍“数据好”既不解除 BOOT_LOCKED，也不解除任何锁存；
        // BOOT_LOCKED 只能经 boot_release() 的多拍判据放行，锁存只能经 begin/commit_rearm()。
        if (!locked()) status_.phase = Phase::READY;
    }
    // 开机放行：仅当 phase==BOOT_LOCKED 且从未锁存。成功后代际 +1（使任何旧授权票据失效），
    // 不清历史原因掩码（历史就是历史）。放行后输出仍要求新的有效速度命令（epoch 已作废）。
    bool boot_release(const BootEvidence &e, const BootPolicy &policy) {
        if (status_.phase != Phase::BOOT_LOCKED || latched_ || exhausted_ ||
            status_.generation == UINT32_MAX) return false;
        if (!policy.approved || policy.min_valid_cycles == 0 ||
            e.consecutive_valid_cycles < policy.min_valid_cycles) return false;
        if (!(e.encoders_trusted && e.timing_approved && e.baseline_established && e.odom_finite &&
              e.zero_writes_succeeded && e.command_invalidated && e.no_pending_faults)) return false;
        advance_generation();
        status_.phase = Phase::READY;
        return true;
    }
    bool begin_rearm(const RearmEvidence &e, uint32_t now_ms, const RearmPolicy &policy) {
        if (!locked() || status_.phase == Phase::REARM_PENDING ||
            !recovery_evidence(e, now_ms, policy)) {
            reject_rearm(now_ms); return false;
        }
        pending_generation_ = status_.generation;
        pending_request_id_ = e.request_id;
        pending_started_ms_ = now_ms;
        pending_max_age_ms_ = policy.max_request_age_ms;
        status_.phase = Phase::REARM_PENDING; return true;
    }
    bool commit_rearm(const RearmEvidence &e, uint32_t now_ms, const RearmPolicy &policy) {
        const uint32_t pending_age_ms = now_ms - pending_started_ms_;
        if (status_.phase != Phase::REARM_PENDING || pending_generation_ != status_.generation ||
            pending_request_id_ != e.request_id || pending_age_ms >= 0x80000000U ||
            pending_age_ms > pending_max_age_ms_ || !recovery_evidence(e, now_ms, policy)) {
            reject_rearm(now_ms); return false;
        }
        // No command is part of this transition. Caller must have invalidated
        // epoch/reset PID/confirmed zero and must require a subsequent command.
        clear_pending_rearm();
        latched_ = false; advance_generation();
        status_.phase = Phase::READY; return true;
    }
    bool expire_pending_rearm(uint32_t now_ms) {
        if (status_.phase != Phase::REARM_PENDING) return false;
        const uint32_t age_ms = now_ms - pending_started_ms_;
        if (age_ms < 0x80000000U && age_ms <= pending_max_age_ms_) return false;
        reject_rearm(now_ms); return true;
    }
};
} // namespace fishbot_safety

// 时序策略常量与统计放在单独头文件（依赖上面的 TimingPolicy/BootPolicy 定义，故置于文件末尾包含）。
#include "control_timing.h"
