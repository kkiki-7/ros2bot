#ifndef FISHBOT_NATIVE_TEST
#include "fishbot_internal.h"
#endif

// FAULT_MANAGEMENT_BEGIN
using fishbot_safety::Reason;
using fishbot_safety::Phase;
fishbot_safety::FaultManager control_faults;
std::atomic<bool> motion_allowed{false};
std::atomic<uint32_t> pending_control_faults{0};
static portMUX_TYPE fault_status_mux = portMUX_INITIALIZER_UNLOCKED;
static fishbot_safety::FaultStatus fault_status_snapshot{};
static uint32_t fault_status_captured_ms = 0;
// 方案 B：编码器后端为 TrustedPcnt（有推导依据的可信累计），时序策略来自 control_timing.h
// 的具名常量（依据控制任务 10 ms 绝对节拍）。仍然没有任何 config/串口/ROS 入口可以改写这些前提。
fishbot_safety::TimingPolicy encoder_timing_policy = fishbot_safety::production_timing_policy();
extern const fishbot_safety::BootPolicy boot_policy = fishbot_safety::production_boot_policy();
bool have_encoder_baseline = false;
uint32_t last_encoder_sample_us = 0;
// 开机放行计数：BOOT_LOCKED 期间连续“完整有效批次”数。任何故障/无效批次都会清零（见 record_control_fault）。
uint32_t boot_valid_cycles = 0;
// 实测时序统计：控制任务唯一写入，串口 `$command=read_timing` 通过 try-lock 取快照（只读）。
fishbot_safety::TimingStats timing_stats;
static portMUX_TYPE timing_status_mux = portMUX_INITIALIZER_UNLOCKED;
static fishbot_safety::TimingStats timing_stats_snapshot{};
static uint32_t timing_stats_captured_ms = 0;

void publish_fault_snapshot()
{
    motion_allowed.store(control_faults.accepts_command(), std::memory_order_release);
    if (!portTRY_ENTER_CRITICAL(&fault_status_mux, portMUX_TRY_LOCK)) return;
    fault_status_snapshot = control_faults.status();
    fault_status_captured_ms = millis();
    portEXIT_CRITICAL(&fault_status_mux);
}

void publish_timing_snapshot()
{
    if (!portTRY_ENTER_CRITICAL(&timing_status_mux, portMUX_TRY_LOCK)) return; // 锁忙则丢弃，控制周期不等待
    timing_stats_snapshot = timing_stats;
    timing_stats_captured_ms = millis();
    portEXIT_CRITICAL(&timing_status_mux);
}

void record_control_fault(Reason reason, uint8_t wheels)
{
    boot_valid_cycles = 0; // 任何故障/停止原因都让开机放行重新计数
    control_faults.report(reason, wheels, millis());
    if (fishbot_safety::serious(reason))
    {
        motion_allowed.store(false, std::memory_order_release);
        invalidate_motion_command();
    }
    publish_fault_snapshot();
}

void notify_control_deadline()
{
    pending_control_faults.fetch_or(fishbot_safety::reason_bit(Reason::DEADLINE), std::memory_order_release);
}

void notify_control_startup_failure()
{
    pending_control_faults.fetch_or(fishbot_safety::reason_bit(Reason::INIT), std::memory_order_release);
}

void process_control_safety_events()
{
    const uint32_t events = pending_control_faults.exchange(0, std::memory_order_acq_rel);
    for (size_t i = 0; i < fishbot_safety::reason_count; ++i)
        if (events & (uint32_t{1} << i)) record_control_fault(static_cast<Reason>(i), 0x0f);
    if (control_faults.expire_pending_rearm(millis()))
    {
        motion_allowed.store(false, std::memory_order_release);
        invalidate_motion_command();
    }
    publish_fault_snapshot();
}

void print_control_fault_status()
{
    fishbot_safety::FaultStatus snapshot{}; uint32_t captured = 0;
    if (!portTRY_ENTER_CRITICAL(&fault_status_mux, portMUX_TRY_LOCK))
    {
        Serial.println("$fault=unavailable"); return;
    }
    snapshot = fault_status_snapshot; captured = fault_status_captured_ms;
    portEXIT_CRITICAL(&fault_status_mux);
    Serial.printf("$fault=phase:%u,reasons:%lu,generation:%lu,observations:%lu,first_ms:%lu,last_ms:%lu,age_ms:%lu\n",
        static_cast<unsigned>(snapshot.phase), static_cast<unsigned long>(snapshot.reasons),
        static_cast<unsigned long>(snapshot.generation), static_cast<unsigned long>(snapshot.observations),
        static_cast<unsigned long>(snapshot.first_ms), static_cast<unsigned long>(snapshot.last_ms),
        static_cast<unsigned long>(millis() - captured));
    for (size_t i = 0; i < fishbot_safety::reason_count; ++i)
        if (snapshot.counts[i]) Serial.printf("$fault_source=%u,wheels:%u,count:%lu,first_ms:%lu\n",
            static_cast<unsigned>(i), static_cast<unsigned>(snapshot.wheel_masks[i]),
            static_cast<unsigned long>(snapshot.counts[i]), static_cast<unsigned long>(snapshot.first_reason_ms[i]));
}

void print_timing_status()
{
    fishbot_safety::TimingStats t{}; uint32_t captured = 0;
    if (!portTRY_ENTER_CRITICAL(&timing_status_mux, portMUX_TRY_LOCK))
    {
        Serial.println("$timing=unavailable"); return;
    }
    t = timing_stats_snapshot; captured = timing_stats_captured_ms;
    portEXIT_CRITICAL(&timing_status_mux);
    // dt = 相邻两批编码器读取完成时刻之差；span = 一批四路读取的总跨度（即实测 skew）。
    Serial.printf("$timing=samples:%lu,dt_min_us:%lu,dt_max_us:%lu,dt_avg_us:%lu,dt_last_us:%lu,span_max_us:%lu,"
        "order_err:%lu,below_min:%lu,above_max:%lu,policy_min_us:%lu,policy_max_us:%lu,policy_skew_us:%lu,age_ms:%lu\n",
        static_cast<unsigned long>(t.samples), static_cast<unsigned long>(t.min_dt_us),
        static_cast<unsigned long>(t.max_dt_us), static_cast<unsigned long>(t.average_dt_us()),
        static_cast<unsigned long>(t.last_dt_us), static_cast<unsigned long>(t.max_span_us),
        static_cast<unsigned long>(t.order_errors), static_cast<unsigned long>(t.below_min),
        static_cast<unsigned long>(t.above_max), static_cast<unsigned long>(encoder_timing_policy.min_dt_us),
        static_cast<unsigned long>(encoder_timing_policy.max_dt_us), static_cast<unsigned long>(encoder_timing_policy.max_skew_us),
        static_cast<unsigned long>(millis() - captured));
}
// FAULT_MANAGEMENT_END
