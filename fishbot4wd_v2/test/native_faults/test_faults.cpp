#include <atomic>
#include <chrono>
#include <future>
#include <iostream>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>
#include "checked_control_io.h"
#include "Kinematics.h"
#include "PidController.h"
#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while (0)
struct portMUX_TYPE { std::mutex mutex; };
#define portMUX_INITIALIZER_UNLOCKED {}
#define portMUX_TRY_LOCK 0
#define portTRY_ENTER_CRITICAL(mux, timeout) (mux)->mutex.try_lock()
#define portENTER_CRITICAL(mux) (mux)->mutex.lock()
#define portEXIT_CRITICAL(mux) (mux)->mutex.unlock()
FaultTestSerial Serial;
static uint32_t clock_us = 100000, clock_ms = 100;
uint32_t micros() { return clock_us; }
uint32_t millis() { return clock_ms; }
static int call_number = 0, fail_at = -1, pwm_fail_wheel = -1;
static bool fail_zero = false;
static int16_t raw_counts[4] = {};
static uint32_t raw_events[4] = {};
static int read_fail_wheel = -1;
static std::vector<pcnt_config_t> pcnt_configs;
static std::vector<float> duty_writes;
static int duty_attempts[4] = {};
static esp_err_t next_io() { return ++call_number == fail_at ? ESP_ERR_INVALID_STATE : ESP_OK; }
esp_err_t pcnt_unit_config(const pcnt_config_t *p) { pcnt_configs.push_back(*p); return next_io(); }
esp_err_t pcnt_counter_pause(pcnt_unit_t) { return next_io(); }
esp_err_t pcnt_intr_disable(pcnt_unit_t) { return next_io(); }
static int pcnt_clear_calls[4] = {};
esp_err_t pcnt_counter_clear(pcnt_unit_t u) { raw_counts[u] = 0; raw_events[u] = 0; ++pcnt_clear_calls[u]; return next_io(); }
esp_err_t pcnt_set_filter_value(pcnt_unit_t, uint16_t v) { CHECK(v == 1000); return next_io(); }
esp_err_t pcnt_filter_enable(pcnt_unit_t) { return next_io(); }
esp_err_t pcnt_event_enable(pcnt_unit_t, uint32_t) { return next_io(); }
esp_err_t pcnt_counter_resume(pcnt_unit_t) { return next_io(); }
esp_err_t pcnt_get_counter_value(pcnt_unit_t u, int16_t *p) {
    if (u == read_fail_wheel) return ESP_ERR_INVALID_STATE;
    *p = raw_counts[u]; return next_io();
}
esp_err_t pcnt_get_event_status(pcnt_unit_t u, uint32_t *p) { *p = raw_events[u]; return next_io(); }
esp_err_t mcpwm_gpio_init(mcpwm_unit_t, mcpwm_io_signals_t, int) { return next_io(); }
esp_err_t mcpwm_init(mcpwm_unit_t, mcpwm_timer_t, const mcpwm_config_t *p) {
    CHECK(p->frequency == 5000 && p->cmpr_a == 0 && p->cmpr_b == 0); return next_io();
}
static unsigned wheel_id(mcpwm_unit_t u, mcpwm_timer_t t) { return u == MCPWM_UNIT_1 ? 3 : static_cast<unsigned>(t); }
esp_err_t mcpwm_set_signal_low(mcpwm_unit_t, mcpwm_timer_t, mcpwm_operator_t) { return next_io(); }
esp_err_t mcpwm_set_duty(mcpwm_unit_t u, mcpwm_timer_t t, mcpwm_operator_t, float value) {
    const auto i = wheel_id(u, t); ++duty_attempts[i]; duty_writes.push_back(value);
    if (static_cast<int>(i) == pwm_fail_wheel && (value != 0 || fail_zero)) return ESP_ERR_INVALID_STATE;
    return next_io();
}
esp_err_t mcpwm_set_duty_type(mcpwm_unit_t, mcpwm_timer_t, mcpwm_operator_t, int) { return next_io(); }
static struct Config {
    float kinematics_pid_kp() { return .8f; } float kinematics_pid_ki() { return .05f; }
    float kinematics_pid_kd() { return 0; } float kinematics_pid_out_limit() { return 100; }
} config;
PidController pid_controller[4];
#include "turn_feedforward.h"
static float live_pid_out_limit = 100.0f; // fishbot.cpp 新增：前馈后钳位用的生效 out_limit

CheckedMotor motor;
TrustedPcnt encoders[4];
Kinematics kinematics;
struct geometry_msgs__msg__Twist { struct { double x = 0, y = 0, z = 0; } linear, angular; };
#ifndef FISHBOT_NATIVE_TEST
#define FISHBOT_NATIVE_TEST 1
#endif
void invalidate_motion_command();
#include "../../src/fault_manager.cpp"
#include "../../src/pid_handoff.cpp"
static unsigned published_samples = 0;
static void update_sensor_snapshot(bool) { ++published_samples; }
#include "../../src/control_loop.cpp"
#define FISHBOT_NATIVE_TWIST_ONLY 1
#include "../../src/transport_uros.cpp"
#undef FISHBOT_NATIVE_TWIST_ONLY
using namespace fishbot_safety;

static uint32_t authorization_sequence = 0;
static RearmPolicy rearm_policy() { RearmPolicy p; p.approved = true; p.max_request_age_ms = 10; return p; }
static RearmEvidence evidence(FaultManager &manager, uint32_t request_id, uint32_t issued_ms) {
    RearmEvidence e; e.authority = Authority::VERIFIED_LOCAL; e.generation = manager.status().generation;
    e.request_id = request_id; e.issued_ms = issued_ms;
    e.cause_cleared = e.encoders_valid = e.encoders_coherent = e.encoders_trusted =
        e.timing_approved = e.driver_initialized = e.zero_writes_succeeded =
        e.no_old_command = e.command_epoch_invalidated = e.pid_reset = e.no_pending_faults =
        e.control_snapshot_complete = e.no_active_motion_task = e.control_baseline_rebuilt = true;
    return e; // Synthetic evidence only. No production adapter creates it.
}
static void trusted_test_authorization() {
    stop_fishbot_motion(); const uint32_t now = millis();
    auto e = evidence(control_faults, ++authorization_sequence, now);
    CHECK(control_faults.begin_rearm(e, now, rearm_policy()));
    CHECK(control_faults.commit_rearm(e, now, rearm_policy()));
    publish_fault_snapshot();
}
static void reset() {
    clock_us = 100000; clock_ms = 100; call_number = 0; fail_at = -1; pwm_fail_wheel = -1;
    fail_zero = false; read_fail_wheel = -1; pcnt_configs.clear(); duty_writes.clear(); Serial.output.clear();
    authorization_sequence = 0;
    for (auto &v : raw_counts) v = 0;
    for (auto &v : raw_events) v = 0;
    for (auto &v : duty_attempts) v = 0;
    control_faults = FaultManager(); motion_allowed = false; pending_control_faults = 0;
    fault_status_snapshot = {}; fault_status_captured_ms = 0;
    motion_command = {}; motion_command_epoch = 0; have_encoder_baseline = false; last_encoder_sample_us = 0;
    encoder_timing_policy = {}; pending_pid_configuration = {}; published_samples = 0;
    boot_valid_cycles = 0; timing_stats = {}; timing_stats_snapshot = {}; timing_stats_captured_ms = 0;
    for (auto &v : pcnt_clear_calls) v = 0;
    motor = CheckedMotor();
    for (size_t i = 0; i < 4; ++i) {
        encoders[i] = TrustedPcnt();
        CHECK(encoders[i].init(i, 1, 2)); CHECK(motor.attachMotor(i, 1, 2));
        pid_controller[i] = PidController(); pid_controller[i].reset();
        pid_controller[i].update_pid(.8f, .05f, 0); pid_controller[i].out_limit(-100, 100);
    }
    kinematics = Kinematics();
    for (size_t i = 0; i < 4; ++i) kinematics.set_motor_param(i, 103130);
    kinematics.set_kinematic_param(170.f); kinematics.set_kinematic_calib(1, 1, 1, 1);
    duty_writes.clear(); call_number = 0; for (auto &v : duty_attempts) v = 0;
}
static EncoderBatch batch(uint32_t stamp = 100000) {
    EncoderBatch b{}; b.started_us = b.finished_us = stamp;
    for (auto &w : b.wheel) { w.present = w.coherent = w.trusted = true; w.captured_us = stamp; w.ticks = 1; }
    return b;
}
static TimingPolicy policy() { TimingPolicy p; p.approved = true; p.min_dt_us = 10; p.max_dt_us = 20000; p.max_skew_us = 100; return p; }
static void prepare_run() {
    encoder_timing_policy = policy(); trusted_test_authorization();
    const int32_t zero[4] = {}; kinematics.rebase_motor_ticks(90000, zero);
    last_encoder_sample_us = 90000; have_encoder_baseline = true;
    geometry_msgs__msg__Twist msg; msg.linear.x = .05; callback_twist_subscription_(&msg);
    duty_writes.clear(); for (auto &v : duty_attempts) v = 0;
}
static void all_zero_attempted() {
    for (auto attempts : duty_attempts) CHECK(attempts >= 1);
    CHECK(duty_writes.size() >= 4);
    for (size_t i = duty_writes.size() - 4; i < duty_writes.size(); ++i) CHECK(duty_writes[i] == 0);
    for (const auto &pid : pid_controller) CHECK(pid.target_ == 0 && pid.error_sum_ == 0);
}
static void unapproved_timing_remains_locked() {
    // 时序策略未批准（测试里显式置空）时，即使计数器可信也必须锁存，且不发布测量。
    encoder_timing_policy = {};
    loop_fishbot_control(); CHECK(control_faults.locked() && !motion_allowed.load());
    CHECK(control_faults.status().reasons & reason_bit(Reason::TIMING_UNAPPROVED));
    CHECK(!(control_faults.status().reasons & reason_bit(Reason::COUNTER_UNTRUSTED)));
    CHECK(published_samples == 0); all_zero_attempted();
}
static void raw_read_error() {
    for (int i = 0; i < 4; ++i) {
        read_fail_wheel = i; auto s = encoders[i].read(); CHECK(!s.present && s.error != 0 && !s.trusted);
    }
}
static void trusted_first_read_is_baseline() {
    for (int value : {-99, 0, 99}) {
        TrustedPcnt e; CHECK(e.init(0, 1, 2)); raw_counts[0] = value;
        auto s = e.read(); CHECK(s.present && s.coherent && s.trusted && !s.limit_event && s.ticks == 0 && s.error == 0);
    }
}
static void limit_event_never_trusted() {
    // 限值事件位、或读数逼近硬件限值，都必须判 limit_event 且不可信。
    raw_events[0] = PCNT_EVT_H_LIM; auto a = encoders[0].read(); CHECK(a.limit_event && !a.coherent && !a.trusted);
    raw_events[0] = 0; raw_counts[1] = 30000; auto b = encoders[1].read(); CHECK(b.limit_event && !b.trusted);
    raw_counts[2] = -30000; auto c = encoders[2].read(); CHECK(c.limit_event && !c.trusted);
}
static void hardware_limits_configured() {
    for (const auto &cfg : pcnt_configs) CHECK(cfg.counter_h_lim == 32767 && cfg.counter_l_lim == -32767);
    CHECK(pcnt_configs.size() == 8);
}
static void initialization_errors() {
    for (int n = 1; n <= 10; ++n) { TrustedPcnt d; call_number = 0; fail_at = n; CHECK(!d.init(0, 1, 2)); CHECK(!d.read().present); }
    fail_at = -1; CHECK(!encoders[0].init(4, 1, 2));
}
static void motor_init_and_write_errors() {
    for (int n = 1; n <= 6; ++n) { CheckedMotor m; call_number = 0; fail_at = n; CHECK(!m.attachMotor(0, 1, 2)); }
    fail_at = -1;
    for (int n = 1; n <= 3; ++n) { call_number = 0; fail_at = n; CHECK(!motor.updateMotorSpeed(0, 20)); }
    fail_at = -1; CHECK(!motor.updateMotorSpeed(4, 0) && !motor.updateMotorSpeed(0, 101));
}
static void normal_four_wheel_control() { prepare_run(); run_control_cycle(batch()); CHECK(published_samples == 1 && !control_faults.locked()); CHECK(duty_writes.size() == 4); }
static void invalid_group(Reason expected, const EncoderBatch &b) {
    prepare_run(); const auto old_x = kinematics.odom().x;
    run_control_cycle(b); CHECK(control_faults.status().reasons & reason_bit(expected));
    CHECK(kinematics.odom().x == old_x);
    CHECK(published_samples == 0); all_zero_attempted();
}
static void single_missing() { auto b = batch(); b.wheel[2].present = false; invalid_group(Reason::MISSING_WHEEL, b); CHECK(control_faults.status().wheel_masks[static_cast<size_t>(Reason::MISSING_WHEEL)] == 4); }
static void multiple_read_failures() { auto b = batch(); b.wheel[0].error = b.wheel[3].error = 9; invalid_group(Reason::ENCODER_READ, b); CHECK(control_faults.status().wheel_masks[static_cast<size_t>(Reason::ENCODER_READ)] == 9); }
static void inconsistent_snapshot() { auto b = batch(); b.wheel[1].coherent = false; invalid_group(Reason::COUNTER_UNTRUSTED, b); }
static void limit_fault() { auto b = batch(); b.wheel[3].limit_event = true; invalid_group(Reason::COUNTER_LIMIT, b); }
static void unapproved_timing() { auto b = batch(); auto v = validate_batch(b, 90000, true, 100000, {}); CHECK(v.reasons & reason_bit(Reason::TIMING_UNAPPROVED)); }
static void dt_zero() { auto v = validate_batch(batch(), 100000, true, 100000, policy()); CHECK(v.reasons & reason_bit(Reason::DT_ZERO)); }
static void dt_short() { auto v = validate_batch(batch(), 99999, true, 100000, policy()); CHECK(v.reasons & reason_bit(Reason::DT_SHORT)); }
static void dt_long() { auto v = validate_batch(batch(), 1, true, 100000, policy()); CHECK(v.reasons & reason_bit(Reason::DT_LONG)); }
static void time_wrap() { auto v = validate_batch(batch(100), UINT32_MAX - 9999, true, 100, policy()); CHECK(v.valid()); }
static void time_backwards() { auto v = validate_batch(batch(), 100001, true, 100000, policy()); CHECK(v.reasons & reason_bit(Reason::TIME_ORDER)); }
static void stale_sample() { auto v = validate_batch(batch(), 90000, true, 200000, policy()); CHECK(v.reasons & reason_bit(Reason::SAMPLE_SKEW)); }
static void mismatched_wheel_time() { auto b = batch(); b.wheel[1].captured_us += 1; invalid_group(Reason::SAMPLE_SKEW, b); }
static void sample_span() { auto b = batch(); b.started_us -= 101; auto v = validate_batch(b, 90000, true, 100000, policy()); CHECK(v.reasons & reason_bit(Reason::SAMPLE_SKEW)); }
static void nonfinite_target_latched() { prepare_run(); motion_command.wheel[3] = std::numeric_limits<float>::infinity(); run_control_cycle(batch()); CHECK(control_faults.locked()); all_zero_attempted(); }
static void nonfinite_output_latched() { prepare_run(); pid_controller[3].kp_ = std::numeric_limits<float>::quiet_NaN(); run_control_cycle(batch()); CHECK(control_faults.status().reasons & reason_bit(Reason::NONFINITE_OUTPUT)); all_zero_attempted(); }
static void driver_failure_latched() { prepare_run(); pwm_fail_wheel = 1; run_control_cycle(batch()); CHECK(control_faults.status().wheel_masks[static_cast<size_t>(Reason::DRIVER_WRITE)] == 2); all_zero_attempted(); }
static void zero_failure_stays_latched() { prepare_run(); pwm_fail_wheel = 3; fail_zero = true; stop_fishbot_motion(); CHECK(control_faults.locked()); all_zero_attempted(); }
static void transient_no_unlock_latch() { prepare_run(); record_control_fault(Reason::DEADLINE, 15); CHECK(control_faults.status().phase == Phase::TRANSIENT_STOP); record_control_fault(Reason::ENCODER_READ, 1); record_control_fault(Reason::COMMAND_STALE, 15); CHECK(control_faults.locked() && !motion_allowed.load()); }
static void epoch_and_pid_reset() { prepare_run(); const auto e = motion_command_epoch.load(); pid_controller[0].error_sum_ = 80; record_control_fault(Reason::ENCODER_READ, 1); stop_fishbot_motion(); CHECK(motion_command_epoch.load() != e); all_zero_attempted(); }
static void normal_command_cannot_unlock() { prepare_run(); record_control_fault(Reason::DRIVER_WRITE, 2); const auto e = motion_command.epoch; geometry_msgs__msg__Twist msg; msg.linear.x = .1; for (int n = 0; n < 10; ++n) callback_twist_subscription_(&msg); CHECK(control_faults.locked() && motion_command.epoch == e); }
static void reconnect_config_cannot_unlock() { prepare_run(); record_control_fault(Reason::ENCODER_READ, 1); invalidate_motion_command(); for (int n = 0; n < 20; ++n) stage_pid_configuration(); apply_pending_pid_configuration(); CHECK(control_faults.locked() && !motion_allowed.load()); }
static void healthy_data_not_authorization() { prepare_run(); record_control_fault(Reason::ENCODER_READ, 1); control_faults.healthy_cycle(); run_control_cycle(batch()); CHECK(control_faults.locked()); all_zero_attempted(); }
static void rearm_missing_authority() { FaultManager m; auto e = evidence(m, 1, 1); e.authority = Authority::ABSENT; CHECK(!m.begin_rearm(e, 1, rearm_policy()) && m.locked()); }
static void rearm_each_precondition() {
        for (int n = 0; n < 14; ++n) {
        FaultManager m; auto e = evidence(m, 1, 1);
        bool *conditions[] = {&e.cause_cleared, &e.encoders_valid, &e.encoders_coherent,
            &e.encoders_trusted, &e.timing_approved, &e.driver_initialized,
            &e.zero_writes_succeeded, &e.no_old_command, &e.command_epoch_invalidated,
            &e.pid_reset, &e.no_pending_faults,
            &e.control_snapshot_complete, &e.no_active_motion_task, &e.control_baseline_rebuilt};
        *conditions[n] = false;
        CHECK(!m.begin_rearm(e, 1, rearm_policy()) && m.locked());
    }
}
static void mock_authorization_requires_new_command() { prepare_run(); record_control_fault(Reason::ENCODER_READ, 1); trusted_test_authorization(); CHECK(!control_faults.locked()); run_control_cycle(batch()); CHECK(control_faults.status().phase == Phase::TRANSIENT_STOP); all_zero_attempted(); }
static void rearm_new_fault_between_phases() { FaultManager m; auto e = evidence(m, 1, 0); CHECK(m.begin_rearm(e, 0, rearm_policy())); m.report(Reason::ENCODER_READ, 1, 1); CHECK(!m.commit_rearm(e, 2, rearm_policy()) && m.locked()); }
static void rearm_duplicate_and_stale() { FaultManager m; auto e = evidence(m, 1, 0); CHECK(m.begin_rearm(e, 0, rearm_policy()) && m.commit_rearm(e, 0, rearm_policy())); CHECK(!m.begin_rearm(e, 1, rearm_policy()) && m.locked()); }
static void rearm_stop_and_pending_fault() { prepare_run(); record_control_fault(Reason::ENCODER_READ, 1); auto e = evidence(control_faults, 1, millis()); CHECK(control_faults.begin_rearm(e, millis(), rearm_policy())); notify_control_startup_failure(); process_control_safety_events(); CHECK(!control_faults.commit_rearm(e, millis(), rearm_policy())); }
static void boot_restart_not_authorization() { FaultManager m; auto e = evidence(m, 1, 1); CHECK(m.begin_rearm(e, 1, rearm_policy()) && m.commit_rearm(e, 1, rearm_policy())); m = FaultManager(); CHECK(m.locked() && !m.permits_output()); }
static void rearm_request_id_required() { FaultManager m; auto e = evidence(m, 0, 1); CHECK(!m.begin_rearm(e, 1, rearm_policy()) && m.locked()); }
static void rearm_unapproved_policy_denied() { FaultManager m; auto e = evidence(m, 1, 1); CHECK(!m.begin_rearm(e, 1, RearmPolicy{}) && m.locked()); }
static void rearm_expired_before_begin() { FaultManager m; auto e = evidence(m, 1, 100); CHECK(!m.begin_rearm(e, 111, rearm_policy()) && m.locked()); }
static void rearm_expiry_during_pending() { FaultManager m; auto e = evidence(m, 7, 100); CHECK(m.begin_rearm(e, 105, rearm_policy())); CHECK(!m.expire_pending_rearm(110)); CHECK(m.expire_pending_rearm(116)); CHECK(!m.commit_rearm(e, 116, rearm_policy()) && m.locked()); }
static void rearm_request_id_mismatch() { FaultManager m; auto e = evidence(m, 7, 100); CHECK(m.begin_rearm(e, 100, rearm_policy())); e.request_id = 8; CHECK(!m.commit_rearm(e, 101, rearm_policy()) && m.locked()); }
static void rearm_request_id_wrap_safe_age() { FaultManager m; auto e = evidence(m, 9, UINT32_MAX - 4); CHECK(m.begin_rearm(e, UINT32_MAX - 2, rearm_policy())); CHECK(m.commit_rearm(e, 2, rearm_policy())); }
static void rearm_future_timestamp_denied() { FaultManager m; auto e = evidence(m, 1, 20); CHECK(!m.begin_rearm(e, 10, rearm_policy()) && m.locked()); }
static void rearm_retry_requires_fresh_generation_request() {
    FaultManager m; auto bad = evidence(m, 1, 1); bad.authority = Authority::ABSENT;
    CHECK(!m.begin_rearm(bad, 1, rearm_policy()));
    auto retry = evidence(m, 2, 2);
    CHECK(m.begin_rearm(retry, 2, rearm_policy()));
    CHECK(m.commit_rearm(retry, 2, rearm_policy()) && m.permits_output());
}
static void rearm_timeout_invalidates_epoch_in_control_loop() {
    prepare_run(); record_control_fault(Reason::ENCODER_READ, 1);
    auto e = evidence(control_faults, 44, millis());
    CHECK(control_faults.begin_rearm(e, millis(), rearm_policy()));
    const uint32_t old_epoch = motion_command_epoch.load();
    clock_ms += 11; clock_us += 11000;
    process_control_safety_events();
    CHECK(control_faults.locked() && control_faults.status().phase == Phase::REARM_REJECTED);
    CHECK(motion_command_epoch.load() != old_epoch && !motion_allowed.load());
}
static void duplicate_fault_notifications_are_coalesced() {
    for (int n = 0; n < 5; ++n) notify_control_startup_failure();
    process_control_safety_events();
    CHECK(control_faults.status().counts[static_cast<size_t>(Reason::INIT)] == 1);
    notify_control_startup_failure(); process_control_safety_events();
    CHECK(control_faults.status().counts[static_cast<size_t>(Reason::INIT)] == 2);
}
static void counts_and_times() { FaultManager m; m.report(Reason::ENCODER_READ, 1, 0); m.report(Reason::ENCODER_READ, 8, 9); CHECK(m.status().has_first && m.status().first_ms == 0 && m.status().last_ms == 9 && m.status().counts[1] == 2 && m.status().wheel_masks[1] == 9); CHECK(increment_saturated(UINT32_MAX) == UINT32_MAX && increment_saturated(UINT32_MAX - 1) == UINT32_MAX); }
static void status_read_only() { prepare_run(); record_control_fault(Reason::ENCODER_READ, 1); auto generation = control_faults.status().generation; print_control_fault_status(); CHECK(Serial.output.find("$fault=") != std::string::npos && control_faults.status().generation == generation && control_faults.locked()); }
static void state_lock_never_waits() {
    std::promise<void> held;
    std::thread other([&]() { fault_status_mux.mutex.lock(); held.set_value(); std::this_thread::sleep_for(std::chrono::milliseconds(200)); fault_status_mux.mutex.unlock(); });
    held.get_future().wait(); const auto start = std::chrono::steady_clock::now();
    record_control_fault(Reason::ENCODER_READ, 1); stop_fishbot_motion(); print_control_fault_status();
    const bool fast = std::chrono::steady_clock::now() - start < std::chrono::milliseconds(150);
    other.join(); CHECK(fast && control_faults.locked() && Serial.output.find("unavailable") != std::string::npos);
}
static void concurrent_notifications() {
    prepare_run(); std::atomic<bool> done{false};
    std::thread comm([&]() { for (int n = 0; n < 20000; ++n) notify_control_startup_failure(); done = true; });
    do { process_control_safety_events(); } while (!done.load()); comm.join(); process_control_safety_events();
    CHECK(control_faults.locked() && !motion_allowed.load());
}
static void old_new_command_interleave() { prepare_run(); const auto old = motion_command; record_control_fault(Reason::ENCODER_READ, 1); trusted_test_authorization(); motion_command = old; run_control_cycle(batch()); all_zero_attempted(); }
static void encoder_rebase_no_fake_integration() { prepare_run(); have_encoder_baseline = false; const float before = kinematics.odom().x; run_control_cycle(batch()); CHECK(kinematics.odom().x == before && published_samples == 0); all_zero_attempted(); }
static void saturated_generation_cannot_grant() {
    FaultManager m;
    auto &seed = const_cast<FaultStatus &>(m.status()); // Test-only seed, no production setter.
    seed.generation = UINT32_MAX - 1; seed.observations = UINT32_MAX;
    seed.counts[static_cast<size_t>(Reason::ENCODER_READ)] = UINT32_MAX;
    m.report(Reason::ENCODER_READ, 1, 1);
    CHECK(m.status().generation == UINT32_MAX && m.status().observations == UINT32_MAX);
    CHECK(m.status().counts[static_cast<size_t>(Reason::ENCODER_READ)] == UINT32_MAX);
    auto e = evidence(m, 1, 2); CHECK(!m.begin_rearm(e, 2, rearm_policy()) && m.locked());
}
static void nonfinite_odom_rejected() {
    prepare_run(); kinematics.set_kinematic_calib(1, std::numeric_limits<float>::infinity(), 1, 1);
    run_control_cycle(batch()); CHECK(control_faults.status().reasons & reason_bit(Reason::NONFINITE_ODOM));
    all_zero_attempted();
}
static void repeated_transitions() {
    FaultManager m;
    for (unsigned n = 0; n < 1000; ++n) {
        m.report(Reason::ENCODER_READ, uint8_t{1} << (n % 4), n);
        m.healthy_cycle(); CHECK(m.locked());
        auto e = evidence(m, n + 1, n); CHECK(m.begin_rearm(e, n, rearm_policy()));
        CHECK(m.commit_rearm(e, n, rearm_policy()) && m.permits_output());
    }
    CHECK(m.status().counts[static_cast<size_t>(Reason::ENCODER_READ)] == 1000);
}
static void locked_valid_samples_keep_time_baseline() {
    prepare_run(); record_control_fault(Reason::ENCODER_READ, 1);
    run_control_cycle(batch());
    CHECK(control_faults.locked());
    clock_ms = 110; clock_us = 110000;
    auto b = batch(clock_us); for (auto &w : b.wheel) w.ticks = 2;
    run_control_cycle(b); CHECK(control_faults.locked());
    trusted_test_authorization();
    geometry_msgs__msg__Twist msg; msg.linear.x = .05; callback_twist_subscription_(&msg);
    clock_ms = 120; clock_us = 120000; b = batch(clock_us); for (auto &w : b.wheel) w.ticks = 3;
    run_control_cycle(b);
    CHECK(std::abs(kinematics.motor_speed(0) - 10.313f) < 1e-5f && control_faults.permits_output());
}
static void transient_stop_cancels_pending_grant() {
    FaultManager m; auto e = evidence(m, 1, 0); CHECK(m.begin_rearm(e, 0, rearm_policy()));
    m.report(Reason::DEADLINE, 15, 1);
    CHECK(!m.commit_rearm(e, 2, rearm_policy()) && m.locked());
}
static void commands_concurrent_with_latch() {
    prepare_run(); std::atomic<bool> started{false};
    std::thread comm([&]() {
        geometry_msgs__msg__Twist msg; msg.linear.x = .05; started = true;
        for (unsigned n = 0; n < 20000; ++n) callback_twist_subscription_(&msg);
    });
    while (!started.load()) std::this_thread::yield();
    record_control_fault(Reason::ENCODER_READ, 1); stop_fishbot_motion();
    comm.join(); run_control_cycle(batch());
    CHECK(control_faults.locked() && !motion_allowed.load()); all_zero_attempted();
}

// ---- 方案 B：可信计数 + 已批准时序 + 开机放行（走真实 loop_fishbot_control / run_control_cycle / TrustedPcnt）----
static void tick_clock(uint32_t us = 10000) { clock_us += us; clock_ms += us / 1000; }
static void hw_move(int unit, int n) {   // 硬件模型：到 ±32767 复位为 0 并置限值事件位；回中由 TrustedPcnt 通过 pcnt_counter_clear 完成
    int32_t next = raw_counts[unit] + n;
    while (next >= 32767 || next <= -32767) { raw_events[unit] |= PCNT_EVT_H_LIM; next = next > 0 ? next - 32767 : next + 32767; }
    raw_counts[unit] = static_cast<int16_t>(next);
}
static void run_cycles(int count, int ticks_per_wheel = 0) {
    for (int i = 0; i < count; ++i) {
        tick_clock(); for (int u = 0; u < 4; ++u) hw_move(u, ticks_per_wheel);
        loop_fishbot_control();
    }
}
static void boot_production() { encoder_timing_policy = production_timing_policy(); }
static void boot_until_ready(int max_cycles = 200) {
    boot_production();
    for (int i = 0; i < max_cycles && control_faults.status().phase == Phase::BOOT_LOCKED; ++i) run_cycles(1);
    CHECK(control_faults.status().phase != Phase::BOOT_LOCKED && !control_faults.latched() && motion_allowed.load());
}
static void boot_reaches_ready_with_production_criteria() {
    boot_production();
    run_cycles(50);
    CHECK(control_faults.status().phase == Phase::BOOT_LOCKED && !motion_allowed.load());   // 判据未满足前保持锁定
    CHECK(published_samples > 0);                                                           // 但有效测量照常对外（静止、零输出）
    run_cycles(49); CHECK(control_faults.status().phase == Phase::BOOT_LOCKED);             // 1 个基线拍 + 99 个有效拍：还差 1 拍
    run_cycles(2);
    CHECK(control_faults.status().phase != Phase::BOOT_LOCKED && !control_faults.locked() && motion_allowed.load());
    CHECK(!control_faults.latched() && !(control_faults.status().reasons & (reason_bit(Reason::COUNTER_UNTRUSTED) | reason_bit(Reason::TIMING_UNAPPROVED))));
    for (const auto &pid : pid_controller) CHECK(pid.target_ == 0);
}
static void ready_after_boot_still_needs_fresh_command() {
    boot_until_ready();
    const size_t before = duty_writes.size(); bool nonzero = false;
    run_cycles(5);                                                                           // 没有命令：只写零
    for (size_t i = before; i < duty_writes.size(); ++i) nonzero = nonzero || duty_writes[i] != 0;
    CHECK(!nonzero);
    geometry_msgs__msg__Twist msg; msg.linear.x = .05; callback_twist_subscription_(&msg);
    const size_t mark = duty_writes.size(); run_cycles(2, 1);
    for (size_t i = mark; i < duty_writes.size(); ++i) nonzero = nonzero || duty_writes[i] != 0;
    CHECK(nonzero);                                                                           // 新的有效命令才驱动
}
static void idle_ready_still_publishes_stationary_odom() {
    boot_until_ready(); const unsigned before = published_samples; run_cycles(20);
    CHECK(published_samples >= before + 20);
}
static void idle_does_not_churn_epoch_but_keeps_writing_zero() {
    boot_until_ready(); run_cycles(3);                                                       // 退出“可能有输出”状态
    const auto epoch = motion_command_epoch.load(); duty_writes.clear();
    run_cycles(20);
    CHECK(motion_command_epoch.load() == epoch);                                             // 空闲不自增 epoch
    CHECK(duty_writes.size() >= 80); for (float v : duty_writes) CHECK(v == 0);              // 但每拍仍重申四轮写零
    for (const auto &pid : pid_controller) CHECK(pid.target_ == 0 && pid.error_sum_ == 0);
    geometry_msgs__msg__Twist msg; msg.linear.x = .05; callback_twist_subscription_(&msg);
    run_cycles(2, 1); const auto moving_epoch = motion_command_epoch.load();                // 有输出
    run_cycles(60, 1);                                                                       // 命令 500 ms 后过期 -> 完整停车一次
    CHECK(motion_command_epoch.load() > moving_epoch);
    const auto after_stop = motion_command_epoch.load(); run_cycles(10); CHECK(motion_command_epoch.load() == after_stop);
}
static void idle_zero_write_failure_latches() {
    boot_until_ready(); run_cycles(3); pwm_fail_wheel = 2; fail_zero = true; run_cycles(1);
    CHECK(control_faults.latched() && (control_faults.status().reasons & reason_bit(Reason::DRIVER_WRITE)));
    CHECK(control_faults.status().wheel_masks[static_cast<size_t>(Reason::DRIVER_WRITE)] & 4);
}
static void dt_glitch_restarts_boot_counting() {
    boot_production(); run_cycles(60);
    tick_clock(1000); loop_fishbot_control();                                                // dt=1 ms < min：瞬态原因，不锁存但清零计数
    CHECK(control_faults.status().reasons & reason_bit(Reason::DT_SHORT)); CHECK(!control_faults.latched());
    run_cycles(60); CHECK(control_faults.status().phase == Phase::BOOT_LOCKED);              // 若计数没清零，这里已经放行
    run_cycles(50); CHECK(control_faults.status().phase != Phase::BOOT_LOCKED && !control_faults.latched());
}
static void dt_too_long_and_reordered_at_boot() {
    boot_production(); run_cycles(10);
    tick_clock(40000); loop_fishbot_control(); CHECK(control_faults.status().reasons & reason_bit(Reason::DT_LONG) && !control_faults.latched());
    run_cycles(3); clock_us -= 20000; loop_fishbot_control();                                // 时间倒退：严重故障
    CHECK(control_faults.status().reasons & reason_bit(Reason::TIME_ORDER) && control_faults.latched());
    run_cycles(400); CHECK(control_faults.status().phase == Phase::FAULT_LATCHED);
}
static void overlimit_increment_at_boot_latches_and_never_ready() {
    boot_production(); run_cycles(10);
    tick_clock(); hw_move(1, 5000); loop_fishbot_control();                                  // 10 ms 内 5000 tick，物理上不可能
    CHECK(control_faults.latched() && (control_faults.status().reasons & reason_bit(Reason::COUNTER_UNTRUSTED)));
    CHECK(control_faults.status().wheel_masks[static_cast<size_t>(Reason::COUNTER_UNTRUSTED)] == 2);
    run_cycles(500); CHECK(control_faults.status().phase == Phase::FAULT_LATCHED && !motion_allowed.load());
}
static void limit_event_at_boot_latches() {
    boot_production(); run_cycles(10); raw_events[0] = PCNT_EVT_H_LIM; run_cycles(1);
    CHECK(control_faults.latched() && (control_faults.status().reasons & reason_bit(Reason::COUNTER_LIMIT)));
    raw_events[0] = 0; run_cycles(500); CHECK(control_faults.status().phase == Phase::FAULT_LATCHED);
}
static void real_fault_after_ready_stays_latched() {
    boot_until_ready();
    geometry_msgs__msg__Twist msg; msg.linear.x = .05; callback_twist_subscription_(&msg);
    read_fail_wheel = 2; run_cycles(1);
    CHECK(control_faults.latched() && (control_faults.status().reasons & reason_bit(Reason::ENCODER_READ)) && !motion_allowed.load());
    read_fail_wheel = -1; const unsigned published = published_samples; duty_writes.clear();
    for (int n = 0; n < 500; ++n) { run_cycles(1); callback_twist_subscription_(&msg); }     // 数据恢复 + 持续命令都不能解锁
    CHECK(control_faults.status().phase == Phase::FAULT_LATCHED && control_faults.locked() && !motion_allowed.load());
    CHECK(published_samples == published);                                                   // 锁存后不再发布 /odom
    for (float v : duty_writes) CHECK(v == 0);
}
static void driver_write_failure_at_boot_never_releases() {
    boot_production(); run_cycles(10); pwm_fail_wheel = 1; fail_zero = true; run_cycles(1);
    CHECK(control_faults.latched() && (control_faults.status().reasons & reason_bit(Reason::DRIVER_WRITE)));
    pwm_fail_wheel = -1; fail_zero = false; run_cycles(500);
    CHECK(control_faults.status().phase == Phase::FAULT_LATCHED && !motion_allowed.load());
}
static void nonfinite_after_ready_stays_latched() {
    boot_until_ready();
    kinematics.set_kinematic_calib(1, std::numeric_limits<float>::infinity(), 1, 1); run_cycles(2, 1);
    CHECK(control_faults.latched() && (control_faults.status().reasons & reason_bit(Reason::NONFINITE_ODOM)));
    kinematics.set_kinematic_calib(1, 1, 1, 1); run_cycles(300);
    CHECK(control_faults.status().phase == Phase::FAULT_LATCHED);
}
static void counter_wraps_through_real_control_loop() {
    for (int direction : {1, -1}) {
        reset(); boot_until_ready();
        for (int n = 0; n < 3000; ++n) {                                                     // 3000*20 = 60000 tick > 16 位范围，3 次回中
            run_cycles(1, 20 * direction);
            CHECK(!control_faults.latched() && !(control_faults.status().reasons & reason_bit(Reason::COUNTER_LIMIT)));
        }
        CHECK(pcnt_clear_calls[0] >= 3);
        const float expected = 20.f * direction * 103130.f / 10000.f;                         // dticks*factor/dt = 206.26 mm/s
        for (size_t i = 0; i < 4; ++i) CHECK(std::abs(kinematics.motor_speed(i) - expected) < 0.01f);
        CHECK(std::abs(std::abs(kinematics.odom().x) - 6.188f) < 0.1f);  // odom 单位 m：60000 tick * 0.10313 mm = 6.19 m（回中不丢 tick）
    }
}
static void timing_status_is_read_only() {
    boot_until_ready(); run_cycles(20);
    const auto generation = control_faults.status().generation; const bool allowed = motion_allowed.load();
    Serial.output.clear(); print_timing_status();
    CHECK(Serial.output.find("$timing=samples:") != std::string::npos);
    CHECK(Serial.output.find("dt_min_us:10000,dt_max_us:10000,dt_avg_us:10000,dt_last_us:10000,span_max_us:0") != std::string::npos);
    CHECK(Serial.output.find("policy_min_us:5000,policy_max_us:25000,policy_skew_us:4000") != std::string::npos);
    CHECK(control_faults.status().generation == generation && motion_allowed.load() == allowed);
}
static void timing_status_never_waits() {
    std::promise<void> held;
    std::thread other([&]() { timing_status_mux.mutex.lock(); held.set_value(); std::this_thread::sleep_for(std::chrono::milliseconds(200)); timing_status_mux.mutex.unlock(); });
    held.get_future().wait(); const auto start = std::chrono::steady_clock::now();
    boot_production(); run_cycles(3); Serial.output.clear(); print_timing_status();
    const bool fast = std::chrono::steady_clock::now() - start < std::chrono::milliseconds(150);
    other.join(); CHECK(fast && Serial.output.find("$timing=unavailable") != std::string::npos);
}

int main() {
    struct Case { const char *name; void (*run)(); };
    const Case cases[] = {
        {"unapproved_timing_remains_locked", unapproved_timing_remains_locked}, {"raw_read_error", raw_read_error},
        {"trusted_first_read_is_baseline", trusted_first_read_is_baseline}, {"limit_event_never_trusted", limit_event_never_trusted},
        {"hardware_limits_configured", hardware_limits_configured}, {"initialization_errors", initialization_errors},
        {"motor_init_write_errors", motor_init_and_write_errors}, {"normal_four_wheel_control", normal_four_wheel_control},
        {"single_missing", single_missing}, {"multiple_read_failures", multiple_read_failures},
        {"inconsistent_snapshot", inconsistent_snapshot}, {"limit_fault", limit_fault},
        {"unapproved_timing", unapproved_timing}, {"dt_zero", dt_zero}, {"dt_short", dt_short}, {"dt_long", dt_long},
        {"time_wrap", time_wrap}, {"time_backwards", time_backwards}, {"stale_sample", stale_sample},
        {"mismatched_wheel_time", mismatched_wheel_time}, {"sample_span", sample_span},
        {"nonfinite_target_latched", nonfinite_target_latched}, {"nonfinite_output_latched", nonfinite_output_latched},
        {"driver_failure_latched", driver_failure_latched}, {"zero_failure_stays_latched", zero_failure_stays_latched},
        {"transient_no_unlock_latch", transient_no_unlock_latch}, {"epoch_pid_reset", epoch_and_pid_reset},
        {"normal_command_cannot_unlock", normal_command_cannot_unlock}, {"reconnect_config_cannot_unlock", reconnect_config_cannot_unlock},
        {"healthy_data_not_authorization", healthy_data_not_authorization}, {"rearm_missing_authority", rearm_missing_authority},
        {"rearm_each_precondition", rearm_each_precondition}, {"mock_authorization_new_command", mock_authorization_requires_new_command},
        {"rearm_new_fault_between_phases", rearm_new_fault_between_phases}, {"rearm_duplicate_stale", rearm_duplicate_and_stale},
        {"rearm_request_id_required", rearm_request_id_required}, {"rearm_policy_unapproved", rearm_unapproved_policy_denied},
        {"rearm_expired_before_begin", rearm_expired_before_begin}, {"rearm_expiry_during_pending", rearm_expiry_during_pending},
        {"rearm_request_id_mismatch", rearm_request_id_mismatch}, {"rearm_timestamp_wrap", rearm_request_id_wrap_safe_age},
        {"rearm_future_timestamp", rearm_future_timestamp_denied}, {"rearm_fresh_retry", rearm_retry_requires_fresh_generation_request},
        {"rearm_timeout_epoch_invalidation", rearm_timeout_invalidates_epoch_in_control_loop},
        {"duplicate_fault_notifications_coalesce", duplicate_fault_notifications_are_coalesced},
        {"rearm_pending_fault", rearm_stop_and_pending_fault}, {"boot_restart_not_authorization", boot_restart_not_authorization},
        {"counts_times_saturation", counts_and_times}, {"status_read_only", status_read_only},
        {"state_lock_never_waits", state_lock_never_waits}, {"concurrent_notifications_20000", concurrent_notifications},
        {"old_new_commands", old_new_command_interleave}, {"encoder_rebase", encoder_rebase_no_fake_integration},
        {"saturation_generation", saturated_generation_cannot_grant}, {"nonfinite_odom", nonfinite_odom_rejected},
        {"repeated_transitions_1000", repeated_transitions}, {"locked_samples_keep_baseline", locked_valid_samples_keep_time_baseline},
        {"stop_cancels_pending_grant", transient_stop_cancels_pending_grant},
        {"commands_concurrent_latch_20000", commands_concurrent_with_latch},
        {"boot_reaches_ready_with_production_criteria", boot_reaches_ready_with_production_criteria},
        {"ready_after_boot_needs_fresh_command", ready_after_boot_still_needs_fresh_command},
        {"idle_ready_publishes_stationary_odom", idle_ready_still_publishes_stationary_odom},
        {"idle_does_not_churn_epoch", idle_does_not_churn_epoch_but_keeps_writing_zero},
        {"idle_zero_write_failure_latches", idle_zero_write_failure_latches},
        {"dt_glitch_restarts_boot_counting", dt_glitch_restarts_boot_counting},
        {"dt_too_long_and_reordered_at_boot", dt_too_long_and_reordered_at_boot},
        {"overlimit_increment_at_boot_latches", overlimit_increment_at_boot_latches_and_never_ready},
        {"limit_event_at_boot_latches", limit_event_at_boot_latches},
        {"real_fault_after_ready_stays_latched", real_fault_after_ready_stays_latched},
        {"driver_write_failure_at_boot_never_releases", driver_write_failure_at_boot_never_releases},
        {"nonfinite_after_ready_stays_latched", nonfinite_after_ready_stays_latched},
        {"counter_wraps_through_real_control_loop", counter_wraps_through_real_control_loop},
        {"timing_status_is_read_only", timing_status_is_read_only},
        {"timing_status_never_waits", timing_status_never_waits}};
    unsigned failed = 0;
    for (const auto &test : cases) {
        try { reset(); test.run(); std::cout << "PASS " << test.name << '\n'; }
        catch (const std::exception &e) { ++failed; std::cout << "FAIL " << test.name << ": " << e.what() << '\n'; }
    }
    return failed ? 1 : 0;
}
