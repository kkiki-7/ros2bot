#include <cmath>
#include "control_faults.h"
#include <atomic>
#include <cstdint>
#include <iostream>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>
#define CHECK(c) do { if (!(c)) throw std::runtime_error(#c); } while (0)
struct portMUX_TYPE { std::mutex mutex; };
#define portMUX_INITIALIZER_UNLOCKED {}
#define portENTER_CRITICAL(mux) (mux)->mutex.lock()
#define portMUX_TRY_LOCK 0
#define portTRY_ENTER_CRITICAL(mux, timeout) (mux)->mutex.try_lock()
#define portEXIT_CRITICAL(mux) (mux)->mutex.unlock()
static uint32_t now_ms = 100;
static uint32_t millis() { return now_ms; }
static uint32_t micros() { return now_ms * 1000; }
static int64_t rmw_uros_epoch_millis() { return now_ms; }
static struct SerialStub { void println(const char *) {} void printf(const char *, ...) {} } Serial;
#ifndef FISHBOT_NATIVE_TEST
#define FISHBOT_NATIVE_TEST 1
#endif
void invalidate_motion_command();
#include "../../src/fault_manager.cpp"
#ifndef F01_HANDOFF_TESTS
static void apply_pending_pid_configuration() {}
#endif
static void update_sensor_snapshot(bool) {}
static float battery_voltage = 0;
static int analogReadMilliVolts(int) { return 1000; }
static struct Pid {
    float target_ = 0, output = 10;
    void reset() { target_ = 0; }
    void update_target(float target) { target_ = target; }
    float kp = 0, ki = 0, kd = 0, limit = 100;
    void update_pid(float p, float i, float d) { kp = p; ki = i; kd = d; }
    void out_limit(float, float high) { limit = high; }
    float update(float) { return output; }
} pid_controller[4];
#include "turn_feedforward.h"
static float live_pid_out_limit = 100.0f; // fishbot.cpp 新增：前馈后钳位用的生效 out_limit

static struct Motor {
    std::vector<int> values;
    bool updateMotorSpeed(size_t, int16_t value) { values.push_back(value); return true; }
} motor;
static struct Encoder {
    fishbot_safety::EncoderReading read() {
        fishbot_safety::EncoderReading s; s.present = s.coherent = s.trusted = true; s.captured_us = micros(); return s;
    }
} encoders[4];
struct odom_t { float x=0,y=0,yaw=0,linear_x_speed=0,linear_y_speed=0,angular_speed=0;
    struct { float x=0,y=0,z=0,w=1; } quaternion; };
static struct Kinematics {
    float measured[4] = {};
    bool inverse_overflow = false;
    void update_motor_ticks(uint64_t, int32_t, int32_t, int32_t, int32_t) {}
    odom_t odom() { return {}; }
    void rebase_motor_ticks(uint32_t, const int32_t *) {}
    float motor_speed(size_t i) { return measured[i]; }
    void kinematic_inverse(float x, float, float, float &a, float &b, float &c, float &d) {
        a = b = c = d = inverse_overflow ? std::numeric_limits<float>::infinity() : x;
    }
} kinematics;
static struct Display {
    void updateBatteryInfo(float &) {}
    void updateCurrentTime(int64_t) {}
    void updateDisplay() {}
} display;
static struct Button { void tick() {} } button;
static struct Imu { void update() {} } imu;
struct geometry_msgs__msg__Twist { struct { double x = 0, y = 0, z = 0; } linear, angular; };
#ifdef F01_HANDOFF_TESTS
#include "../../src/pid_handoff.cpp"
#endif
#include "../../src/control_loop.cpp"
#define FISHBOT_NATIVE_TWIST_ONLY 1
#include "../../src/transport_uros.cpp"
#undef FISHBOT_NATIVE_TWIST_ONLY
static void reset() {
    (void)&analogReadMilliVolts; (void)&rmw_uros_epoch_millis; // Kept for optional pre-isolation fixtures.
    now_ms = 100; motion_command = {}; motion_command_epoch.store(0); motor.values.clear(); kinematics = Kinematics();
    for (auto &pid : pid_controller) pid = Pid();
    (void)&print_control_fault_status;
    control_faults = fishbot_safety::FaultManager(); pending_control_faults = 0; fault_status_snapshot = {};
    fishbot_safety::RearmEvidence e; e.authority = fishbot_safety::Authority::VERIFIED_LOCAL;
    e.generation = control_faults.status().generation; e.request_id = 1; e.issued_ms = now_ms;
    e.cause_cleared = e.encoders_valid = e.encoders_coherent = e.encoders_trusted =
        e.timing_approved = e.driver_initialized = e.zero_writes_succeeded =
        e.no_old_command = e.command_epoch_invalidated = e.pid_reset = e.no_pending_faults =
        e.control_snapshot_complete = e.no_active_motion_task = e.control_baseline_rebuilt = true;
    fishbot_safety::RearmPolicy rearm_policy; rearm_policy.approved = true; rearm_policy.max_request_age_ms = 10;
    CHECK(control_faults.begin_rearm(e, now_ms, rearm_policy));
    CHECK(control_faults.commit_rearm(e, now_ms, rearm_policy)); publish_fault_snapshot();
    encoder_timing_policy.approved = true; encoder_timing_policy.min_dt_us = 1; encoder_timing_policy.max_dt_us = 1000000; encoder_timing_policy.max_skew_us = 0;
    have_encoder_baseline = true; last_encoder_sample_us = micros() - 10000;
}
static void fresh_command() {
    motion_command.valid = true; motion_command.received_ms = now_ms; motion_command.epoch = motion_command_epoch.load();
    for (auto &wheel : motion_command.wheel) wheel = 50;
}
static void zeros() {
    CHECK(motor.values.size() == 4);
    for (int value : motor.values) CHECK(value == 0);
}
static void null_twist() { fresh_command(); callback_twist_subscription_(nullptr); CHECK(motion_command.epoch != motion_command_epoch.load() || !motion_command.valid); }
static void finite_inverse() {
    geometry_msgs__msg__Twist msg; msg.linear.x = .15; callback_twist_subscription_(&msg);
    CHECK(motion_command.valid && motion_command.wheel[0] == 150);
}
static void inverse_overflow() {
    fresh_command(); geometry_msgs__msg__Twist msg; msg.linear.x = .1; kinematics.inverse_overflow = true;
    callback_twist_subscription_(&msg); CHECK(motion_command.epoch != motion_command_epoch.load() || !motion_command.valid);
}
static void double_to_float_overflow() {
    geometry_msgs__msg__Twist msg; msg.linear.x = std::numeric_limits<double>::max();
    callback_twist_subscription_(&msg); CHECK(motion_command.epoch != motion_command_epoch.load() || !motion_command.valid);
}
static void timeout_zero() {
    fresh_command(); motion_command.received_ms = now_ms - 501; loop_fishbot_control(); zeros();
}
static void nan_target() {
    fresh_command(); motion_command.wheel[3] = std::numeric_limits<float>::quiet_NaN(); loop_fishbot_control(); zeros(); CHECK(motion_command.epoch != motion_command_epoch.load() || !motion_command.valid);
}
static void nonfinite_measurement() {
    fresh_command(); kinematics.measured[3] = std::numeric_limits<float>::infinity(); loop_fishbot_control(); zeros(); CHECK(motion_command.epoch != motion_command_epoch.load() || !motion_command.valid);
}
static void nonfinite_pid() {
    fresh_command(); pid_controller[3].output = std::numeric_limits<float>::quiet_NaN(); loop_fishbot_control(); zeros(); CHECK(motion_command.epoch != motion_command_epoch.load() || !motion_command.valid);
}
static void percent_clamp() {
    fresh_command(); pid_controller[0].output = 12345; pid_controller[1].output = -12345;
    loop_fishbot_control(); CHECK(motor.values.size() == 4 && motor.values[0] == 100 && motor.values[1] == -100);
}
static void normal_outputs() {
    // 目标 50 mm/s、PID 输出 10：加静摩擦前馈后应为 10 + min(25 + 0.10*50, 60) = 40（2026-12-14 前馈）
    const float expected = fishbot_ff::pid_with_feedforward(10.0f, 50.0f, 100.0f);
    CHECK(std::fabs(expected - 40.0f) < 1e-3f);
    fresh_command(); loop_fishbot_control(); CHECK(motor.values.size() == 4);
    for (int value : motor.values) CHECK(std::abs(value - 40) <= 1);
}
static void zero_target_nonfinite_wheel() {
    fresh_command(); for (auto &target : motion_command.wheel) target = 0;
    kinematics.measured[2] = std::numeric_limits<float>::infinity();
    loop_fishbot_control(); zeros(); CHECK(control_faults.locked());
}
int main(int argc, char **argv) {
    const std::string selected = argc > 1 ? argv[1] : "all";
    struct Case { const char *name; void (*run)(); };
    const Case cases[] = {{"null_twist", null_twist}, {"finite_inverse", finite_inverse}, {"inverse_overflow", inverse_overflow},
        {"double_to_float_overflow", double_to_float_overflow}, {"timeout_zero", timeout_zero}, {"nan_target", nan_target},
        {"nonfinite_measurement", nonfinite_measurement}, {"nonfinite_pid", nonfinite_pid}, {"percent_clamp", percent_clamp}, {"normal_outputs", normal_outputs},
        {"zero_target_nonfinite_wheel", zero_target_nonfinite_wheel}};
    unsigned ran = 0, failed = 0;
    for (const auto &test : cases) {
        if (selected != "all" && selected != test.name) continue;
        ++ran; reset();
        try { test.run(); std::cout << "PASS " << test.name << '\n'; }
        catch (const std::exception &e) { ++failed; std::cout << "FAIL " << test.name << ": " << e.what() << '\n'; }
    }
    return ran > 0 && failed == 0 ? 0 : 1;
}
