#include <cmath>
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
#include "command.inc"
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
static struct Motor {
    std::vector<int> values;
    void updateMotorSpeed(size_t, int16_t value) { values.push_back(value); }
} motor;
static struct Encoder { int32_t getTicks() { return 0; } } encoders[4];
static struct Kinematics {
    float measured[4] = {};
    bool inverse_overflow = false;
    void update_motor_ticks(uint64_t, int32_t, int32_t, int32_t, int32_t) {}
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
#include "handoff.inc"
#endif
#include "control.inc"
static void reset() {
    (void)&analogReadMilliVolts; (void)&rmw_uros_epoch_millis; // Kept for optional pre-isolation fixtures.
    now_ms = 100; motion_command = {}; motion_command_epoch.store(0); motor.values.clear(); kinematics = Kinematics();
    for (auto &pid : pid_controller) pid = Pid();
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
    fresh_command(); loop_fishbot_control(); CHECK(motor.values.size() == 4);
    for (int value : motor.values) CHECK(value == 10);
}
int main(int argc, char **argv) {
    const std::string selected = argc > 1 ? argv[1] : "all";
    struct Case { const char *name; void (*run)(); };
    const Case cases[] = {{"null_twist", null_twist}, {"finite_inverse", finite_inverse}, {"inverse_overflow", inverse_overflow},
        {"double_to_float_overflow", double_to_float_overflow}, {"timeout_zero", timeout_zero}, {"nan_target", nan_target},
        {"nonfinite_measurement", nonfinite_measurement}, {"nonfinite_pid", nonfinite_pid}, {"percent_clamp", percent_clamp}, {"normal_outputs", normal_outputs}};
    unsigned ran = 0, failed = 0;
    for (const auto &test : cases) {
        if (selected != "all" && selected != test.name) continue;
        ++ran; reset();
        try { test.run(); std::cout << "PASS " << test.name << '\n'; }
        catch (const std::exception &e) { ++failed; std::cout << "FAIL " << test.name << ": " << e.what() << '\n'; }
    }
    return ran > 0 && failed == 0 ? 0 : 1;
}
