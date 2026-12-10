// Real control/command/PID handoffs, fake peripherals and FreeRTOS locks.
// Host duration checks detect blocking regressions, not ESP32 timing.
#include <chrono>
#include <functional>
#include <thread>
#include <future>
#include <atomic>
static struct Config {
    float p = 1, i = .1f, d = .01f, high = 50;
    float kinematics_pid_kp() { return p; }
    float kinematics_pid_ki() { return i; }
    float kinematics_pid_kd() { return d; }
    float kinematics_pid_out_limit() { return high; }
} config;
#define F01_HANDOFF_TESTS
#define main control_boundary_main
#include "../native_control/test_control.cpp"
#undef main

static void while_other_core_holds(portMUX_TYPE &mux, const std::function<void()> &run) {
    std::promise<void> locked;
    std::thread holder([&]() {
        mux.mutex.lock(); locked.set_value();
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        mux.mutex.unlock();
    });
    locked.get_future().wait();
    const auto start = std::chrono::steady_clock::now();
    bool fast = false;
    try {
        run();
        fast = std::chrono::steady_clock::now() - start < std::chrono::milliseconds(150);
    } catch (...) { holder.join(); throw; }
    holder.join(); CHECK(fast);
}
static void command_lock_fault() {
    fresh_command(); const auto epoch = motion_command_epoch.load();
    while_other_core_holds(motion_command_mux, []() { loop_fishbot_control(); });
    zeros(); CHECK(motion_command_epoch.load() == epoch + 1);
    motor.values.clear(); loop_fishbot_control(); zeros(); // Old valid flag cannot revive.
}
static void stop_does_not_wait() {
    fresh_command();
    while_other_core_holds(motion_command_mux, []() { stop_fishbot_motion(); }); zeros();
}
static void parameter_lock_defers() {
    stage_pid_configuration();
    while_other_core_holds(pid_configuration_mux, []() { fresh_command(); loop_fishbot_control(); });
    CHECK(pending_pid_configuration.pending && pid_controller[0].kp == 0);
    apply_pending_pid_configuration();
    CHECK(!pending_pid_configuration.pending);
    for (const auto &pid : pid_controller) CHECK(pid.kp == 1 && pid.limit == 50);
}
static void empty_latest_duplicate_and_stopped_consumer() {
    apply_pending_pid_configuration(); CHECK(pid_controller[0].kp == 0);
    for (unsigned n = 1; n <= 5000; ++n) { config.p = n; stage_pid_configuration(); }
    CHECK(pending_pid_configuration.pending); apply_pending_pid_configuration();
    for (const auto &pid : pid_controller) CHECK(pid.kp == 5000);
    stage_pid_configuration(); stage_pid_configuration(); apply_pending_pid_configuration();
    for (const auto &pid : pid_controller) CHECK(pid.kp == 5000);
}
static void corrupt_parameter_rejected() {
    config.p = std::numeric_limits<float>::quiet_NaN(); stage_pid_configuration(); apply_pending_pid_configuration();
    CHECK(pid_controller[0].kp == 0);
    config.p = 1; config.high = 101; stage_pid_configuration(); apply_pending_pid_configuration(); CHECK(pid_controller[0].kp == 0);
}
static void callbacks_before_invalidation_cannot_revive() {
    const auto old_epoch = motion_command_epoch.load(); invalidate_motion_command();
    fresh_command(); motion_command.epoch = old_epoch;
    loop_fishbot_control(); zeros();
    geometry_msgs__msg__Twist msg; msg.linear.x = .1; callback_twist_subscription_(&msg);
    now_ms += 10; // A new control sample, rather than duplicate acquisition time.
    motor.values.clear(); loop_fishbot_control(); CHECK(motor.values[0] != 0);
}
static void command_timeout_wrap_and_repeated_commands() {
    now_ms = UINT32_MAX - 200; fresh_command(); now_ms = 300; loop_fishbot_control(); zeros();
    motor.values.clear(); geometry_msgs__msg__Twist msg; msg.linear.x = .1;
    for (unsigned i = 0; i < 5000; ++i) callback_twist_subscription_(&msg);
    CHECK(motion_command.received_ms == 300); now_ms += 10; loop_fishbot_control(); CHECK(motor.values[0] != 0);
}
static void slow_communication(const char *label) {
    std::atomic<bool> busy{false}, done{false};
    std::thread comm([&]() {
        busy = true;
        std::this_thread::sleep_for(std::chrono::milliseconds(200)); // Serial/UDP/NVS wait or task stall.
        done = true;
    });
    while (!busy.load()) std::this_thread::yield();
    fresh_command();
    for (unsigned n = 0; n < 1000; ++n) { motor.values.clear(); loop_fishbot_control(); }
    const bool independent = !done.load();
    now_ms += 501; motor.values.clear(); loop_fishbot_control();
    comm.join(); CHECK(independent); zeros();
    std::cout << "SIMULATION " << label << ": stalled transport does not hold control; stale command zero\n";
}
static void uart_delay() { slow_communication("UART receive delay"); }
static void udp_delay() { slow_communication("UDP delay/failure/network unavailable"); }
static void storage_delay() { slow_communication("NVS incomplete/transport exit"); }
static void concurrent_parameters() {
    std::atomic<bool> done{false};
    std::thread writer([&]() {
        for (unsigned n = 1; n <= 20000; ++n) {
            config.p = n; config.i = n + .25f; config.d = n + .5f; stage_pid_configuration();
        }
        done = true;
    });
    bool coherent = true;
    do {
        apply_pending_pid_configuration();
        const auto &first = pid_controller[0];
        for (const auto &pid : pid_controller) coherent = coherent && pid.kp == first.kp && pid.ki == first.ki && pid.kd == first.kd;
    } while (!done.load());
    writer.join(); apply_pending_pid_configuration();
    CHECK(coherent && pid_controller[0].kp == 20000 && pid_controller[0].ki == 20000.25f);
}
int main() {
    struct Case { const char *name; void (*run)(); };
    const Case cases[] = {{"command_lock_fault", command_lock_fault}, {"stop_does_not_wait", stop_does_not_wait},
        {"parameter_lock_defers", parameter_lock_defers}, {"empty_latest_duplicate_stopped_consumer", empty_latest_duplicate_and_stopped_consumer},
        {"corrupt_parameter_rejected", corrupt_parameter_rejected}, {"invalidation_epoch", callbacks_before_invalidation_cannot_revive},
        {"timeout_wrap_repeated", command_timeout_wrap_and_repeated_commands}, {"uart_delay", uart_delay}, {"udp_delay_failure", udp_delay},
        {"storage_delay_transport_exit", storage_delay}, {"concurrent_parameters_20000", concurrent_parameters}};
    unsigned failed = 0;
    for (const auto &test : cases) {
        reset(); config = Config(); pending_pid_configuration = {};
        try { test.run(); std::cout << "PASS " << test.name << '\n'; }
        catch (const std::exception &e) { ++failed; std::cout << "FAIL " << test.name << ": " << e.what() << '\n'; }
    }
    return failed ? 1 : 0;
}
