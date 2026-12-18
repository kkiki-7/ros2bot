#include <atomic>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include "control_faults.h"
using fishbot_safety::Reason;
static void record_control_fault(Reason, uint8_t) {}
static void publish_fault_snapshot() {}
static void notify_control_deadline() {}
static void notify_control_startup_failure() {}
static void process_control_safety_events() {}
#define CHECK(c) do { if (!(c)) throw std::runtime_error(#c); } while (0)
using TickType_t = uint32_t;
static TickType_t fake_tick = 0;
static TickType_t xTaskGetTickCount() { return fake_tick; }
#define pdMS_TO_TICKS(ms) (ms)
static void vTaskDelayUntil(TickType_t *last, TickType_t period) { *last += period; fake_tick = *last; }
static const int pdPASS = 1;
static bool hardware_ok = true, udp_ok = true, serial_ok = true;
static int creation_result = pdPASS;
static unsigned task_creations = 0, task_deletions = 0, control_calls = 0, transport_calls = 0;
static bool command_valid = true;
static struct SerialSubstitute { std::string output; void println(const char *s) { output += s; output += '\n'; } } Serial;
class String {
    std::string value;
public:
    explicit String(const char *s) : value(s) {}
    bool operator==(const char *other) const { return value == other; }
};
static struct ConfigSubstitute {
    const char *mode = "udp_client";
    String microros_transport_mode() { return String(mode); }
} config;
static void WiFiEventCB(int, int) {}
static struct WiFiSubstitute { void onEvent(void (*)(int, int)) {} } WiFi;
static struct DisplaySubstitute { void updateTransMode(const char *) {} } display;
#define fishlog_set_target(target) (void)(target)
#define fishlog_set_target_null() (void)0
#define CONFIG_TRANSPORT_MODE_WIFI_UDP_CLIENT "udp_client"
#define CONFIG_TRANSPORT_MODE_SERIAL "serial"
static bool microros_setup_transport_udp_client_() { return udp_ok; }
static bool microros_setup_transport_serial_(SerialSubstitute &) { return serial_ok; }
#ifndef FISHBOT_NATIVE_TEST
#define FISHBOT_NATIVE_TEST 1
#endif
#define FISHBOT_NATIVE_SETUP_TRANSPORT_ONLY 1
#include "../../src/transport_uros.cpp"
#undef FISHBOT_NATIVE_SETUP_TRANSPORT_ONLY
static struct PidSubstitute {
    unsigned resets = 0;
    float target = 1;
    void reset() { ++resets; target = 0; }
    void update_target(float value) { target = value; }
} pid_controller[4];
static struct MotorSubstitute {
    unsigned writes = 0;
    int last[4] = {1, 1, 1, 1};
    bool updateMotorSpeed(size_t index, int value) { ++writes; last[index] = value; return true; }
} motor;
static void invalidate_motion_command() { command_valid = false; }
#define FISHBOT_NATIVE_STOP_ONLY 1
#include "../../src/control_loop.cpp"
#undef FISHBOT_NATIVE_STOP_ONLY
struct EndFakeTransportLoop {};
static bool setup_fishbot() { return hardware_ok; }
static void loop_fishbot_control() { ++control_calls; }
static void loop_fishbot_transport() { ++transport_calls; throw EndFakeTransportLoop(); }
static void vTaskDelete(void *) { ++task_deletions; }
static int xTaskCreatePinnedToCore(void (*)(void *), const char *, unsigned, void *, unsigned, void *, int) {
    ++task_creations; return creation_result; // Never start a real task.
}
#include "main.inc"
static void reset() {
    hardware_ok = udp_ok = serial_ok = true; creation_result = pdPASS;
    task_creations = task_deletions = control_calls = transport_calls = 0;
    command_valid = true; motor = MotorSubstitute();
    for (auto &pid : pid_controller) pid = PidSubstitute();
    config.mode = "udp_client"; Serial.output.clear();
    startup_fault.store(false); control_ready = false;
}
static void zero_outputs() {
    for (size_t i = 0; i < 4; ++i) CHECK(motor.last[i] == 0 && pid_controller[i].target == 0);
    CHECK(!command_valid);
}
static void transport_return_failure() {
    udp_ok = false; CHECK(!setup_fishbot_transport());
    config.mode = "serial"; serial_ok = false; CHECK(!setup_fishbot_transport());
    config.mode = "unsupported"; CHECK(!setup_fishbot_transport());
}
static void transport_return_success() {
    CHECK(setup_fishbot_transport()); config.mode = "serial"; CHECK(setup_fishbot_transport());
}
static void hardware_failure() {
    hardware_ok = false; setup(); loop();
    CHECK(!control_ready && task_creations == 0 && control_calls == 0 && motor.writes == 0);
}
static void task_creation_failure() {
    creation_result = 0; setup(); CHECK(startup_fault.load() && motor.writes == 4); zero_outputs();
    loop(); CHECK(control_calls == 0 && motor.writes == 8); zero_outputs();
}
static void transport_failure_latched() {
    setup(); udp_ok = false;
    std::thread task([]() { fishbot_loop_transport_task(nullptr); }); task.join();
    CHECK(task_deletions == 1 && transport_calls == 0 && startup_fault.load());
    loop(); zero_outputs(); CHECK(control_calls == 0);
    udp_ok = true; command_valid = true;
    loop(); zero_outputs(); CHECK(startup_fault.load() && control_calls == 0);
}
static void normal_path() {
    setup(); CHECK(control_ready && !startup_fault.load() && task_creations == 1);
    loop(); CHECK(control_calls == 1 && motor.writes == 0);
    try { fishbot_loop_transport_task(nullptr); }
    catch (const EndFakeTransportLoop &) {}
    CHECK(transport_calls == 1 && task_deletions == 0 && !startup_fault.load());
}
static void overrun_rejects_old_command() {
    setup(); loop(); fake_tick += 50;
    const auto misses = control_deadline_misses.load();
    loop(); CHECK(control_deadline_misses.load() == misses + 1); zero_outputs();
    const auto tick = fake_tick; loop(); CHECK(fake_tick == tick + 10);
}
static void stop_clears_all() {
    stop_fishbot_motion(); zero_outputs();
    for (const auto &pid : pid_controller) CHECK(pid.resets == 1);
}
int main(int argc, char **argv) {
    const std::string selected = argc > 1 ? argv[1] : "all";
    struct Case { const char *name; void (*run)(); };
    const Case cases[] = {{"transport_return_failure", transport_return_failure}, {"transport_return_success", transport_return_success},
        {"hardware_failure", hardware_failure}, {"task_creation_failure", task_creation_failure},
        {"transport_failure_latched", transport_failure_latched}, {"normal_path", normal_path}, {"stop_clears_all", stop_clears_all}, {"overrun_rejects_old_command", overrun_rejects_old_command}};
    unsigned ran = 0, failed = 0;
    for (const auto &test : cases) {
        if (selected != "all" && selected != test.name) continue;
        ++ran; reset();
        try { test.run(); std::cout << "PASS " << test.name << '\n'; }
        catch (const std::exception &e) { ++failed; std::cout << "FAIL " << test.name << ": " << e.what() << '\n'; }
    }
    return ran > 0 && failed == 0 ? 0 : 1;
}
