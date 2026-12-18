// Tests compile the actual production function bodies extracted by the runner.
// NVS/RTOS/PID/String are substitutes: this does not prove board behavior.
#include <cctype>
#include <cerrno>
#include <cmath>
#include <atomic>
#include <cstdarg>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <map>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#define CHECK(condition) do { if (!(condition)) throw std::runtime_error(#condition); } while (0)
static bool allocation_fails = false;
class String {
    std::string value_;
public:
    explicit String(const char *value) : value_(allocation_fails ? "" : value) {}
    const char *c_str() const { return value_.c_str(); }
    size_t length() const { return value_.size(); }
    bool startsWith(const char *prefix) const { return value_.compare(0, std::strlen(prefix), prefix) == 0; }
    bool equalsIgnoreCase(const char *other) const {
        if (value_.size() != std::strlen(other)) return false;
        for (size_t i = 0; i < value_.size(); ++i)
            if (std::tolower(static_cast<unsigned char>(value_[i])) != std::tolower(static_cast<unsigned char>(other[i]))) return false;
        return true;
    }
};
static std::string logs;
static void test_log(const char *format, ...) {
    char buffer[1024];
    va_list args; va_start(args, format);
    std::vsnprintf(buffer, sizeof(buffer), format, args); va_end(args);
    logs += buffer;
}
#define fishlog_debug(tag, format, ...) test_log(format, ##__VA_ARGS__)
struct Preferences {
    bool succeeds = true;
    unsigned calls = 0;
    std::string key, value;
    std::map<std::string, std::string> values;
    size_t putString(const char *k, const char *v) {
        ++calls;
        if (!succeeds) return 0;
        key = k; value = v;
        values[key] = value;
        return std::strlen(v); // Checked against the installed ESP32 Preferences implementation.
    }
    float number(const char *name, float fallback) {
        auto entry = values.find(name);
        return entry == values.end() ? fallback : std::strtof(entry->second.c_str(), nullptr);
    }
};
class FishBotConfig {
public:
    Preferences preferences;
    bool config(String key, String value);
    bool valid_config_value(String key, String value);
    float kinematics_pid_kp() { return preferences.number("pid_kp", .8f); }
    float kinematics_pid_ki() { return preferences.number("pid_ki", .05f); }
    float kinematics_pid_kd() { return preferences.number("pid_kd", 0); }
    float kinematics_pid_out_limit() { return preferences.number("pid_outlimit", 100); }
    String config_str() { return String("native substitute"); } // Pre-patch red run only.
} config;
#include "validation.inc"
#include "config.inc"
struct PidController {
    unsigned updates = 0, limits = 0;
    float kp = 0, ki = 0, kd = 0, low = 0, high = 0;
    void update_pid(float p, float i, float d) { ++updates; kp = p; ki = i; kd = d; }
    void out_limit(float l, float h) { ++limits; low = l; high = h; }
} pid_controller[4];
static float live_pid_out_limit = 100.0f; // fishbot.cpp 新增：前馈后钳位用的生效 out_limit

struct portMUX_TYPE { std::mutex mutex; };
#define portMUX_INITIALIZER_UNLOCKED {}
#define portENTER_CRITICAL(mux) (mux)->mutex.lock()
#define portMUX_TRY_LOCK 0
#define portTRY_ENTER_CRITICAL(mux, timeout) (mux)->mutex.try_lock()
#define portEXIT_CRITICAL(mux) (mux)->mutex.unlock()
#ifndef FISHBOT_NATIVE_TEST
#define FISHBOT_NATIVE_TEST 1
#endif
#define FISHBOT_PID_HANDOFF 1
#include "../../src/pid_handoff.cpp"
static void drain_pid() {
#ifdef FISHBOT_PID_HANDOFF
    apply_pending_pid_configuration();
#endif
}
static unsigned restart_tasks = 0;
static int restart_task_result = 1;
static const int pdPASS = 1;
static void delay(int) { throw std::runtime_error("Must not run restart task"); }
static void esp_restart() { throw std::runtime_error("Must not restart"); }
static int xTaskCreate(void (*)(void *), const char *, unsigned, void *, unsigned, void *) {
    ++restart_tasks; return restart_task_result; // Do not execute the task.
}
static struct SerialSubstitute {
    std::string output;
    void print(const char *s) { output += s; }
    void print(const String &s) { output += s.c_str(); }
} Serial;
static void log_imu_status() {}
static void print_control_fault_status() {} // Only read-only dispatcher seam; lock/format tested in native_faults.
static void print_timing_status() {}
#define FISHBOT_NATIVE_DEAL_ONLY 1
#include "../../src/fishbot.cpp"
#undef FISHBOT_NATIVE_DEAL_ONLY
struct rosidl_runtime_c__String { char *data; size_t size; size_t capacity; };
struct fishbot_interfaces__srv__FishBotConfig_Request { rosidl_runtime_c__String key, value; };
struct fishbot_interfaces__srv__FishBotConfig_Response { rosidl_runtime_c__String key, value; };
static fishbot_interfaces__srv__FishBotConfig_Request config_req;
static fishbot_interfaces__srv__FishBotConfig_Response config_res;
#define FISHBOT_CONFIG_BUFFERS 1
#define FISHBOT_NATIVE_CONFIG_ONLY 1
#include "../../src/transport_uros.cpp"
#undef FISHBOT_NATIVE_CONFIG_ONLY

struct Text {
    std::vector<char> buffer;
    rosidl_runtime_c__String message;
    Text(const std::string &text, size_t capacity = 101) : buffer(capacity + 1, '#') {
        CHECK(capacity > text.size());
        std::memcpy(buffer.data(), text.c_str(), text.size() + 1);
        message = {buffer.data(), text.size(), capacity};
    }
    void canary() { CHECK(buffer[message.capacity] == '#'); }
};
struct Fixture {
    Text key, value, result_key, result_value;
    fishbot_interfaces__srv__FishBotConfig_Request req;
    fishbot_interfaces__srv__FishBotConfig_Response res;
    Fixture(std::string k = "pid_kp", std::string v = "0.80", size_t kcap = 101, size_t vcap = 101)
      : key(k), value(v), result_key("", kcap), result_value("", vcap),
        req{key.message, value.message}, res{result_key.message, result_value.message} {}
    void invoke() {
        callback_config_service_(&req, &res);
        result_key.canary(); result_value.canary();
    }
    void success() {
        CHECK(res.key.size == req.key.size && res.value.size == req.value.size);
        CHECK(std::strcmp(res.key.data, req.key.data) == 0);
        CHECK(std::strcmp(res.value.data, req.value.data) == 0);
    }
    void failure() {
        CHECK(res.key.size == 0 && res.key.data[0] == '\0');
        CHECK(res.value.size < res.value.capacity);
        CHECK(res.value.data[res.value.size] == '\0');
        CHECK(std::strlen(res.value.data) == res.value.size);
    }
};
static void reset() {
    allocation_fails = false; config = FishBotConfig();
    for (auto &pid : pid_controller) pid = PidController();
    restart_tasks = 0; restart_task_result = pdPASS; logs.clear();
    Serial.output.clear();
#ifdef FISHBOT_PID_HANDOFF
    pending_pid_configuration = {};
#endif
}
static void no_side_effects() {
    CHECK(config.preferences.calls == 0 && restart_tasks == 0);
    for (const auto &pid : pid_controller) CHECK(pid.updates == 0 && pid.limits == 0);
#ifdef FISHBOT_PID_HANDOFF
    CHECK(!pending_pid_configuration.pending);
#endif
}

static void echo() {
    Fixture f; f.invoke(); f.success();
    CHECK(config.preferences.key == "pid_kp" && config.preferences.value == "0.80");
}
static void malformed_strings() {
    for (int variant = 0; variant < 6; ++variant) {
        reset(); Fixture f;
        switch (variant) {
        case 0: f.req.key.data = nullptr; break;
        case 1: f.req.key.size = f.req.key.capacity; break;
        case 2: f.key.buffer[f.req.key.size] = 'x'; break;
        case 3: f.value.buffer[1] = '\0'; break;
        case 4: f.req.value.data = nullptr; break;
        case 5: f.req.value.capacity = 0; break;
        }
        f.invoke(); f.failure(); no_side_effects();
    }
    reset(); Fixture f; callback_config_service_(nullptr, &f.res); f.failure(); no_side_effects();
}
static void response_capacity() {
    for (int variant = 0; variant < 4; ++variant) {
        reset(); Fixture f("pid_kp", "0.80", variant == 0 ? 6 : 101, variant == 1 ? 4 : 101);
        if (variant == 2) f.res.key.data = nullptr;
        if (variant == 3) f.res.value.capacity = 0;
        f.invoke();
        CHECK(f.res.key.size == 0); no_side_effects();
        if (variant < 2) f.failure();
    }
}
static void storage_failure_pid() {
    config.preferences.succeeds = false; Fixture f; f.invoke(); f.failure();
    CHECK(config.preferences.calls == 1 && std::string(f.res.value.data) == "error:storage_failed");
    for (const auto &pid : pid_controller) CHECK(pid.updates == 0 && pid.limits == 0);
}
static void storage_failure_restart() {
    config.preferences.succeeds = false; Fixture f("system", "restart"); f.invoke(); f.failure();
    CHECK(config.preferences.calls == 1 && restart_tasks == 0);
}
static void repeated_requests() {
    Fixture f("wheel_dist", "170.000"); f.invoke(); f.success();
    Text shorter("1"); f.req.value = shorter.message; f.invoke(); f.success();
    CHECK(f.res.value.size == 1 && f.res.value.data[1] == '\0');
    config.preferences.succeeds = false; f.invoke(); f.failure();
    CHECK(std::string(f.res.value.data) == "error:storage_failed");
}
static void empty_values() {
    { Fixture f("", "x"); f.invoke(); f.failure(); no_side_effects(); }
    reset(); Fixture f("ros2_namespace", ""); f.invoke(); f.failure(); no_side_effects();
}
static void key_limit() {
    { Fixture f(std::string(15, 'k'), "x"); f.invoke(); f.success(); }
    reset(); Fixture f(std::string(16, 'k'), "x"); f.invoke(); f.failure(); no_side_effects();
}
static void exact_capacity() {
    Fixture f(std::string(15, 'k'), std::string(100, 'v'), 16, 101); f.invoke(); f.success();
    CHECK(f.res.key.size == 15 && f.res.value.size == 100);
}
static void null_response() { Fixture f; callback_config_service_(&f.req, nullptr); no_side_effects(); }
static void allocation_failure() {
    Fixture f; allocation_fails = true; f.invoke(); allocation_fails = false;
    f.failure(); no_side_effects();
}
static void restart_schedule_failure() {
    restart_task_result = 0; Fixture f("system", "restart"); f.invoke(); f.failure();
    CHECK(config.preferences.calls == 1 && restart_tasks == 1);
    CHECK(std::string(f.res.value.data) == "error:restart_schedule_failed");
}
static void pid_success() {
    Fixture f; f.invoke(); f.success();
    drain_pid();
    CHECK(pid_controller[0].updates == 1 && pid_controller[1].updates == 1);
}
static void restart_success() {
    Fixture f("system", "restart"); f.invoke(); f.success(); CHECK(restart_tasks == 1);
}
static void no_secret_log() {
    Fixture f("wifi_pswd", "F19_TEST_SECRET"); f.invoke(); f.success();
    CHECK(logs.find("F19_TEST_SECRET") == std::string::npos);
}
static void deferred_four_wheels() {
    Fixture f("pid_kp", "1.25"); f.invoke(); f.success();
    for (const auto &pid : pid_controller) CHECK(pid.updates == 0 && pid.limits == 0);
    drain_pid();
    for (const auto &pid : pid_controller) {
        CHECK(pid.updates == 1 && pid.limits == 1);
        CHECK(pid.kp == 1.25f && pid.ki == .05f && pid.kd == 0 && pid.low == -100 && pid.high == 100);
    }
    drain_pid();
    for (const auto &pid : pid_controller) CHECK(pid.updates == 1);
}
static void pid_rejects_nonnumeric() {
    for (const char *key : {"pid_kp", "pid_ki", "pid_kd"})
        for (const char *value : {"garbage", "1.2junk", " ", "--1"}) {
            reset(); Fixture f(key, value); f.invoke(); f.failure(); no_side_effects();
            CHECK(std::string(f.res.value.data) == "error:invalid_value");
        }
}
static void pid_rejects_nonfinite() {
    for (const char *value : {"nan", "inf", "-inf", "1e100", "1e-100"}) {
        reset(); Fixture f("pid_kp", value); f.invoke(); f.failure(); no_side_effects();
    }
}
static void pid_output_integer_percent() {
    for (const char *value : {"-1", "101", "100.5", "1e2", "100x", "99999999999999999999"}) {
        reset(); Fixture f("pid_outlimit", value); f.invoke(); f.failure(); no_side_effects();
    }
    for (const char *value : {"0", "100", " 42 "}) {
        reset(); Fixture f("pid_outlimit", value); f.invoke(); f.success();
    }
}
static void pid_accepts_numeric_syntax() {
    for (const char *value : {"0", "0.125", " 0.80 ", "1e-3", "-0.5"}) {
        reset(); Fixture f("pid_kp", value); f.invoke(); f.success();
    }
    // Syntax acceptance is not a physical tuning recommendation.
}
static void pid_unknown_and_serial_invalid() {
    { Fixture f("pid_unknown", "1"); f.invoke(); f.failure(); no_side_effects(); }
    reset(); char key[32] = "pid_kp", value[32] = "nan";
    deal_command(key, value); CHECK(Serial.output == "$result=error value\n"); no_side_effects();
}
#ifdef FISHBOT_CONFIG_BUFFERS
static void fixed_config_buffers() {
    init_config_service_strings();
    rosidl_runtime_c__String *strings[] = {&config_req.key, &config_req.value, &config_res.key, &config_res.value};
    char *addresses[4];
    for (size_t i = 0; i < 4; ++i) {
        addresses[i] = strings[i]->data;
        CHECK(strings[i]->capacity == 101 && strings[i]->size == 0 && strings[i]->data[0] == '\0');
        for (size_t j = 0; j < i; ++j) CHECK(addresses[i] != addresses[j]);
        std::memset(strings[i]->data, 'x', 100); strings[i]->data[100] = '\0'; strings[i]->size = 100;
    }
    init_config_service_strings();
    for (size_t i = 0; i < 4; ++i)
        CHECK(strings[i]->data == addresses[i] && strings[i]->size == 0 && strings[i]->data[0] == '\0');
}
#endif
#ifdef FISHBOT_PID_HANDOFF
static void coalesced_snapshot() {
    Fixture first("pid_ki", "0.125"); first.invoke(); first.success();
    Fixture second("pid_outlimit", "42"); second.invoke(); second.success();
    CHECK(pid_controller[0].updates == 0);
    drain_pid();
    for (const auto &pid : pid_controller)
        CHECK(pid.updates == 1 && pid.ki == .125f && pid.high == 42 && pid.low == -42);
}
static void serial_configuration() {
    char key[32] = "pid_outlimit", value[32] = "25";
    deal_command(key, value);
    CHECK(Serial.output == "$result=ok\n" && pid_controller[0].updates == 0);
    drain_pid();
    for (const auto &pid : pid_controller) CHECK(pid.updates == 1 && pid.high == 25 && pid.low == -25);
}
static void serial_storage_failure() {
    config.preferences.succeeds = false;
    char key[32] = "pid_kp", value[32] = "1.25";
    deal_command(key, value); drain_pid();
    CHECK(Serial.output == "$result=error save\n");
    for (const auto &pid : pid_controller) CHECK(pid.updates == 0 && pid.limits == 0);
    CHECK(!pending_pid_configuration.pending);
}
static void concurrent_snapshot() {
    std::atomic<bool> done{false};
    std::thread producer([&done]() {
        for (int n = 1; n <= 10000; ++n) {
            const float p = static_cast<float>((n - 1) % 100); // Exact quarters; all PWM limits <=100.
            config.preferences.values["pid_kp"] = std::to_string(p);
            config.preferences.values["pid_ki"] = std::to_string(p + .25f);
            config.preferences.values["pid_kd"] = std::to_string(p + .5f);
            config.preferences.values["pid_outlimit"] = std::to_string(p + .75f);
            stage_pid_configuration();
        }
        done.store(true);
    });
    bool coherent = true;
    do {
        drain_pid();
        if (pid_controller[0].updates != 0) {
            const auto &first = pid_controller[0];
            for (const auto &pid : pid_controller)
                coherent = coherent && pid.kp == first.kp && pid.ki == first.kp + .25f &&
                    pid.kd == first.kp + .5f && pid.high == first.kp + .75f && pid.low == -pid.high;
        }
    } while (!done.load());
    producer.join(); drain_pid();
    CHECK(coherent);
    for (const auto &pid : pid_controller) CHECK(pid.kp == 99 && pid.high == 99.75f);
}
#endif
int main(int argc, char **argv) {
    (void)&deal_command; // Pre-handoff red fixture also compiles the actual serial path.
    const std::string selected = argc > 1 ? argv[1] : "all";
    struct Case { const char *name; void (*run)(); };
    const Case cases[] = {
        {"echo", echo}, {"malformed_strings", malformed_strings}, {"response_capacity", response_capacity},
        {"storage_failure_pid", storage_failure_pid}, {"storage_failure_restart", storage_failure_restart},
        {"repeated_requests", repeated_requests}, {"empty_values", empty_values}, {"key_limit", key_limit},
        {"exact_capacity", exact_capacity}, {"null_response", null_response}, {"allocation_failure", allocation_failure},
        {"restart_schedule_failure", restart_schedule_failure}, {"pid_success", pid_success},
        {"restart_success", restart_success}, {"no_secret_log", no_secret_log},
        {"deferred_four_wheels", deferred_four_wheels},
        {"pid_rejects_nonnumeric", pid_rejects_nonnumeric}, {"pid_rejects_nonfinite", pid_rejects_nonfinite},
        {"pid_output_integer_percent", pid_output_integer_percent}, {"pid_accepts_numeric_syntax", pid_accepts_numeric_syntax},
        {"pid_unknown_and_serial_invalid", pid_unknown_and_serial_invalid},
#ifdef FISHBOT_CONFIG_BUFFERS
        {"fixed_config_buffers", fixed_config_buffers},
#endif
#ifdef FISHBOT_PID_HANDOFF
        {"coalesced_snapshot", coalesced_snapshot}, {"serial_configuration", serial_configuration},
        {"serial_storage_failure", serial_storage_failure}, {"concurrent_snapshot", concurrent_snapshot},
#endif
    };
    unsigned failed = 0, ran = 0;
    for (const auto &test : cases) {
        if (selected != "all" && selected != test.name) continue;
        ++ran; reset();
        try { test.run(); std::cout << "PASS " << test.name << '\n'; }
        catch (const std::exception &error) { ++failed; std::cout << "FAIL " << test.name << ": " << error.what() << '\n'; }
    }
    return ran > 0 && failed == 0 ? 0 : 1;
}
