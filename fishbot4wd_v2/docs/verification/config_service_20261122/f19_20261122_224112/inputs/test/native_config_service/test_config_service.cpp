// Tests compile the actual production function bodies extracted by the runner.
// NVS/RTOS/PID/String are substitutes: this does not prove board behavior.
#include <cctype>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>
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
    size_t putString(const char *k, const char *v) {
        ++calls;
        if (!succeeds) return 0;
        key = k; value = v;
        return std::strlen(v); // Checked against the installed ESP32 Preferences implementation.
    }
};
class FishBotConfig {
public:
    Preferences preferences;
    bool config(String key, String value);
    float kinematics_pid_kp() { return .8f; }
    float kinematics_pid_ki() { return .05f; }
    float kinematics_pid_kd() { return 0; }
    float kinematics_pid_out_limit() { return 100; }
    String config_str() { return String("native substitute"); } // Pre-patch red run only.
} config;
#include "config.inc"
struct PidController {
    unsigned updates = 0, limits = 0;
    void update_pid(float, float, float) { ++updates; }
    void out_limit(float, float) { ++limits; }
} pid_controller[4];
static unsigned restart_tasks = 0;
static int restart_task_result = 1;
static const int pdPASS = 1;
static void delay(int) { throw std::runtime_error("Must not run restart task"); }
static void esp_restart() { throw std::runtime_error("Must not restart"); }
static int xTaskCreate(void (*)(void *), const char *, unsigned, void *, unsigned, void *) {
    ++restart_tasks; return restart_task_result; // Do not execute the task.
}
struct rosidl_runtime_c__String { char *data; size_t size; size_t capacity; };
struct fishbot_interfaces__srv__FishBotConfig_Request { rosidl_runtime_c__String key, value; };
struct fishbot_interfaces__srv__FishBotConfig_Response { rosidl_runtime_c__String key, value; };
#include "callback.inc"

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
}
static void no_side_effects() {
    CHECK(config.preferences.calls == 0 && restart_tasks == 0);
    for (const auto &pid : pid_controller) CHECK(pid.updates == 0 && pid.limits == 0);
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
    CHECK(pid_controller[0].updates == 1 && pid_controller[1].updates == 1);
    // F07 four-wheel/cross-core application is intentionally outside this patch.
}
static void restart_success() {
    Fixture f("system", "restart"); f.invoke(); f.success(); CHECK(restart_tasks == 1);
}
static void no_secret_log() {
    Fixture f("wifi_pswd", "F19_TEST_SECRET"); f.invoke(); f.success();
    CHECK(logs.find("F19_TEST_SECRET") == std::string::npos);
}
int main(int argc, char **argv) {
    const std::string selected = argc > 1 ? argv[1] : "all";
    struct Case { const char *name; void (*run)(); };
    const Case cases[] = {
        {"echo", echo}, {"malformed_strings", malformed_strings}, {"response_capacity", response_capacity},
        {"storage_failure_pid", storage_failure_pid}, {"storage_failure_restart", storage_failure_restart},
        {"repeated_requests", repeated_requests}, {"empty_values", empty_values}, {"key_limit", key_limit},
        {"exact_capacity", exact_capacity}, {"null_response", null_response}, {"allocation_failure", allocation_failure},
        {"restart_schedule_failure", restart_schedule_failure}, {"pid_success", pid_success},
        {"restart_success", restart_success}, {"no_secret_log", no_secret_log},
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
