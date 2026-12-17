// Native unit tests for Wave 1 tail patch (B):
// 1) Kinematics::set_motor_param / motor_speed bounds checks & FISHLOG_WARN;
// 2) FishBotConfig::load_positive_float_ emits FISHLOG_WARN on invalid NVS fallback.
#include "Kinematics.h"
#include "fishbot_config.h"
#include "fishlog.h"

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

TestSerial Serial;
TestWiFi WiFi;
FishLogTestSink g_fishlog_sink;

#define CHECK(cond)                                                            \
    do                                                                         \
    {                                                                          \
        if (!(cond))                                                           \
            throw std::runtime_error(std::string("CHECK failed: ") + #cond);   \
    } while (0)

static bool close_f(float actual, float expected, float tol = 1e-4f)
{
    return std::isfinite(actual) && std::isfinite(expected) && std::fabs(actual - expected) <= tol;
}

static void reset_env()
{
    Preferences::clear_all();
    g_fishlog_sink.reset();
}

static void test_valid_motor_ids_succeed_without_warn()
{
    reset_env();
    Kinematics kin{};
    kin.set_motion_model(MOTION_DIFFERENTIAL_DRIVE);
    kin.set_kinematic_param(170.0f);
    kin.set_kinematic_calib(1.0f, 1.0f, 1.0f, 1.0f);
    for (uint8_t id = 0; id < Kinematics::kMaxMotors; ++id)
    {
        kin.set_motor_param(id, 100000);
    }
    const int32_t zero_ticks[4] = {0, 0, 0, 0};
    kin.rebase_motor_ticks(1000, zero_ticks);
    kin.update_motor_ticks(11000, 10, 20, 30, 40);

    CHECK(close_f(kin.motor_speed(0), 100.0f));
    CHECK(close_f(kin.motor_speed(1), 200.0f));
    CHECK(close_f(kin.motor_speed(2), 300.0f));
    CHECK(close_f(kin.motor_speed(3), 400.0f));
    CHECK(g_fishlog_sink.warn_count == 0);
}

static void test_set_motor_param_out_of_bounds_warns_and_preserves_state()
{
    reset_env();
    Kinematics kin{};
    kin.set_motion_model(MOTION_DIFFERENTIAL_DRIVE);
    kin.set_kinematic_param(170.0f);
    kin.set_kinematic_calib(1.0f, 1.0f, 1.0f, 1.0f);
    for (uint8_t id = 0; id < Kinematics::kMaxMotors; ++id)
    {
        kin.set_motor_param(id, 100000);
    }
    const int32_t zero_ticks[4] = {0, 0, 0, 0};
    kin.rebase_motor_ticks(1000, zero_ticks);
    kin.update_motor_ticks(11000, 10, 20, 30, 40);

    const uint8_t bad_ids[] = {Kinematics::kMaxMotors, 5, 128, 255};
    unsigned expected_warns = 0;
    for (uint8_t bad_id : bad_ids)
    {
        kin.set_motor_param(bad_id, 999999);
        ++expected_warns;
        CHECK(g_fishlog_sink.warn_count == expected_warns);
        CHECK(g_fishlog_sink.last_warn.find("kinematics:") == 0);
        CHECK(g_fishlog_sink.last_warn.find("set_motor_param") != std::string::npos);
    }

    // 越界调用不得破坏已有合法电机状态
    CHECK(close_f(kin.motor_speed(0), 100.0f));
    CHECK(close_f(kin.motor_speed(1), 200.0f));
    CHECK(close_f(kin.motor_speed(2), 300.0f));
    CHECK(close_f(kin.motor_speed(3), 400.0f));
    CHECK(g_fishlog_sink.warn_count == expected_warns);
}

static void test_motor_speed_out_of_bounds_returns_zero_and_warns()
{
    reset_env();
    Kinematics kin{};
    const uint8_t bad_ids[] = {Kinematics::kMaxMotors, 5, 127, 255};
    unsigned expected_warns = 0;
    for (uint8_t bad_id : bad_ids)
    {
        const float speed = kin.motor_speed(bad_id);
        ++expected_warns;
        CHECK(speed == 0.0f);
        CHECK(g_fishlog_sink.warn_count == expected_warns);
        CHECK(g_fishlog_sink.last_warn.find("kinematics:") == 0);
        CHECK(g_fishlog_sink.last_warn.find("motor_speed") != std::string::npos);
    }
}

static void test_config_invalid_nvs_emits_warn_with_key_and_values()
{
    reset_env();
    FishBotConfig cfg;
    Preferences::set_raw("wheel_dist", "-12.5");
    const float expected_default = std::strtof(CONFIG_DEFAULT_KINEMATIC_WHEEL_DISTANCE, nullptr);
    const float loaded = cfg.kinematics_wheel_distance();

    CHECK(close_f(loaded, expected_default));
    CHECK(g_fishlog_sink.warn_count == 1);
    CHECK(g_fishlog_sink.debug_count == 0);
    CHECK(g_fishlog_sink.last_warn.find("config:") == 0);
    CHECK(g_fishlog_sink.last_warn.find("wheel_dist=-12.500000") != std::string::npos);
    CHECK(g_fishlog_sink.last_warn.find("fallback=360.000000") != std::string::npos);

    // 合法 NVS 参数不触发告警
    reset_env();
    Preferences::set_raw("wheel_dist", "170.0");
    CHECK(close_f(cfg.kinematics_wheel_distance(), 170.0f));
    CHECK(g_fishlog_sink.warn_count == 0);
}

int main()
{
    struct Case
    {
        const char *name;
        void (*run)();
    };
    const Case cases[] = {
        {"valid_motor_ids_succeed_without_warn", test_valid_motor_ids_succeed_without_warn},
        {"set_motor_param_out_of_bounds_warns_and_preserves_state",
         test_set_motor_param_out_of_bounds_warns_and_preserves_state},
        {"motor_speed_out_of_bounds_returns_zero_and_warns",
         test_motor_speed_out_of_bounds_returns_zero_and_warns},
        {"config_invalid_nvs_emits_warn_with_key_and_values",
         test_config_invalid_nvs_emits_warn_with_key_and_values},
    };
    unsigned failed = 0;
    for (const auto &c : cases)
    {
        reset_env();
        try
        {
            c.run();
            std::cout << "PASS " << c.name << '\n';
        }
        catch (const std::exception &e)
        {
            ++failed;
            std::cout << "FAIL " << c.name << ": " << e.what() << '\n';
        }
    }
    return failed == 0 ? 0 : 1;
}
