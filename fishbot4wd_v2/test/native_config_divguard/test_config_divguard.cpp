// Native unit tests for Wave 1 P0-4: NVS kinematic parameter clamping & Kinematics div-by-zero guard.
#include "fishbot_config.h"
#include "Kinematics.h"
#include "shim/fishlog.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

TestSerial Serial;
TestWiFi WiFi;
FishLogTestSink g_fishlog_sink;

#define CHECK(cond)                                                 \
    do                                                              \
    {                                                               \
        if (!(cond))                                                \
            throw std::runtime_error(std::string("CHECK failed: ") + #cond); \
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

static void test_write_validation_rejects_bad_kinematics()
{
    FishBotConfig cfg;
    const char *keys[] = {
        "wheel_dist", "wheel_dist_a", "wheel_dist_b",
        "dspeed_factor", "mspeed_facotr", "mspeed_factor",
        "calib_mx", "calib_dx", "calib_myaw", "calib_dyaw"};
    const char *bad_values[] = {
        "0", "0.0", "-0.0", "-1", "-170.5", "1e-9", "-1e-9", "nan", "inf", "-inf", "abc", "10x"};

    for (const char *key : keys)
    {
        for (const char *bad : bad_values)
        {
            CHECK(!cfg.valid_config_value(String(key), String(bad)));
            CHECK(!cfg.config(String(key), String(bad)));
        }
        CHECK(cfg.valid_config_value(String(key), String("170.5")));
        CHECK(cfg.valid_config_value(String(key), String(" 1.25 ")));
        CHECK(cfg.valid_config_value(String(key), String("0.001")));
    }
}

static void test_pid_behavior_unchanged()
{
    FishBotConfig cfg;
    // PID 参数行为不得改变：允许 0、负数、正数，拒绝 nan/inf/非数字；pid_outlimit 允许 0..100
    for (const char *v : {"0", "0.30", "-0.5", "1e-3"})
        CHECK(cfg.valid_config_value(String("pid_kp"), String(v)));
    for (const char *v : {"nan", "inf", "garbage"})
        CHECK(!cfg.valid_config_value(String("pid_kp"), String(v)));
    CHECK(cfg.valid_config_value(String("pid_outlimit"), String("0")));
    CHECK(cfg.valid_config_value(String("pid_outlimit"), String("100")));
    CHECK(!cfg.valid_config_value(String("pid_outlimit"), String("-1")));
    CHECK(!cfg.valid_config_value(String("pid_outlimit"), String("101")));
}

static void test_load_clamping_corrupted_nvs()
{
    FishBotConfig cfg;
    struct ParamSpec
    {
        const char *key;
        float (FishBotConfig::*getter)();
        float expected_default;
    };
    const ParamSpec specs[] = {
        {"wheel_dist", &FishBotConfig::kinematics_wheel_distance,
         std::strtof(CONFIG_DEFAULT_KINEMATIC_WHEEL_DISTANCE, nullptr)},
        {"wheel_dist_a", &FishBotConfig::kinematics_wheel_distance_a,
         std::strtof(CONFIG_DEFAULT_KINEMATIC_WHEEL_DISTANCE_A, nullptr)},
        {"wheel_dist_b", &FishBotConfig::kinematics_wheel_distance_b,
         std::strtof(CONFIG_DEFAULT_KINEMATIC_WHEEL_DISTANCE_B, nullptr)},
        {"dspeed_factor", &FishBotConfig::motor_param_dspeed_factor,
         std::strtof(CONFIG_DEFAULT_MOTOR_PARAM_DSPEED_FACTOR, nullptr)},
        {"mspeed_facotr", &FishBotConfig::motor_param_mspeed_factor,
         std::strtof(CONFIG_DEFAULT_MOTOR_PARAM_MSPEED_FACTOR, nullptr)},
        {"calib_mx", &FishBotConfig::kinematics_calib_mx,
         std::strtof(CONFIG_DEFAULT_KINEMATIC_ODOM_CALIB_MX, nullptr)},
        {"calib_dx", &FishBotConfig::kinematics_calib_dx,
         std::strtof(CONFIG_DEFAULT_KINEMATIC_ODOM_CALIB_DX, nullptr)},
        {"calib_myaw", &FishBotConfig::kinematics_calib_myaw,
         std::strtof(CONFIG_DEFAULT_KINEMATIC_ODOM_CALIB_MYAW, nullptr)},
        {"calib_dyaw", &FishBotConfig::kinematics_calib_dyaw,
         std::strtof(CONFIG_DEFAULT_KINEMATIC_ODOM_CALIB_DYAW, nullptr)},
    };

    const char *corrupted_values[] = {"0", "-50", "-0.0001", "1e-9", "-1e-9", "nan", "inf", "garbage"};
    for (const auto &spec : specs)
    {
        for (const char *bad : corrupted_values)
        {
            reset_env();
            Preferences::set_raw(spec.key, bad);
            const float loaded = (cfg.*(spec.getter))();
            CHECK(close_f(loaded, spec.expected_default));
        }
        // 合法正值应原样返回
        reset_env();
        Preferences::set_raw(spec.key, "12.345");
        const float loaded = (cfg.*(spec.getter))();
        CHECK(close_f(loaded, 12.345f));
    }

    // 直接测 sanitize_positive_param 边界
    CHECK(close_f(FishBotConfig::sanitize_positive_param(0.0f, 360.0f), 360.0f));
    CHECK(close_f(FishBotConfig::sanitize_positive_param(-1.0f, 360.0f), 360.0f));
    CHECK(close_f(FishBotConfig::sanitize_positive_param(1e-7f, 360.0f), 360.0f));
    CHECK(close_f(FishBotConfig::sanitize_positive_param(std::numeric_limits<float>::quiet_NaN(), 360.0f), 360.0f));
    CHECK(close_f(FishBotConfig::sanitize_positive_param(std::numeric_limits<float>::infinity(), 360.0f), 360.0f));
    CHECK(close_f(FishBotConfig::sanitize_positive_param(170.0f, 360.0f), 170.0f));
}

static void test_kinematics_diff_divzero_guard()
{
    const float bad_distances[] = {
        0.0f, 1e-7f, -1e-7f,
        std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::infinity(),
        -std::numeric_limits<float>::infinity()};

    for (float bad_dist : bad_distances)
    {
        reset_env();
        Kinematics kin{};
        kin.set_motion_model(MOTION_DIFFERENTIAL_DRIVE);
        kin.set_kinematic_param(bad_dist);
        float vx = -1.0f, vy = -1.0f, wz = -1.0f;
        kin.kinematic_forward(100.0f, 200.0f, 100.0f, 200.0f, vx, vy, wz);
        CHECK(close_f(vx, 150.0f));
        CHECK(close_f(vy, 0.0f));
        CHECK(std::isfinite(wz) && wz == 0.0f);
        CHECK(g_fishlog_sink.warn_count == 1);
    }

    // 正常轮距下应无告警且角速度准确
    reset_env();
    Kinematics kin{};
    kin.set_motion_model(MOTION_DIFFERENTIAL_DRIVE);
    kin.set_kinematic_param(170.0f);
    float vx = 0.0f, vy = 0.0f, wz = 0.0f;
    kin.kinematic_forward(100.0f, 200.0f, 100.0f, 200.0f, vx, vy, wz);
    CHECK(close_f(vx, 150.0f));
    CHECK(close_f(vy, 0.0f));
    CHECK(close_f(wz, (200.0f + 200.0f - 100.0f - 100.0f) / (2.0f * 170.0f)));
    CHECK(g_fishlog_sink.warn_count == 0);
}

static void test_kinematics_mecanum_divzero_guard()
{
    reset_env();
    Kinematics kin{};
    kin.set_motion_model(MOTION_OMNIDIRECTIONAL);
    kin.set_kinematic_param(0.0f, 0.0f);
    float vx = 0.0f, vy = 0.0f, wz = -1.0f;
    kin.kinematic_forward(100.0f, 200.0f, 100.0f, 200.0f, vx, vy, wz);
    CHECK(std::isfinite(wz) && wz == 0.0f);
    CHECK(g_fishlog_sink.warn_count == 1);

    // a + b = 0 同样导致除数为 0
    reset_env();
    Kinematics kin_cancel{};
    kin_cancel.set_motion_model(MOTION_OMNIDIRECTIONAL);
    kin_cancel.set_kinematic_param(100.0f, -100.0f);
    kin_cancel.kinematic_forward(100.0f, 200.0f, 100.0f, 200.0f, vx, vy, wz);
    CHECK(std::isfinite(wz) && wz == 0.0f);
    CHECK(g_fishlog_sink.warn_count == 1);

    // 极小值 (4 * 1e-8 < 1e-6)
    reset_env();
    Kinematics kin_tiny{};
    kin_tiny.set_motion_model(MOTION_OMNIDIRECTIONAL);
    kin_tiny.set_kinematic_param(1e-8f, 1e-8f);
    kin_tiny.kinematic_forward(100.0f, 200.0f, 100.0f, 200.0f, vx, vy, wz);
    CHECK(std::isfinite(wz) && wz == 0.0f);
    CHECK(g_fishlog_sink.warn_count == 1);
}

static void test_warn_throttling()
{
    reset_env();
    Kinematics kin{};
    kin.set_motion_model(MOTION_DIFFERENTIAL_DRIVE);
    kin.set_kinematic_param(0.0f);
    float vx = 0.0f, vy = 0.0f, wz = 0.0f;
    for (int i = 0; i < 250; ++i)
    {
        kin.kinematic_forward(10.0f, 20.0f, 10.0f, 20.0f, vx, vy, wz);
        CHECK(wz == 0.0f);
    }
    // 节流间隔 100：250 次调用应仅打 3 次告警（第 1、101、201 次）
    CHECK(g_fishlog_sink.warn_count == 3);
}

static void test_odom_remains_finite_on_zero_wheel_dist()
{
    reset_env();
    Kinematics kin{};
    kin.set_motion_model(MOTION_DIFFERENTIAL_DRIVE);
    for (int i = 0; i < 4; ++i)
        kin.set_motor_param(i, 103133);
    kin.set_kinematic_param(0.0f);
    kin.set_kinematic_calib(1.0f, 1.0f, 1.0f, 1.0f);
    kin.update_motor_ticks(10000, 1, 5, 1, 5);
    const odom_t &o = kin.odom();
    CHECK(std::isfinite(o.x) && std::isfinite(o.y) && std::isfinite(o.yaw));
    CHECK(std::isfinite(o.linear_x_speed) && std::isfinite(o.angular_speed));
    CHECK(o.angular_speed == 0.0f);
    CHECK(g_fishlog_sink.warn_count == 1);
}

int main()
{
    struct Case
    {
        const char *name;
        void (*run)();
    };
    const Case cases[] = {
        {"write_validation_rejects_bad_kinematics", test_write_validation_rejects_bad_kinematics},
        {"pid_behavior_unchanged", test_pid_behavior_unchanged},
        {"load_clamping_corrupted_nvs", test_load_clamping_corrupted_nvs},
        {"kinematics_diff_divzero_guard", test_kinematics_diff_divzero_guard},
        {"kinematics_mecanum_divzero_guard", test_kinematics_mecanum_divzero_guard},
        {"warn_throttling", test_warn_throttling},
        {"odom_remains_finite_on_zero_wheel_dist", test_odom_remains_finite_on_zero_wheel_dist},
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
