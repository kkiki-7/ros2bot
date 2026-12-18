#include <atomic>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <chrono>
#include <future>
#include "types.inc"
#include "ImuMath.h"
#define CHECK(c) do { if (!(c)) throw std::runtime_error(#c); } while (0)
struct portMUX_TYPE { std::mutex mutex; };
#define portMUX_INITIALIZER_UNLOCKED {}
#define portMUX_TRY_LOCK 0
#define portTRY_ENTER_CRITICAL(mux, timeout) (mux)->mutex.try_lock()
#define portEXIT_CRITICAL(mux) (mux)->mutex.unlock()
static std::atomic<uint32_t> now_ms{100};
static uint32_t millis() { return now_ms.load(); }
static bool synchronized = true;
static int64_t rmw_uros_epoch_millis() { return 100000LL + millis(); }
static bool rmw_uros_epoch_synchronized() { return synchronized; }
static struct KinematicsSubstitute {
    float sample = 0;
    odom_t odom() {
        odom_t s{}; s.x = sample; s.y = -sample; s.yaw = sample + .25f;
        s.quaternion.w = sample + .5f; s.linear_x_speed = sample + .75f; return s;
    }
    float motor_speed(size_t i) { return sample + static_cast<float>(i); }
} kinematics;
static struct ImuSubstitute {
    bool enabled = true, invalid = false;
    uint32_t delay_ms = 0;
    unsigned updates = 0;
    bool isEnable() { return enabled; }
    bool update(bool, uint32_t) { now_ms.fetch_add(delay_ms); ++updates; return true; }
    void getImuDriverData(imu_t &s) {
        s = {}; s.angular_velocity.x = invalid ? std::numeric_limits<float>::infinity() : 3;
        s.linear_acceleration.z = 4; s.orientation.w = 1;
    }
} imu;
static std::atomic<uint32_t> motion_command_epoch{0};
static constexpr uint32_t CMD_VEL_TIMEOUT_MS = 500;
#ifndef FISHBOT_NATIVE_TEST
#define FISHBOT_NATIVE_TEST 1
#endif
#define FISHBOT_NATIVE_SNAPSHOT_ONLY 1
#include "../../src/sensor_snapshot.cpp"
#undef FISHBOT_NATIVE_SNAPSHOT_ONLY
static bool coherent(const SensorSnapshot &s) {
    const float n = s.odom.x;
    bool valid = s.valid && s.odom.y == -n && s.odom.yaw == n + .25f &&
        s.odom.quaternion.w == n + .5f && s.odom.linear_x_speed == n + .75f;
    for (size_t i = 0; i < 4; ++i) valid = valid && s.wheel[i] == n + static_cast<float>(i);
    return valid;
}
static void initial_invalid() { SensorSnapshot s; CHECK(!read_sensor_snapshot(s)); }
static void independent_copy() {
    kinematics.sample = 7; update_sensor_snapshot(false);
    CHECK(imu.updates == 0);
    now_ms = 150; SensorSnapshot s; CHECK(read_sensor_snapshot(s) && coherent(s));
    CHECK(s.stamp_ms == 100100 && s.imu_stamp_ms == 100150 && s.imu_valid);
    s.wheel[0] = -100; kinematics.sample = 10;
    SensorSnapshot again; CHECK(read_sensor_snapshot(again) && again.odom.x == 7 && again.wheel[0] == 7);
    CHECK(again.stamp_ms == 100100);
}
static void disabled_imu() {
    imu.enabled = false; update_sensor_snapshot(true);
    SensorSnapshot s; CHECK(read_sensor_snapshot(s) && !s.imu_valid && s.outputs_zero && imu.updates == 0);
}
static void stale_or_unsynchronized() {
    update_sensor_snapshot(false); SensorSnapshot s;
    now_ms = 600; CHECK(read_sensor_snapshot(s));
    now_ms = 601; CHECK(!read_sensor_snapshot(s));
    now_ms = 100; synchronized = false; CHECK(!read_sensor_snapshot(s));
}
static void imu_delay_and_nonfinite() {
    update_sensor_snapshot(false); imu.invalid = true; SensorSnapshot s;
    CHECK(read_sensor_snapshot(s) && !s.imu_valid);
    imu.invalid = false; imu.delay_ms = 501; CHECK(!read_sensor_snapshot(s));
}
static void monotonic_wrap() {
    now_ms = UINT32_MAX - 20; update_sensor_snapshot(false); now_ms = 29;
    SensorSnapshot s; CHECK(read_sensor_snapshot(s) && s.stamp_ms == 99979);
}
static void concurrent_reads() {
    std::atomic<bool> done{false};
    std::thread producer([&done]() {
        for (int n = 1; n <= 20000; ++n) { kinematics.sample = static_cast<float>(n); update_sensor_snapshot(false); }
        done = true;
    });
    bool valid = true;
    do { SensorSnapshot s; if (read_sensor_snapshot(s)) valid = valid && coherent(s); } while (!done.load());
    producer.join(); update_sensor_snapshot(false);
    SensorSnapshot last; CHECK(read_sensor_snapshot(last) && coherent(last) && last.odom.x == 20000 && valid);
}
static void abnormal_holder_drops_telemetry() {
    kinematics.sample = 7; update_sensor_snapshot(false);
    std::promise<void> locked;
    std::thread holder([&]() {
        sensor_snapshot_mux.mutex.lock(); locked.set_value();
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        sensor_snapshot_mux.mutex.unlock();
    });
    locked.get_future().wait();
    kinematics.sample = 9;
    const auto start = std::chrono::steady_clock::now();
    update_sensor_snapshot(false); SensorSnapshot s;
    const bool rejected = !read_sensor_snapshot(s);
    const bool fast = std::chrono::steady_clock::now() - start < std::chrono::milliseconds(150);
    holder.join();
    CHECK(rejected && fast && sensor_snapshot.odom.x == 7);
    update_sensor_snapshot(false); CHECK(read_sensor_snapshot(s) && s.odom.x == 9);
}
static void fault_invalidates_old_telemetry() {
    update_sensor_snapshot(false); ++motion_command_epoch;
    SensorSnapshot s; CHECK(!read_sensor_snapshot(s));
    update_sensor_snapshot(true); CHECK(read_sensor_snapshot(s) && s.outputs_zero);
}
int main() {
    struct Case { const char *name; void (*run)(); };
    const Case cases[] = {{"initial_invalid", initial_invalid}, {"independent_copy", independent_copy},
        {"disabled_imu", disabled_imu}, {"stale_or_unsynchronized", stale_or_unsynchronized},
        {"imu_delay_and_nonfinite", imu_delay_and_nonfinite}, {"monotonic_wrap", monotonic_wrap},
        {"concurrent_reads_20000", concurrent_reads}, {"abnormal_holder_drops_telemetry", abnormal_holder_drops_telemetry},
        {"fault_invalidates_old_telemetry", fault_invalidates_old_telemetry}};
    unsigned failed = 0;
    for (const auto &test : cases) {
        sensor_snapshot = {}; now_ms = 100; synchronized = true; imu = ImuSubstitute(); motion_command_epoch = 0;
        try { test.run(); std::cout << "PASS " << test.name << '\n'; }
        catch (const std::exception &e) { ++failed; std::cout << "FAIL " << test.name << ": " << e.what() << '\n'; }
    }
    return failed ? 1 : 0;
}
