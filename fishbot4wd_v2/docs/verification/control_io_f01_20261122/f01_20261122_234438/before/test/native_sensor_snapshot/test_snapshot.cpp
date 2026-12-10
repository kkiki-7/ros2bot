#include <atomic>
#include <cstdint>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <thread>
#include "types.inc"
#define CHECK(c) do { if (!(c)) throw std::runtime_error(#c); } while (0)
struct portMUX_TYPE { std::mutex mutex; };
#define portMUX_INITIALIZER_UNLOCKED {}
#define portENTER_CRITICAL(mux) (mux)->mutex.lock()
#define portEXIT_CRITICAL(mux) (mux)->mutex.unlock()
static struct KinematicsSubstitute {
    float sample = 0;
    odom_t odom() {
        odom_t result{}; result.x = sample; result.y = -sample; result.yaw = sample + .25f;
        result.quaternion.w = sample + .5f; result.linear_x_speed = sample + .75f; return result;
    }
    float motor_speed(size_t i) { return sample + static_cast<float>(i); }
} kinematics;
static struct ImuSubstitute {
    float sample = 0;
    bool enabled = true;
    bool isEnable() { return enabled; }
    void getImuDriverData(imu_t &result) {
        result = {}; result.angular_velocity.x = sample; result.linear_acceleration.z = sample + 1;
        result.orientation.w = sample + 2; result.orientation_euler.y = sample + 3;
    }
} imu;
static int64_t rmw_uros_epoch_millis() { return static_cast<int64_t>(kinematics.sample) + 1000; }
#include "snapshot.inc"
static bool coherent(const SensorSnapshot &s) {
    const float n = s.odom.x;
    bool valid = s.valid && s.stamp_ms == static_cast<int64_t>(n) + 1000 && s.odom.y == -n && s.odom.yaw == n + .25f && s.odom.quaternion.w == n + .5f && s.odom.linear_x_speed == n + .75f;
    for (size_t i = 0; i < 4; ++i) valid = valid && s.wheel[i] == n + static_cast<float>(i);
    return valid && (!s.imu_valid || (s.imu.angular_velocity.x == n && s.imu.linear_acceleration.z == n + 1 &&
        s.imu.orientation.w == n + 2 && s.imu.orientation_euler.y == n + 3));
}
static void initial_invalid() { sensor_snapshot = {}; SensorSnapshot s; CHECK(!read_sensor_snapshot(s)); }
static void independent_copy() {
    kinematics.sample = imu.sample = 7; imu.enabled = true; update_sensor_snapshot();
    SensorSnapshot copy; CHECK(read_sensor_snapshot(copy) && coherent(copy));
    copy.wheel[0] = -100; kinematics.sample = imu.sample = 10;
    SensorSnapshot previous; CHECK(read_sensor_snapshot(previous) && previous.odom.x == 7 && previous.wheel[0] == 7);
    CHECK(previous.stamp_ms == 1007); // Reading again does not give an old sample a new timestamp.
}
static void disabled_imu() {
    kinematics.sample = imu.sample = 5; imu.enabled = false; update_sensor_snapshot();
    SensorSnapshot s; CHECK(read_sensor_snapshot(s) && coherent(s) && !s.imu_valid && s.imu.linear_acceleration.z == 0);
}
static void concurrent_reads() {
    sensor_snapshot = {}; imu.enabled = true;
    std::atomic<bool> done{false};
    std::thread producer([&done]() {
        for (unsigned n = 1; n <= 20000; ++n) { kinematics.sample = imu.sample = static_cast<float>(n); update_sensor_snapshot(); }
        done.store(true);
    });
    bool valid = true;
    do { SensorSnapshot s; if (read_sensor_snapshot(s)) valid = valid && coherent(s); } while (!done.load());
    producer.join(); SensorSnapshot last; CHECK(read_sensor_snapshot(last) && coherent(last) && last.odom.x == 20000 && valid);
}
int main() {
    struct Case { const char *name; void (*run)(); };
    const Case cases[] = {{"initial_invalid", initial_invalid}, {"independent_copy", independent_copy}, {"disabled_imu", disabled_imu}, {"concurrent_reads_20000", concurrent_reads}};
    unsigned failed = 0;
    for (const auto &test : cases) {
        try { test.run(); std::cout << "PASS " << test.name << '\n'; }
        catch (const std::exception &e) { ++failed; std::cout << "FAIL " << test.name << ": " << e.what() << '\n'; }
    }
    return failed ? 1 : 0;
}
