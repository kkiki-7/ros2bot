// 主机原生测试：编码器快照不可用时，/imu 仍可独立取样（read_imu_only_snapshot）。
// 与 test_snapshot.cpp 共用同一份被测代码区（SENSOR_SNAPSHOT 标记之间），桩与其保持一致。
#include <atomic>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <mutex>
#include <stdexcept>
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
    odom_t odom() { odom_t s{}; s.x = 1; return s; }
    float motor_speed(size_t) { return 0; }
} kinematics;
static struct ImuSubstitute {
    bool enabled = true, invalid = false, update_result = true, last_still = true;
    unsigned updates = 0;
    bool isEnable() { return enabled; }
    bool update(bool still, uint32_t) { last_still = still; ++updates; return update_result; }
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

static void publishes_when_odom_snapshot_never_written() {
    SensorSnapshot s; CHECK(!read_sensor_snapshot(s));                 // 编码器侧没有任何有效快照
    CHECK(read_imu_only_snapshot(s) && s.imu_valid && s.imu.angular_velocity.x == 3 && s.imu_stamp_ms == 100100);
    CHECK(!s.valid && s.odom.x == 0 && s.wheel[0] == 0);              // 不带任何 odom/轮速内容
}
static void publishes_when_fault_epoch_invalidates_odom() {
    update_sensor_snapshot(false); ++motion_command_epoch;
    SensorSnapshot s; CHECK(!read_sensor_snapshot(s));
    CHECK(read_imu_only_snapshot(s) && s.imu_valid && !s.valid);
}
static void publishes_when_odom_snapshot_is_stale() {
    update_sensor_snapshot(true); now_ms = 100 + CMD_VEL_TIMEOUT_MS + 50;
    SensorSnapshot s; CHECK(!read_sensor_snapshot(s));
    CHECK(read_imu_only_snapshot(s) && s.imu_valid);
}
static void zupt_never_asserted_without_wheel_info() {
    imu.last_still = true; SensorSnapshot s; CHECK(read_imu_only_snapshot(s));
    CHECK(imu.updates == 1 && !imu.last_still);
}
static void requires_time_sync() {
    synchronized = false; SensorSnapshot s; CHECK(!read_imu_only_snapshot(s) && imu.updates == 0);
}
static void disabled_or_failed_imu_not_published() {
    imu.enabled = false; SensorSnapshot s; CHECK(!read_imu_only_snapshot(s) && !s.imu_valid);
    imu.enabled = true; imu.update_result = false; CHECK(!read_imu_only_snapshot(s));
    imu.update_result = true; imu.invalid = true; CHECK(!read_imu_only_snapshot(s));
}
static void normal_path_unchanged() {
    update_sensor_snapshot(true); SensorSnapshot s;
    CHECK(read_sensor_snapshot(s) && s.valid && s.imu_valid && s.odom.x == 1 && s.outputs_zero);
}
int main() {
    struct Case { const char *name; void (*run)(); };
    const Case cases[] = {{"publishes_when_odom_snapshot_never_written", publishes_when_odom_snapshot_never_written},
        {"publishes_when_fault_epoch_invalidates_odom", publishes_when_fault_epoch_invalidates_odom},
        {"publishes_when_odom_snapshot_is_stale", publishes_when_odom_snapshot_is_stale},
        {"zupt_never_asserted_without_wheel_info", zupt_never_asserted_without_wheel_info},
        {"requires_time_sync", requires_time_sync}, {"disabled_or_failed_imu_not_published", disabled_or_failed_imu_not_published},
        {"normal_path_unchanged", normal_path_unchanged}};
    unsigned failed = 0;
    for (const auto &test : cases) {
        sensor_snapshot = {}; now_ms = 100; synchronized = true; imu = ImuSubstitute(); motion_command_epoch = 0;
        try { test.run(); std::cout << "PASS " << test.name << '\n'; }
        catch (const std::exception &e) { ++failed; std::cout << "FAIL " << test.name << ": " << e.what() << '\n'; }
    }
    return failed ? 1 : 0;
}
