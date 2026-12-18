#ifndef FISHBOT_NATIVE_TEST
#include "fishbot_internal.h"
#include <cmath>
#endif

#if !defined(FISHBOT_NATIVE_TEST) || !defined(FISHBOT_NATIVE_COVARIANCE_ONLY)
// SENSOR_SNAPSHOT_BEGIN
// Control owns kinematics; transport owns Wire/IMU/display after setup.
// Only fixed-size odom/wheel data crosses cores. No rmw context access here.
#ifdef FISHBOT_NATIVE_TEST
struct SensorSnapshot {
    odom_t odom;
    float wheel[4];
    imu_t imu;
    int64_t stamp_ms;
    int64_t imu_stamp_ms;
    uint32_t captured_ms;
    bool outputs_zero;
    bool imu_valid;
    bool valid;
    uint32_t fault_epoch;
};
#endif
portMUX_TYPE sensor_snapshot_mux = portMUX_INITIALIZER_UNLOCKED;
SensorSnapshot sensor_snapshot{};

void update_sensor_snapshot(bool outputs_zero)
{
    SensorSnapshot next{};
    next.odom = kinematics.odom();
    for (size_t i = 0; i < 4; ++i)
        next.wheel[i] = kinematics.motor_speed(i);
    next.captured_ms = millis();
    next.outputs_zero = outputs_zero;
    next.valid = true;
    next.fault_epoch = motion_command_epoch.load(std::memory_order_acquire);
    if (!portTRY_ENTER_CRITICAL(&sensor_snapshot_mux, portMUX_TRY_LOCK))
        return; // Drop telemetry, never wait before the next PWM cycle.
    sensor_snapshot = next;
    portEXIT_CRITICAL(&sensor_snapshot_mux);
}

// 在 transport 核采样 IMU 并做有限值检查。wheels_are_still 仅供 ZUPT 使用，未知时必须传 false。
static void sample_imu_into(SensorSnapshot &snapshot, bool wheels_are_still)
{
    snapshot.imu_valid = imu.isEnable();
    if (!snapshot.imu_valid)
        return;
    snapshot.imu_valid = imu.update(wheels_are_still, millis());
    imu.getImuDriverData(snapshot.imu);
    snapshot.imu_stamp_ms = rmw_uros_epoch_millis();
    const float values[] = {snapshot.imu.angular_velocity.x, snapshot.imu.angular_velocity.y,
        snapshot.imu.angular_velocity.z, snapshot.imu.linear_acceleration.x,
        snapshot.imu.linear_acceleration.y, snapshot.imu.linear_acceleration.z,
        snapshot.imu.orientation.x, snapshot.imu.orientation.y,
        snapshot.imu.orientation.z, snapshot.imu.orientation.w};
    for (float value : values)
        snapshot.imu_valid = snapshot.imu_valid && std::isfinite(value);
}

bool read_sensor_snapshot(SensorSnapshot &snapshot)
{
    if (!portTRY_ENTER_CRITICAL(&sensor_snapshot_mux, portMUX_TRY_LOCK))
        return false;
    snapshot = sensor_snapshot;
    portEXIT_CRITICAL(&sensor_snapshot_mux);
    const uint32_t age_ms = millis() - snapshot.captured_ms;
    // Reuse the existing 500ms software freshness budget; this is telemetry
    // suppression, not a new physical sensor safety limit.
    if (!snapshot.valid || snapshot.fault_epoch != motion_command_epoch.load(std::memory_order_acquire) ||
        age_ms > CMD_VEL_TIMEOUT_MS || !rmw_uros_epoch_synchronized())
        return false;
    snapshot.stamp_ms = rmw_uros_epoch_millis() - age_ms;
    // IMU is sampled by this transport reader, with its own acquisition stamp.
    // The installed driver has no I2C-success result: validity below cannot
    // prove bus freshness on hardware (F06/F15 remains open).
    // 零速更新(ZUPT)所需的“四轮静止”来自控制核已拷出的快照副本，不跨核直接访问控制数据。
    sample_imu_into(snapshot, imu_math::wheels_still(snapshot.wheel, snapshot.outputs_zero));
    return snapshot.fault_epoch == motion_command_epoch.load(std::memory_order_acquire) &&
        static_cast<uint32_t>(millis() - snapshot.captured_ms) <= CMD_VEL_TIMEOUT_MS;
}

// 只取 IMU：编码器批次无效/锁存/过期（read_sensor_snapshot 返回 false）时 /imu 仍要发布。
// IMU 只依赖自己的 I2C 读取与时间同步；此时不知道四轮是否静止，ZUPT 输入按“未静止”处理。
// 返回 true 表示 snapshot.imu 可发布；odom/wheel 字段保持零值，调用方不得发布。
bool read_imu_only_snapshot(SensorSnapshot &snapshot)
{
    snapshot = SensorSnapshot{};
    if (!rmw_uros_epoch_synchronized())
        return false;
    sample_imu_into(snapshot, false);
    return snapshot.imu_valid;
}
// SENSOR_SNAPSHOT_END
#endif

#if !defined(FISHBOT_NATIVE_TEST) || !defined(FISHBOT_NATIVE_SNAPSHOT_ONLY)
// ---- /odom、/imu 协方差（现场未标定的经验值，随实测再调）----
// /odom pose 对角线：x,y=(0.05)^2，yaw=(0.2)^2，z/roll/pitch 不可观测填 1e6。
// /odom twist 对角线：vx=(0.02)^2，vy=(0.01)^2(差速车)，wz=(0.3)^2(打滑严重，航向主要靠 IMU)；
//   vz/wx/wy 不可观测填 1e6；四轮静止时 vx/vy/wz 收紧到 1e-6，供 EKF 做零速锁定。
// /imu：不估计姿态 orientation_covariance[0]=-1；gyro 约 (0.02)^2，acc 约 (0.1)^2。
void apply_static_covariances()
{
    for (int i = 0; i < 36; ++i)
    {
        odom_msg.pose.covariance[i] = 0.0;
        odom_msg.twist.covariance[i] = 0.0;
    }
    odom_msg.pose.covariance[0] = 0.05 * 0.05;
    odom_msg.pose.covariance[7] = 0.05 * 0.05;
    odom_msg.pose.covariance[14] = 1e6;
    odom_msg.pose.covariance[21] = 1e6;
    odom_msg.pose.covariance[28] = 1e6;
    odom_msg.pose.covariance[35] = 0.2 * 0.2;
    odom_msg.twist.covariance[0] = 0.02 * 0.02;
    odom_msg.twist.covariance[7] = 0.01 * 0.01;
    odom_msg.twist.covariance[14] = 1e6;
    odom_msg.twist.covariance[21] = 1e6;
    odom_msg.twist.covariance[28] = 1e6;
    odom_msg.twist.covariance[35] = 0.3 * 0.3;
    for (int i = 0; i < 9; ++i)
    {
        imu_msg.orientation_covariance[i] = 0.0;
        imu_msg.angular_velocity_covariance[i] = 0.0;
        imu_msg.linear_acceleration_covariance[i] = 0.0;
    }
    imu_msg.orientation_covariance[0] = -1.0;
    for (int i = 0; i < 9; i += 4) // 对角线 0,4,8
    {
        imu_msg.angular_velocity_covariance[i] = 0.02 * 0.02;
        imu_msg.linear_acceleration_covariance[i] = 0.1 * 0.1;
    }
}

void set_odom_twist_covariance(bool still)
{
    odom_msg.twist.covariance[0] = still ? 1e-6 : 0.02 * 0.02;
    odom_msg.twist.covariance[7] = still ? 1e-6 : 0.01 * 0.01;
    odom_msg.twist.covariance[35] = still ? 1e-6 : 0.3 * 0.3;
}
#endif
