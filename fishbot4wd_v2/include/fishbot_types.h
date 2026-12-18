#ifndef __FISHBOT_TYPES_H__
#define __FISHBOT_TYPES_H__

// 轻量共享类型头（不依赖 Arduino 或 micro-ROS）。
// 注意：下方 SensorSnapshot 依赖 odom_t 与 imu_t，include 本文件（启用 SensorSnapshot）前须先引入 fishbot.h 或 types.inc。

#include <cstdint>

static constexpr uint32_t CMD_VEL_TIMEOUT_MS = 500;

struct MotionCommand {
    float wheel[4] = {0, 0, 0, 0};
    uint32_t received_ms = 0;
    uint32_t epoch = 0;
    bool valid = false;
};

#endif  // __FISHBOT_TYPES_H__

#if (!defined(FISHBOT_NATIVE_TEST) || defined(FISHBOT_NEED_SENSOR_SNAPSHOT)) && !defined(__FISHBOT_SENSOR_SNAPSHOT_DEFINED__)
#define __FISHBOT_SENSOR_SNAPSHOT_DEFINED__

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
