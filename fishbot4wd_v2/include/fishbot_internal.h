#ifndef __FISHBOT_INTERNAL_H__
#define __FISHBOT_INTERNAL_H__

#include "fishbot.h"
#include <atomic>
#include <cstddef>
#include <cstdint>

static constexpr uint32_t CMD_VEL_TIMEOUT_MS = 500;

struct MotionCommand {
    float wheel[4] = {0, 0, 0, 0};
    uint32_t received_ms = 0;
    uint32_t epoch = 0;
    bool valid = false;
};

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

// 硬件与全局对象（fishbot.cpp）
extern PidController pid_controller[4];
extern float live_pid_out_limit;
extern TrustedPcnt encoders[4];
extern CheckedMotor motor;
extern Kinematics kinematics;
extern FishBotConfig config;
extern FishBotDisplay display;
extern float battery_voltage;
extern OneButton button;
extern ImuDriver imu;
extern nav_msgs__msg__Odometry odom_msg;
extern sensor_msgs__msg__Imu imu_msg;

// 速度命令邮箱（control_loop.cpp）
extern std::atomic<uint32_t> motion_command_epoch;
extern portMUX_TYPE motion_command_mux;
extern MotionCommand motion_command;
void invalidate_motion_command();

// 故障管理与时序状态（fault_manager.cpp）
extern fishbot_safety::FaultManager control_faults;
extern std::atomic<bool> motion_allowed;
extern std::atomic<uint32_t> pending_control_faults;
extern fishbot_safety::TimingPolicy encoder_timing_policy;
extern const fishbot_safety::BootPolicy boot_policy;
extern bool have_encoder_baseline;
extern uint32_t last_encoder_sample_us;
extern uint32_t boot_valid_cycles;
extern fishbot_safety::TimingStats timing_stats;
void publish_fault_snapshot();
void publish_timing_snapshot();
void record_control_fault(fishbot_safety::Reason reason, uint8_t wheels);
void print_control_fault_status();
void print_timing_status();

// 传感器快照与协方差（sensor_snapshot.cpp）
extern portMUX_TYPE sensor_snapshot_mux;
extern SensorSnapshot sensor_snapshot;
void update_sensor_snapshot(bool outputs_zero);
bool read_sensor_snapshot(SensorSnapshot &snapshot);
bool read_imu_only_snapshot(SensorSnapshot &snapshot);
void apply_static_covariances();
void set_odom_twist_covariance(bool still);

// PID 参数跨核交接（pid_handoff.cpp）
void stage_pid_configuration();
void apply_pending_pid_configuration();

// 慢速 I/O、按键与 WiFi 状态（slow_io.cpp）
extern std::atomic<fishbot_wifi_status_t> wifi_status;
void WiFiEventCB(WiFiEvent_t event, WiFiEventInfo_t info);
void longPressClick();
void doubleClick();
void oneClick();
void service_slow_io();

// 串口命令处理（fishbot.cpp）
void deal_command(char key[32], char value[32]);

#endif // __FISHBOT_INTERNAL_H__
