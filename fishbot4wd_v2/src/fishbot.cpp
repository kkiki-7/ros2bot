/**
 * @file fishbot.cpp
 * @author fishros (fishros@foxmail.com)
 * @brief 核心文件，硬件控制以及通讯控制
 * @version V1.0.0
 * @date 2023-01-04
 *
 * @copyright Copyright (c) fishros.com & fishros.org.cn 2023
 *
 */
#include "fishbot.h"
#include <cmath>
#include "turn_feedforward.h"
#include <cstring>
#include <atomic>
#include <std_msgs/msg/float32_multi_array.h>

/*==================MicroROS消息============================*/
geometry_msgs__msg__Twist twist_msg; // 机器人的速度控制指令
nav_msgs__msg__Odometry odom_msg;
static rcl_publisher_t wheel_speed_pub;
static std_msgs__msg__Float32MultiArray wheel_speed_msg;
static float wheel_speed_data[4];    // 机器人的里程计信息
sensor_msgs__msg__Imu imu_msg;
char odom_frame_id[16];                                     // 用于存储机器人里程计信息中的坐标系名称
fishbot_interfaces__srv__FishBotConfig_Response config_res; // 机器人的配置信息
fishbot_interfaces__srv__FishBotConfig_Request config_req;  // 请求机器人的配置信息
static micro_ros_utilities_memory_conf_t conf = {0};        // 配置 Micro-ROS 库中的静态的内存管理器
// CONFIG_MESSAGE_BUFFERS_BEGIN
static constexpr size_t keyvalue_capacity = 100; // 单个配置字符串最大有效字节数
static char config_string_buffers[4][keyvalue_capacity + 1] = {};

static void init_config_service_strings()
{
    std::memset(config_string_buffers, 0, sizeof(config_string_buffers));
    config_req.key = {config_string_buffers[0], 0, sizeof(config_string_buffers[0])};
    config_req.value = {config_string_buffers[1], 0, sizeof(config_string_buffers[1])};
    config_res.key = {config_string_buffers[2], 0, sizeof(config_string_buffers[2])};
    config_res.value = {config_string_buffers[3], 0, sizeof(config_string_buffers[3])};
}
// CONFIG_MESSAGE_BUFFERS_END

/*==================MicroROS订阅发布者服务========================*/
rcl_publisher_t odom_publisher;      // 用于发布机器人的里程计信息（Odom）
rcl_publisher_t imu_publisher;       // 用于发布机器人的IMU信息（Imu）
rcl_subscription_t twist_subscriber; // 用于订阅机器人的速度控制指令（Twist）
rcl_service_t config_service;        // 用于提供机器人的配置信息
rcl_wait_set_t wait_set;             // 用于管理一组等待中的事件，例如发布者、订阅者、服务等

/*==================MicroROS相关执行器&节点===================*/
rclc_executor_t executor;  // 用于在单个线程中处理多个 ROS 2 资源的回调函数。
rclc_support_t support;    // 用于在 ROS 2 上下文中初始化和配置执行器、节点等资源
rcl_allocator_t allocator; // 用于在 ROS 2 节点中分配和释放内存
rcl_node_t node;           // 代表一个 ROS 2 系统中的节点，用于与其他节点通信
rcl_timer_t timer;         // 用于在指定的时间间隔内执行回调函数
static bool support_initialized = false;
static uint8_t session_check_failures = 0;

// Transport and motor control run on different cores. Keep one coherent
// command snapshot; the motor task independently enforces the timeout even
// when WiFi, executor, or the host stops making progress.
static constexpr uint32_t CMD_VEL_TIMEOUT_MS = 500;
static_assert(ATOMIC_INT_LOCK_FREE == 2, "Control invalidation requires lock-free atomics");
static std::atomic<uint32_t> motion_command_epoch{0};
static portMUX_TYPE motion_command_mux = portMUX_INITIALIZER_UNLOCKED;
static struct MotionCommand {
    float wheel[4] = {0, 0, 0, 0};
    uint32_t received_ms = 0;
    uint32_t epoch = 0;
    bool valid = false;
} motion_command;

static void invalidate_motion_command()
{
    // Also usable on the control fault path while the other core holds the
    // mailbox lock. A callback that started before this invalidation stays old.
    motion_command_epoch.fetch_add(1, std::memory_order_acq_rel);
}

// 初始化失败必须中止本轮，不能用只记录错误的 RCSOFTCHECK 冒充连接成功。
#define TRANSPORT_INIT_CHECK(fn)                                                \
    do {                                                                      \
        rcl_ret_t rc = (fn);                                                   \
        if (rc != RCL_RET_OK) {                                                \
            fishlog_debug("ros2", "transport init failed line=%d rc=%d",       \
                          __LINE__, (int)rc);                                  \
            rcl_reset_error();                                                \
            return false;                                                     \
        }                                                                     \
    } while (0)
enum states
{
    WAITING_AGENT,
    AGENT_AVAILABLE,
    AGENT_CONNECTED,
    AGENT_DISCONNECTED
} state;                           // 定义了一个枚举类型 states，用于表示机器人当前的状态
static std::atomic<fishbot_wifi_status_t> wifi_status{FISHBOT_WIFI_STATUS_WAIT_CONNECT};
static std::atomic<int> wifi_disconnect_reason{0};

/*========================FishBot控制相关====================*/
// Stream *microros_serial;         // Serial 模式下microros使用的串口指针
PidController pid_controller[4]; // PID 控制器数组，用于控制机器人的左右两个电机。
static float live_pid_out_limit = 100.0f; // 控制任务当前生效的 pid_outlimit，供前馈后钳位（仅控制任务读写）
TrustedPcnt encoders[4];         // 可信累计计数后端（见 pcnt_accumulator.h 的判据与推导）。
CheckedMotor motor;            // Same synchronous MCPWM operations, now with checked results.
Kinematics kinematics;           // 计算机器人的运动学模型
FishBotConfig config;            // 存储机器人的各种配置信息，例如电机功率、PID 参数等
FishBotDisplay display;          // 用于显示机器人的状态信息，例如电池电量、运动状态等
float battery_voltage;           // 存储机器人的电池电压
OneButton button(0, true);       // 单按钮（Button）对象，用于检测机器人上的一个按钮是否被按下
MPU6050 mpu(Wire);               // 初始化MPU6050对象
ImuDriver imu(mpu);              // 初始化Imu对象
imu_t imu_data;                  // IMU 数据对象

// FAULT_MANAGEMENT_BEGIN
using fishbot_safety::Reason;
using fishbot_safety::Phase;
static fishbot_safety::FaultManager control_faults;
static std::atomic<bool> motion_allowed{false};
static std::atomic<uint32_t> pending_control_faults{0};
static portMUX_TYPE fault_status_mux = portMUX_INITIALIZER_UNLOCKED;
static fishbot_safety::FaultStatus fault_status_snapshot{};
static uint32_t fault_status_captured_ms = 0;
// 方案 B：编码器后端为 TrustedPcnt（有推导依据的可信累计），时序策略来自 control_timing.h
// 的具名常量（依据控制任务 10 ms 绝对节拍）。仍然没有任何 config/串口/ROS 入口可以改写这些前提。
static fishbot_safety::TimingPolicy encoder_timing_policy = fishbot_safety::production_timing_policy();
static const fishbot_safety::BootPolicy boot_policy = fishbot_safety::production_boot_policy();
static bool have_encoder_baseline = false;
static uint32_t last_encoder_sample_us = 0;
// 开机放行计数：BOOT_LOCKED 期间连续“完整有效批次”数。任何故障/无效批次都会清零（见 record_control_fault）。
static uint32_t boot_valid_cycles = 0;
// 实测时序统计：控制任务唯一写入，串口 `$command=read_timing` 通过 try-lock 取快照（只读）。
static fishbot_safety::TimingStats timing_stats;
static portMUX_TYPE timing_status_mux = portMUX_INITIALIZER_UNLOCKED;
static fishbot_safety::TimingStats timing_stats_snapshot{};
static uint32_t timing_stats_captured_ms = 0;

static void publish_fault_snapshot()
{
    motion_allowed.store(control_faults.accepts_command(), std::memory_order_release);
    if (!portTRY_ENTER_CRITICAL(&fault_status_mux, portMUX_TRY_LOCK)) return;
    fault_status_snapshot = control_faults.status();
    fault_status_captured_ms = millis();
    portEXIT_CRITICAL(&fault_status_mux);
}

static void publish_timing_snapshot()
{
    if (!portTRY_ENTER_CRITICAL(&timing_status_mux, portMUX_TRY_LOCK)) return; // 锁忙则丢弃，控制周期不等待
    timing_stats_snapshot = timing_stats;
    timing_stats_captured_ms = millis();
    portEXIT_CRITICAL(&timing_status_mux);
}

static void record_control_fault(Reason reason, uint8_t wheels)
{
    boot_valid_cycles = 0; // 任何故障/停止原因都让开机放行重新计数
    control_faults.report(reason, wheels, millis());
    if (fishbot_safety::serious(reason))
    {
        motion_allowed.store(false, std::memory_order_release);
        invalidate_motion_command();
    }
    publish_fault_snapshot();
}

void notify_control_deadline()
{
    pending_control_faults.fetch_or(fishbot_safety::reason_bit(Reason::DEADLINE), std::memory_order_release);
}

void notify_control_startup_failure()
{
    pending_control_faults.fetch_or(fishbot_safety::reason_bit(Reason::INIT), std::memory_order_release);
}

void process_control_safety_events()
{
    const uint32_t events = pending_control_faults.exchange(0, std::memory_order_acq_rel);
    for (size_t i = 0; i < fishbot_safety::reason_count; ++i)
        if (events & (uint32_t{1} << i)) record_control_fault(static_cast<Reason>(i), 0x0f);
    if (control_faults.expire_pending_rearm(millis()))
    {
        motion_allowed.store(false, std::memory_order_release);
        invalidate_motion_command();
    }
    publish_fault_snapshot();
}

static void print_control_fault_status()
{
    fishbot_safety::FaultStatus snapshot{}; uint32_t captured = 0;
    if (!portTRY_ENTER_CRITICAL(&fault_status_mux, portMUX_TRY_LOCK))
    {
        Serial.println("$fault=unavailable"); return;
    }
    snapshot = fault_status_snapshot; captured = fault_status_captured_ms;
    portEXIT_CRITICAL(&fault_status_mux);
    Serial.printf("$fault=phase:%u,reasons:%lu,generation:%lu,observations:%lu,first_ms:%lu,last_ms:%lu,age_ms:%lu\n",
        static_cast<unsigned>(snapshot.phase), static_cast<unsigned long>(snapshot.reasons),
        static_cast<unsigned long>(snapshot.generation), static_cast<unsigned long>(snapshot.observations),
        static_cast<unsigned long>(snapshot.first_ms), static_cast<unsigned long>(snapshot.last_ms),
        static_cast<unsigned long>(millis() - captured));
    for (size_t i = 0; i < fishbot_safety::reason_count; ++i)
        if (snapshot.counts[i]) Serial.printf("$fault_source=%u,wheels:%u,count:%lu,first_ms:%lu\n",
            static_cast<unsigned>(i), static_cast<unsigned>(snapshot.wheel_masks[i]),
            static_cast<unsigned long>(snapshot.counts[i]), static_cast<unsigned long>(snapshot.first_reason_ms[i]));
}

__attribute__((unused)) static void print_timing_status() // 仅 deal_command 调用；原生测试桩可能不引用
{
    fishbot_safety::TimingStats t{}; uint32_t captured = 0;
    if (!portTRY_ENTER_CRITICAL(&timing_status_mux, portMUX_TRY_LOCK))
    {
        Serial.println("$timing=unavailable"); return;
    }
    t = timing_stats_snapshot; captured = timing_stats_captured_ms;
    portEXIT_CRITICAL(&timing_status_mux);
    // dt = 相邻两批编码器读取完成时刻之差；span = 一批四路读取的总跨度（即实测 skew）。
    Serial.printf("$timing=samples:%lu,dt_min_us:%lu,dt_max_us:%lu,dt_avg_us:%lu,dt_last_us:%lu,span_max_us:%lu,"
        "order_err:%lu,below_min:%lu,above_max:%lu,policy_min_us:%lu,policy_max_us:%lu,policy_skew_us:%lu,age_ms:%lu\n",
        static_cast<unsigned long>(t.samples), static_cast<unsigned long>(t.min_dt_us),
        static_cast<unsigned long>(t.max_dt_us), static_cast<unsigned long>(t.average_dt_us()),
        static_cast<unsigned long>(t.last_dt_us), static_cast<unsigned long>(t.max_span_us),
        static_cast<unsigned long>(t.order_errors), static_cast<unsigned long>(t.below_min),
        static_cast<unsigned long>(t.above_max), static_cast<unsigned long>(encoder_timing_policy.min_dt_us),
        static_cast<unsigned long>(encoder_timing_policy.max_dt_us), static_cast<unsigned long>(encoder_timing_policy.max_skew_us),
        static_cast<unsigned long>(millis() - captured));
}
// FAULT_MANAGEMENT_END

// SENSOR_SNAPSHOT_BEGIN
// Control owns kinematics; transport owns Wire/IMU/display after setup.
// Only fixed-size odom/wheel data crosses cores. No rmw context access here.
static portMUX_TYPE sensor_snapshot_mux = portMUX_INITIALIZER_UNLOCKED;
static struct SensorSnapshot {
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
} sensor_snapshot{};

static void update_sensor_snapshot(bool outputs_zero)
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

static bool read_sensor_snapshot(SensorSnapshot &snapshot)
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
__attribute__((unused)) static bool read_imu_only_snapshot(SensorSnapshot &snapshot) // 仅发布回调使用；快照单测桩不引用
{
    snapshot = SensorSnapshot{};
    if (!rmw_uros_epoch_synchronized())
        return false;
    sample_imu_into(snapshot, false);
    return snapshot.imu_valid;
}
// SENSOR_SNAPSHOT_END

// ---- /odom、/imu 协方差（现场未标定的经验值，随实测再调）----
// /odom pose 对角线：x,y=(0.05)^2，yaw=(0.2)^2，z/roll/pitch 不可观测填 1e6。
// /odom twist 对角线：vx=(0.02)^2，vy=(0.01)^2(差速车)，wz=(0.3)^2(打滑严重，航向主要靠 IMU)；
//   vz/wx/wy 不可观测填 1e6；四轮静止时 vx/vy/wz 收紧到 1e-6，供 EKF 做零速锁定。
// /imu：不估计姿态 orientation_covariance[0]=-1；gyro 约 (0.02)^2，acc 约 (0.1)^2。
static void apply_static_covariances()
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

static void set_odom_twist_covariance(bool still)
{
    odom_msg.twist.covariance[0] = still ? 1e-6 : 0.02 * 0.02;
    odom_msg.twist.covariance[7] = still ? 1e-6 : 0.01 * 0.01;
    odom_msg.twist.covariance[35] = still ? 1e-6 : 0.3 * 0.3;
}

// 串口输出 IMU 识别结果与零偏（setup 与 read_config 时调用，只读）。
static void log_imu_status()
{
    Serial.printf("\n$imu=%s,addr=0x%02X,who(6A/6B/68)=%d/%d/%d,status=%s,enabled=%d\n",
                  imu.chipName(), imu.address(), imu.who6a(), imu.who6b(), imu.who68(),
                  imu.initError(), imu.isEnable() ? 1 : 0);
    if (imu.isEnable() && imu.bias().calibrated())
        Serial.printf("$imu_gyro_bias=%.5f,%.5f,%.5f rad/s,calib_std=%.5f,zupt_updates=%lu\n",
                      imu.bias().bias()[0], imu.bias().bias()[1], imu.bias().bias()[2],
                      imu.bias().last_calib_std(), static_cast<unsigned long>(imu.bias().zupt_updates()));
}

// PID_CONFIGURATION_HANDOFF_BEGIN
// Only the control task may mutate live PID controllers after setup. Transport
// reads NVS outside the lock, then publishes one complete, latest-wins snapshot.
static portMUX_TYPE pid_configuration_mux = portMUX_INITIALIZER_UNLOCKED;
static struct PendingPidConfiguration {
    float kp, ki, kd, out_limit;
    bool pending;
} pending_pid_configuration{};

static void stage_pid_configuration()
{
    const PendingPidConfiguration next = {
        config.kinematics_pid_kp(), config.kinematics_pid_ki(),
        config.kinematics_pid_kd(), config.kinematics_pid_out_limit(), true};
    portENTER_CRITICAL(&pid_configuration_mux);
    pending_pid_configuration = next;
    portEXIT_CRITICAL(&pid_configuration_mux);
}

static void apply_pending_pid_configuration()
{
    PendingPidConfiguration next;
    if (!portTRY_ENTER_CRITICAL(&pid_configuration_mux, portMUX_TRY_LOCK))
        return; // Keep the last applied configuration; retry next cycle.
    next = pending_pid_configuration;
    pending_pid_configuration.pending = false;
    portEXIT_CRITICAL(&pid_configuration_mux);
    if (!next.pending)
        return;
    if (!std::isfinite(next.kp) || !std::isfinite(next.ki) || !std::isfinite(next.kd) ||
        !std::isfinite(next.out_limit) || next.out_limit <= 0.0f || next.out_limit > 100.0f)
        return; // Defensive handoff validation; retain the last valid PID set.
    // Apply all four before this cycle computes any wheel output. No NVS, I/O
    // or live PID computation runs in the cross-core critical section.
    for (size_t i = 0; i < 4; ++i)
    {
        pid_controller[i].update_pid(next.kp, next.ki, next.kd);
        pid_controller[i].out_limit(-next.out_limit, next.out_limit);
        live_pid_out_limit = next.out_limit;
    }
}
// PID_CONFIGURATION_HANDOFF_END

// WiFiEventCB 的回调函数,捕获 ESP32 系统中的 WiFi 事件
// WiFiEvent_t event 是一个 WiFi 事件类型的变量，用于存储捕获到的 WiFi 事件。
void WiFiEventCB(WiFiEvent_t event, WiFiEventInfo_t info)
{
    // ESP event task must not mutate Arduino Strings owned by transport.
    switch (event)
    {
        // 断开连接原因提示
    case SYSTEM_EVENT_STA_DISCONNECTED:
        wifi_disconnect_reason.store(info.wifi_sta_disconnected.reason, std::memory_order_relaxed);
        if (info.wifi_sta_disconnected.reason == 15)
        {
            wifi_status = FISHBOT_WIFI_STATUS_PASD_ERROR;
        }
        else if (info.wifi_sta_disconnected.reason == 201)
        {
            wifi_status = FISHBOT_WIFI_STATUS_NO_FOUND;
        }
        else
        {
            wifi_status = FISHBOT_WIFI_STATUS_UNKNOW;
        }
        break;

    // 处理当 ESP32 成功连接到 WiFi 并获取到 IP 地址时的情况
    case SYSTEM_EVENT_STA_GOT_IP:
        // 更新机器人的 IP 地址信息
        wifi_status = FISHBOT_WIFI_STATUS_GOT_IP;
        break;
    // 处理当 ESP32 失去 WiFi 连接时的情况
    case SYSTEM_EVENT_STA_LOST_IP:
        // 调用 display.updateWIFIIp 函数，显示 "wait connect!"
        wifi_status = FISHBOT_WIFI_STATUS_WAIT_CONNECT;
        break;
    };
}

void longPressClick()
{
    fishlog_debug("key", "longPressClick() detected.");
    if (config.motion_mode() == CONFIG_MOTION_MODE_MECANUM)
    {
        config.config("motion", CONFIG_MOTION_MODE_DIFFERENTIAL);
    }
    else
    {
        config.config("motion", CONFIG_MOTION_MODE_MECANUM);
    }
    esp_restart();
}

// 用于处理机器人上的按钮双击事件
void doubleClick()
{
    fishlog_debug("key", "doubleClick() detected.");
    // 用于判断当前 Micro-ROS 传输模式是否为 WiFi UDP 客户端模式
    if (config.microros_transport_mode() == CONFIG_TRANSPORT_MODE_WIFI_UDP_CLIENT)
    {
        // 当前 Micro-ROS 传输模式为 WiFi UDP 客户端模式，函数将会将传输模式改为串口模式
        config.config("microros_mode", "serial");
    }
    else
    {
        // 函数将会将传输模式改为 WiFi UDP 客户端模式
        config.config("microros_mode", "udp_client");
    }
    // 用于重新启动 ESP32 系统。
    esp_restart();
}

void oneClick()
{
    static uint8_t display_mode = 0;
    display.updateDisplayMode(display_mode++);
}

/**
 * @brief 【上电初始化】把用到的硬件全部初始化好，只执行一次
 *        顺序：串口 → 配置 → OLED → 按键 → IMU → 电机/编码器 → PID → 运动学 → 电池
 */
bool setup_fishbot()
{
    // 1.初始化
    Serial.begin(115200);
    fishlog_set_target(Serial);
    config.init(CONFIG_NAME_NAMESPACE);
    Serial.println(FIRST_START_TIP);
    Serial.println(config.config_str());
    // 初始化LED
    pinMode(48, OUTPUT);  // GPIO48 = 板载 LED，用于心跳闪烁
    // 初始化显示
    display.updateVersionCode(VERSION_CODE);
    display.init();
    display.updateTransMode(config.microros_transport_mode());
    display.updateBaudRate(config.serial_baudrate());
    display.updateStartupInfo();
    display.updateMotionMode(config.motion_mode());
    // 初始化按键
    button.attachDoubleClick(doubleClick);
    button.attachClick(oneClick);
    button.attachLongPressStop(longPressClick);
    // IMU 初始化放在电机/编码器就绪且输出确认为 0 之后（见本函数末尾），
    // 因为 LSM6DS3 的静止标定最长阻塞约 7.5 s，期间电机 IN 引脚不能处于未配置状态。
    // 2.设置IO 电机&编码器
    const uint8_t motor_pins[4][2] = {{5, 4}, {15, 16}, {3, 8}, {46, 9}};
    const uint8_t encoder_pins[4][2] = {{6, 7}, {18, 17}, {20, 19}, {11, 10}};
    uint8_t failed = 0;
    for (size_t i = 0; i < 4; ++i)
        if (!motor.attachMotor(i, motor_pins[i][0], motor_pins[i][1])) failed |= uint8_t{1} << i;
    for (size_t i = 0; i < 4; ++i)
        if (!encoders[i].init(i, encoder_pins[i][0], encoder_pins[i][1])) failed |= uint8_t{1} << i;
    // 明确把四路输出写 0，并检查返回值；任何一路失败都按初始化故障处理。
    for (size_t i = 0; i < 4; ++i)
        if (!motor.updateMotorSpeed(static_cast<int8_t>(i), 0)) failed |= uint8_t{1} << i;
    if (failed)
    {
        record_control_fault(Reason::INIT, failed);
        stop_fishbot_motion();
        return false;
    }
    // 3.设置PID
    for (int i = 0; i < 4; i++)
    {
        pid_controller[i].update_target(0.0);
        pid_controller[i].update_pid(config.kinematics_pid_kp(), config.kinematics_pid_ki(), config.kinematics_pid_kd());
        pid_controller[i].out_limit(-config.kinematics_pid_out_limit(), config.kinematics_pid_out_limit());
        live_pid_out_limit = config.kinematics_pid_out_limit();
        kinematics.set_motor_param(i, (config.motion_mode() == CONFIG_MOTION_MODE_MECANUM ? config.motor_param_mspeed_factor() : config.motor_param_dspeed_factor()) * 1000);
    }
    // 4.设置运动学参数
    kinematics.set_kinematic_calib(config.kinematics_calib_mx(), config.kinematics_calib_dx(), config.kinematics_calib_myaw(), config.kinematics_calib_dyaw());
    kinematics.set_motion_model(config.motion_mode() == CONFIG_MOTION_MODE_MECANUM ? MOTION_OMNIDIRECTIONAL : MOTION_DIFFERENTIAL_DRIVE);
    kinematics.set_kinematic_param(config.kinematics_wheel_distance());  // 差速轮距 L（实测 170mm），影响角速度计算
    kinematics.set_kinematic_param(config.kinematics_wheel_distance_a(), config.kinematics_wheel_distance_b());
    // 5.设置电压测量引脚
    pinMode(14, INPUT);  // GPIO14 = 电池电压分压采样引脚
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);
    battery_voltage = 5.02 * ((float)analogReadMilliVolts(14) * 1e-3);
    // 6.初始化IMU：电机输出已为 0。I2C：SDA=GPIO12, SCL=GPIO13，OLED 已在前面 display.init()
    //   里先做过 Wire.begin(12,13,400k)，这里复用同一总线。按 WHO_AM_I 自动识别
    //   LSM6DS3TR-C / LSM6DS3 / MPU6050；LSM6DS3 系列静止采集约 2 s 估计陀螺零偏，期间请勿碰车。
    imu.begin(12, 13);
    log_imu_status();
    display.updateImuInfo(imu.chipShortName());
    return true;
}

static void deal_command(char key[32], char value[32])
{
    // 检查传入的 "key" 是否为 "command"
    if (strcmp(key, "command") == 0)
    {
        // 检查 "value" 是否为 "restart"
        if (strcmp(value, "restart") == 0)
        {
            // 通过调用 "esp_restart" 函数来重新启动 ESP8266
            esp_restart();
        }
        // 检查 "value" 是否 "read_config"
        else if (strcmp(value, "read_config") == 0)
        {
            // 调用 "config.config_str()" 函数来获取当前配置，并通过串口输出到终端
            // "config.config_str()" 函数的作用是将当前配置转化为一个字符串类型，以便于输出或存储
            Serial.print(config.config_str());
            log_imu_status();
        }
        else if (strcmp(value, "read_fault") == 0)
        {
            print_control_fault_status(); // Read-only, cannot rearm or clear anything.
        }
        else if (strcmp(value, "read_timing") == 0)
        {
            print_timing_status(); // 只读：实测 dt/skew 统计，不能改策略、不能解锁。
        }
        return;
    }
    // 传入的命令不是 "restart" 或 "read_config"
    else
    {
        // 创建两个 String 对象 "recv_key" 和 "recv_value"
        // 并将传入的 "key" 和 "value" 分别作为参数来初始化这两个对象。
        String recv_key(key);
        String recv_value(value);
        if (!config.valid_config_value(recv_key, recv_value))
        {
            Serial.print("$result=error value\n");
            return;
        }
        // 调用 "config.config" 方法，将 "recv_key" 和 "recv_value" 作为参数传递给它，将它们存储到当前配置中
        if (!config.config(recv_key, recv_value))
        {
            Serial.print("$result=error save\n");
            return;
        }
        if (recv_key.startsWith("pid_"))
            stage_pid_configuration();
        Serial.print("$result=ok\n");
    }
}

// 用于设置小鱼机器人传输模式，并返回设置是否成功的状态
/**
 * @brief 【选择通信方式】WiFi-UDP 还是 串口，并调用对应的初始化
 */
bool setup_fishbot_transport()
{
    bool setup_success = false;
    // 函数检查配置中的传输模式是否为 "CONFIG_TRANSPORT_MODE_WIFI_UDP_CLIENT"
    if (config.microros_transport_mode() == CONFIG_TRANSPORT_MODE_WIFI_UDP_CLIENT)
    {
        // 将日志输出目标设置为串口，并注册一个回调函数 "WiFiEventCB"，以便在 WiFi 连接状态发生变化时进行处理。
        fishlog_set_target(Serial);
        WiFi.onEvent(WiFiEventCB);
        // WiFiEvent_t::ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
        // 启动 UDP 客户端传输模式，并更新显示器的传输模式为 "udp_client"
        setup_success = microros_setup_transport_udp_client_();
        display.updateTransMode("udp_client");
    }
    // 检查配置中的传输模式是否为 "CONFIG_TRANSPORT_MODE_SERIAL
    else if (config.microros_transport_mode() == CONFIG_TRANSPORT_MODE_SERIAL)
    {
        // 将日志输出目标设置为蓝牙串口
        fishlog_set_target_null(); // 不输出日志
        setup_success = microros_setup_transport_serial_(Serial);
        display.updateTransMode("serial");
    }
    return setup_success;
}

// 用于创建 FishBot 的通信节点和相关通信组件的函数。
/**
 * @brief 【建 ROS 实体】和 agent 建立会话后，创建 node / 发布者 / 订阅者 / 服务 / 定时器 / executor
 */
bool create_fishbot_transport()
{
    support = {};
    node = rcl_get_zero_initialized_node();
    odom_publisher = rcl_get_zero_initialized_publisher();
    imu_publisher = rcl_get_zero_initialized_publisher();
    wheel_speed_pub = rcl_get_zero_initialized_publisher();
    twist_subscriber = rcl_get_zero_initialized_subscription();
    config_service = rcl_get_zero_initialized_service();
    timer = rcl_get_zero_initialized_timer();
    executor = rclc_executor_get_zero_initialized_executor();
    // 获取配置文件中定义的 ROS 2 节点名称、命名空间、扭矩和里程计主题名称、里程计帧 ID 等信息
    String nodename = config.ros2_nodename();
    String ros2namespace = config.ros2_namespace();
    String twist_topic = config.ros2_twist_topic_name();
    String odom_topic = config.ros2_odom_topic_name();
    String odom_frameid_str = config.ros2_odom_frameid(); // 存储里程计帧 ID
    String odom_child_frameid_str = config.ros2_odom_child_frameid();
    // 使用 micro_ros_string_utilities_set 函数设置到 odom_msg.header.frame_id 中
    odom_msg.header.frame_id = micro_ros_string_utilities_set(odom_msg.header.frame_id, odom_frameid_str.c_str());
    odom_msg.child_frame_id = micro_ros_string_utilities_set(odom_msg.child_frame_id, odom_child_frameid_str.c_str());
    imu_msg.header.frame_id = micro_ros_string_utilities_set(imu_msg.header.frame_id, "imu");
    apply_static_covariances();
    const unsigned int timer_timeout = config.odom_publish_period();
    delay(500);
    // 默认的内存分配器 allocator
    allocator = rcl_get_default_allocator();
    // 初始化失败立即返回，由状态机清理已经创建的资源后重试。
    // 调用 rclc_support_init 函数初始化 ROS 2 运行时的支持库，传入 allocator
    TRANSPORT_INIT_CHECK(rclc_support_init(&support, 0, NULL, &allocator));
    support_initialized = true;
    // 调用 rclc_node_init_default 函数初始化 ROS 2 节点，传入节点名称、命名空间和支持库
    TRANSPORT_INIT_CHECK(rclc_node_init_default(&node, nodename.c_str(), ros2namespace.c_str(), &support));
    // 调用 rclc_publisher_init_best_effort 函数初始化 ROS 2 发布者，传入节点、消息类型和主题名称。
    TRANSPORT_INIT_CHECK(rclc_publisher_init_best_effort(
        &odom_publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
        odom_topic.c_str()));
    TRANSPORT_INIT_CHECK(rclc_publisher_init_best_effort(
        &imu_publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
        "imu"));
    // 调用 rclc_subscription_init_best_effort 函数初始化 ROS 2 订阅者，传入节点、消息类型和主题名称。
    TRANSPORT_INIT_CHECK(rclc_publisher_init_best_effort(
        &wheel_speed_pub,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
        "wheel_speeds"));
    TRANSPORT_INIT_CHECK(rclc_subscription_init_best_effort(
        &twist_subscriber,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        twist_topic.c_str()));
    // 调用 rclc_service_init_default 函数初始化 ROS 2 服务，传入节点、服务类型和服务名称
    TRANSPORT_INIT_CHECK(rclc_service_init_default(
        &config_service,
        &node,
        ROSIDL_GET_SRV_TYPE_SUPPORT(fishbot_interfaces, srv, FishBotConfig),
        "/fishbot_config"));
    // 调用 rclc_timer_init_default 函数初始化 ROS 2 定时器，传入支持库、定时器周期和回调函数
    TRANSPORT_INIT_CHECK(rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(timer_timeout), callback_sensor_publisher_timer_));
    // 调用 rclc_executor_init 函数初始化 ROS 2 执行器，传入支持库、执行器线程数和内存分配器
    wheel_speed_msg.data.data = wheel_speed_data;
    wheel_speed_msg.data.size = 4;
    wheel_speed_msg.data.capacity = 4;
    TRANSPORT_INIT_CHECK(rclc_executor_init(&executor, &support.context, 3, &allocator));
    // 调用 rclc_executor_add_subscription 函数将订阅者添加到执行器中，传入执行器、订阅者、消息和回调函数。
    TRANSPORT_INIT_CHECK(rclc_executor_add_subscription(&executor, &twist_subscriber, &twist_msg, &callback_twist_subscription_, ON_NEW_DATA));
    // 调用 rclc_executor_add_timer 函数将定时器添加到执行器中，传入执行器和定时器。
    TRANSPORT_INIT_CHECK(rclc_executor_add_timer(&executor, &timer));
    // 调用 rclc_executor_add_service 函数添加一个服务（Service）的操作
    TRANSPORT_INIT_CHECK(rclc_executor_add_service(&executor, &config_service, &config_req, &config_res, callback_config_service_));
    session_check_failures = 0;
    fishlog_debug("ros2", "transport ready heap=%u", ESP.getFreeHeap());
    return true;
}

// 用于销毁 ROS 2 节点中的一些资源
/**
 * @brief 【销毁 ROS 实体】断线时清理，避免下次创建时资源泄漏
 */
bool destory_fishbot_transport()
{
    // agent 已离线时，不等待远端确认；先释放 executor 的 wait set。
    if (rcl_context_is_valid(&support.context))
    {
        rmw_context_t *context = rcl_context_get_rmw_context(&support.context);
        if (context != NULL)
            (void)rmw_uros_set_context_entity_destroy_session_timeout(context, 0);
    }
    RCSOFTCHECK(rclc_executor_fini(&executor));
    if (timer.impl != NULL) RCSOFTCHECK(rcl_timer_fini(&timer));
    if (config_service.impl != NULL) RCSOFTCHECK(rcl_service_fini(&config_service, &node));
    if (twist_subscriber.impl != NULL) RCSOFTCHECK(rcl_subscription_fini(&twist_subscriber, &node));
    if (wheel_speed_pub.impl != NULL) RCSOFTCHECK(rcl_publisher_fini(&wheel_speed_pub, &node));
    if (imu_publisher.impl != NULL) RCSOFTCHECK(rcl_publisher_fini(&imu_publisher, &node));
    if (odom_publisher.impl != NULL) RCSOFTCHECK(rcl_publisher_fini(&odom_publisher, &node));
    if (node.impl != NULL) RCSOFTCHECK(rcl_node_fini(&node));
    if (support_initialized)
    {
        RCSOFTCHECK(rclc_support_fini(&support));
        support_initialized = false;
    }
    else if (support.context.impl != NULL)
    {
        // support 初始化中途失败时，clock 尚未创建，单独释放 context。
        if (rcl_context_is_valid(&support.context)) RCSOFTCHECK(rcl_shutdown(&support.context));
        RCSOFTCHECK(rcl_context_fini(&support.context));
    }
    rcl_reset_error();
    fishlog_debug("ros2", "transport cleared heap=%u", ESP.getFreeHeap());
    return true;
}

/**
 * @brief 【主控制循环】约 100Hz：读编码器 → 算里程计 → PID → 输出 PWM
 */
void stop_fishbot_motion()
{
    // Called by the control task only, after motor setup has returned success.
    invalidate_motion_command();
    uint8_t failed = 0;
    for (size_t i = 0; i < 4; ++i)
    {
        pid_controller[i].reset();
        pid_controller[i].update_target(0.0f);
        if (!motor.updateMotorSpeed(i, 0)) failed |= uint8_t{1} << i;
    }
    if (failed) record_control_fault(Reason::DRIVER_WRITE, failed);
    publish_fault_snapshot(); // A zero write is never described as power isolation.
}

// A complete batch is the seam for offline fault injection; the real entry
// below obtains its batch from the TrustedPcnt backend.
static void run_control_cycle(const fishbot_safety::EncoderBatch &batch)
{
    process_control_safety_events();
    apply_pending_pid_configuration();
    static float out_motor_speed[4];
    static uint8_t index = 0;
    // 上一次写出的输出可能非零（进入写输出循环时置位；经 stop_fishbot_motion 确认归零后清除）。初值保守为 true。
    static bool outputs_possibly_nonzero = true;
    // 实测 dt/skew 统计（只读诊断，不参与判定；判定在 validate_batch）。
    timing_stats.add(batch.started_us, batch.finished_us, encoder_timing_policy);
    publish_timing_snapshot();
    // 零输出下的测量快照：本拍批次已通过全部校验且四轮写零成功时，/odom 照常交给通信核。
    // 已锁存（FAULT_LATCHED/REARM_*）时不发布：锁存原因可能正是计数器/里程计不可信，宁可无数据也不发错数据。
    auto publish_stationary = [&]() { if (!control_faults.latched()) update_sensor_snapshot(true); };
    // 空闲（无有效命令且输出已确认归零）时只重申四轮写零并复位 PID，不作废 epoch：
    // epoch 每拍自增会让通信核在取样 IMU 的间隙里反复使 /odom 快照二次校验失败，白白丢帧。
    // 写零失败仍按 DRIVER_WRITE 锁存并走完整停车。
    auto reassert_zero = [&]()
    {
        uint8_t failed = 0;
        for (size_t i = 0; i < 4; ++i)
        {
            pid_controller[i].reset();
            pid_controller[i].update_target(0.0f);
            if (!motor.updateMotorSpeed(i, 0)) failed |= uint8_t{1} << i;
        }
        if (failed)
        {
            record_control_fault(Reason::DRIVER_WRITE, failed);
            stop_fishbot_motion();
        }
    };
    const auto validation = fishbot_safety::validate_batch(batch, last_encoder_sample_us,
        have_encoder_baseline, micros(), encoder_timing_policy);
    if (!validation.valid())
    {
        for (size_t i = 0; i < fishbot_safety::reason_count; ++i)
            if (validation.reasons & (uint32_t{1} << i))
                record_control_fault(static_cast<Reason>(i), validation.wheel_masks[i]);
        have_encoder_baseline = false;
        boot_valid_cycles = 0;
        stop_fishbot_motion();
        return; // No partial group may reach Kinematics or any PID.
    }
    if (!have_encoder_baseline)
    {
        const int32_t ticks[4] = {batch.wheel[0].ticks, batch.wheel[1].ticks, batch.wheel[2].ticks, batch.wheel[3].ticks};
        kinematics.rebase_motor_ticks(batch.finished_us, ticks);
        last_encoder_sample_us = batch.finished_us; have_encoder_baseline = true;
        stop_fishbot_motion(); return; // Establish a baseline, never treat missing speed as zero speed.
    }
    last_encoder_sample_us = batch.finished_us;
    kinematics.update_motor_ticks(batch.finished_us, batch.wheel[0].ticks, batch.wheel[1].ticks,
                                  batch.wheel[2].ticks, batch.wheel[3].ticks);
    const odom_t &computed_odom = kinematics.odom();
    const float odom_values[] = {computed_odom.x, computed_odom.y, computed_odom.yaw,
        computed_odom.linear_x_speed, computed_odom.linear_y_speed, computed_odom.angular_speed,
        computed_odom.quaternion.w, computed_odom.quaternion.x, computed_odom.quaternion.y, computed_odom.quaternion.z};
    for (float value : odom_values)
        if (!std::isfinite(value))
        {
            record_control_fault(Reason::NONFINITE_ODOM, 0x0f);
            stop_fishbot_motion(); return;
        }
    for (size_t i = 0; i < 4; ++i)
        if (!std::isfinite(kinematics.motor_speed(i)))
        {
            record_control_fault(Reason::NONFINITE_WHEEL, uint8_t{1} << i);
            stop_fishbot_motion(); return;
        }
    if (control_faults.status().phase == Phase::BOOT_LOCKED)
    {
        // 开机放行（BOOT_LOCKED -> READY）：连续 kBootReleaseValidCycles 个完整有效批次，
        // 且开机后从未发生过严重故障（否则 phase 已是 FAULT_LATCHED，本分支不会进入）。
        if (boot_valid_cycles != UINT32_MAX) ++boot_valid_cycles;
        invalidate_motion_command(); // 放行后必须收到新的有效速度命令，不继承任何旧命令
        fishbot_safety::BootEvidence evidence;
        evidence.consecutive_valid_cycles = boot_valid_cycles;
        evidence.encoders_trusted = true;  // validate_batch 已逐轮检查 present/coherent/trusted/limit/error
        evidence.timing_approved = encoder_timing_policy.approved;
        evidence.baseline_established = have_encoder_baseline;
        evidence.odom_finite = true;       // 上面已逐项检查里程计与四轮速度有限
        evidence.zero_writes_succeeded = control_faults.status().counts[static_cast<size_t>(Reason::DRIVER_WRITE)] == 0;
        evidence.command_invalidated = true;
        evidence.no_pending_faults = pending_control_faults.load(std::memory_order_acquire) == 0;
        if (control_faults.boot_release(evidence, boot_policy)) publish_fault_snapshot();
    }
    if (control_faults.locked())
    {
        stop_fishbot_motion();
        publish_stationary();
        return;
    }
    control_faults.healthy_cycle();
    publish_fault_snapshot();
    MotionCommand command;
    if (!portTRY_ENTER_CRITICAL(&motion_command_mux, portMUX_TRY_LOCK))
    {
        record_control_fault(Reason::COMMAND_BUSY, 0x0f);
        stop_fishbot_motion();
        return;
    }
    command = motion_command;
    portEXIT_CRITICAL(&motion_command_mux);
    const bool command_fresh = command.valid && command.epoch == motion_command_epoch.load(std::memory_order_acquire) &&
        static_cast<uint32_t>(millis() - command.received_ms) <= CMD_VEL_TIMEOUT_MS;
    if (!command_fresh)
    {
        record_control_fault(Reason::COMMAND_STALE, 0x0f);
        if (outputs_possibly_nonzero)
        {
            stop_fishbot_motion(); // 刚从有输出状态退下来：完整停车（作废 epoch、复位 PID、写零）
            outputs_possibly_nonzero = false;
        }
        else
            reassert_zero();
        publish_stationary(); // 无命令的静止状态也要有 /odom（SLAM/EKF 需要）
        return;
    }
    for (int i = 0; i < 4; ++i)
    {
        const float target = command_fresh ? command.wheel[i] : 0.0f;
        if (!std::isfinite(target))
        {
            record_control_fault(Reason::NONFINITE_TARGET, uint8_t{1} << i);
            stop_fishbot_motion();
            return;
        }
        if (target == 0.0f && pid_controller[i].target_ != 0.0f)
            pid_controller[i].reset();
        pid_controller[i].update_target(target);
    }
    for (index = 0; index < 4; index++)
    {
        // 目标速度为0时停止控制，解决 #https://fishros.org.cn/forum/topic/1372 问题
        if (pid_controller[index].target_ == 0)
        {
            out_motor_speed[index] = 0;  // 目标为0时直接停，避免 PID 积分残留导致轮子蠕动
        }
        else
        {
            const float measured = kinematics.motor_speed(index);
            if (!std::isfinite(measured))
            {
                record_control_fault(Reason::NONFINITE_WHEEL, uint8_t{1} << index);
                stop_fishbot_motion();
                return;
            }
            // 使用 pid_controller 控制器对电机速度进行 PID 控制
            // 静摩擦前馈：PID + sign(目标)*min(FF_MIN+GAIN*|目标|, CAP)；之后仍走下面的有限性检查与 ±100 钳位
            out_motor_speed[index] = fishbot_ff::pid_with_feedforward(
                pid_controller[index].update(measured), pid_controller[index].target_, live_pid_out_limit);
        }
        if (!std::isfinite(out_motor_speed[index]))
        {
            record_control_fault(Reason::NONFINITE_OUTPUT, uint8_t{1} << index);
            stop_fishbot_motion();
            return;
        }
        // MCPWM duty is a percentage, independent of the configured PID limit.
        if (out_motor_speed[index] > 100.0f) out_motor_speed[index] = 100.0f;
        if (out_motor_speed[index] < -100.0f) out_motor_speed[index] = -100.0f;
    }
    // Validate all four before writing any nonzero output for this cycle.
    if (!control_faults.permits_output() || pending_control_faults.load(std::memory_order_acquire) != 0 ||
        command.epoch != motion_command_epoch.load(std::memory_order_acquire))
    {
        stop_fishbot_motion();
        return;
    }
    outputs_possibly_nonzero = true;
    for (index = 0; index < 4; ++index)
    {
        if (!motor.updateMotorSpeed(index, out_motor_speed[index]))
        {
            record_control_fault(Reason::DRIVER_WRITE, uint8_t{1} << index);
            stop_fishbot_motion(); return; // Best effort zero EVERY wheel, including failed one.
        }
    }
    update_sensor_snapshot(out_motor_speed[0] == 0 && out_motor_speed[1] == 0 &&
                           out_motor_speed[2] == 0 && out_motor_speed[3] == 0);
}

void loop_fishbot_control()
{
    fishbot_safety::EncoderBatch batch{};
    batch.started_us = micros();
    for (size_t i = 0; i < 4; ++i) batch.wheel[i] = encoders[i].read();
    batch.finished_us = micros();
    run_control_cycle(batch);
}

// SLOW_IO_BEGIN
static void service_slow_io()
{
    // Called only by transport. All post-setup OLED/String/button/ADC access
    // stays here or in transport callbacks; Wire is never touched by control.
    const auto status = wifi_status.load(std::memory_order_acquire);
    static fishbot_wifi_status_t shown = FISHBOT_WIFI_STATUS_UNKNOW;
    if (status != shown)
    {
        shown = status;
        switch (status)
        {
        case FISHBOT_WIFI_STATUS_GOT_IP:
            display.updateWIFIInfo("got ip", status);
            display.updateWIFIIp(WiFi.localIP().toString());
            break;
        case FISHBOT_WIFI_STATUS_PASD_ERROR: display.updateWIFIInfo("password error", status); break;
        case FISHBOT_WIFI_STATUS_NO_FOUND: display.updateWIFIInfo("wifi not found", status); break;
        case FISHBOT_WIFI_STATUS_WAIT_CONNECT: display.updateWIFIInfo("wait connect", status); break;
        default:
            display.updateWIFIInfo(String("unknown:") + String(wifi_disconnect_reason.load()), status);
            break;
        }
    }
    SensorSnapshot snapshot{};
    bool stopped = false;
    if (portTRY_ENTER_CRITICAL(&sensor_snapshot_mux, portMUX_TRY_LOCK))
    {
        snapshot = sensor_snapshot;
        portEXIT_CRITICAL(&sensor_snapshot_mux);
        stopped = snapshot.valid && snapshot.outputs_zero &&
            static_cast<uint32_t>(millis() - snapshot.captured_ms) <= CMD_VEL_TIMEOUT_MS;
    }
    if (stopped)
    {
        battery_voltage = 5.02f * (analogReadMilliVolts(14) * 1e-3f);
        display.updateBatteryInfo(battery_voltage);
    }
    display.updateCurrentTime(rmw_uros_epoch_millis());
    display.updateDisplay();
    button.tick(); // NVS/restart callbacks remain non-real-time work.
}
// SLOW_IO_END

/**
 * @brief 【通信状态机】跑在独立任务里：处理串口命令 + 维护与 agent 的连接
 */
void loop_fishbot_transport()
{
    service_slow_io();
    static char result[10][32];
    static int config_result; // 用于存储解析配置数据的结果
    // 不断读取串口数据，直到串口中没有数据可读
    // Bound one batch so continuous UART traffic cannot starve the state machine.
    for (size_t bytes = 0; bytes < 128 && Serial.available(); ++bytes)
    {
        int c = Serial.read();
        // 调用config对象的loop_config_uart函数，该函数用于解析读取到的配置数据，并将解析结果存储在result数组中
        // config_result表示解析结果的状态
        config_result = config.loop_config_uart(c, result);
        if (config_result == CONFIG_PARSE_OK)
        {
            // 调用deal_command函数处理解析结果。
            deal_command(result[0], result[1]);
        }
        // 调用deal_command函数处理解析结果。
        else if (config_result == CONFIG_PARSE_ERROR)
        {
            Serial.print("$result=error parse\n");
        }
    }
    // 函数根据当前的状态执行不同的操作
    switch (state)
    {

    // 对于WAITING_AGENT状态，函数会每500毫秒执行一次RMW_RET_OK == rmw_uros_ping_agent(100, 1)语句
    // 该语句用于向MicroROS代理发送ping消息，并检查是否能够收到pong消息。
    // 如果收到pong消息，则将状态设置为AGENT_AVAILABLE；否则保持等待状态。
    case WAITING_AGENT:  // 还没连上 agent：每 2 秒 ping 一次，闪灯提示
        EXECUTE_EVERY_N_MS(2000, state = (RMW_RET_OK == rmw_uros_ping_agent(100, 5)) ? AGENT_AVAILABLE : WAITING_AGENT;);
        digitalWrite(2, !digitalRead(2));
        if (state == WAITING_AGENT && wifi_status == FISHBOT_WIFI_STATUS_GOT_IP)
        {
            display.updateWIFIInfo("ping timeout", FISHBOT_WIFI_STATUS_PING_FAILED);
        }
        break;

    // 对于AGENT_AVAILABLE状态，函数将尝试创建fishbot传输，并将状态设置为AGENT_CONNECTED。
    // 如果创建成功，则继续保持AGENT_CONNECTED状态；否则将状态设置为WAITING_AGENT，并销毁fishbot传输。
    case AGENT_AVAILABLE:  // ping 通了：创建 ROS 实体，成功则进入已连接状态
        state = (true == create_fishbot_transport()) ? AGENT_CONNECTED : WAITING_AGENT;
        if (state == AGENT_CONNECTED)
        {
            display.updateWIFIInfo("ping ok", FISHBOT_WIFI_STATUS_OK);
        }
        if (state == WAITING_AGENT)
        {
            destory_fishbot_transport();
        };
        break;
    // 对于AGENT_CONNECTED状态，函数会每200毫秒执行一次RMW_RET_OK == rmw_uros_ping_agent(100, 1)语句
    // 该语句用于向MicroROS代理发送ping消息，并检查是否能够收到pong消息。
    // 如果收到pong消息，则保持AGENT_CONNECTED状态，并尝试同步时间。
    case AGENT_CONNECTED:  // 已连接：每 2 秒复查连接，然后 spin 处理所有回调
        // 三次连续失败才重连，避免单次 WiFi 丢包触发重建。
        // 当前 micro-ROS 的 ping 会检查会话，无需频繁时间同步阻塞发布。
        EXECUTE_EVERY_N_MS(2000, {
            bool healthy = rmw_uros_ping_agent(100, 3) == RMW_RET_OK;
            session_check_failures = healthy ? 0 : session_check_failures + 1;
            if (session_check_failures >= 3) {
                fishlog_debug("ros2", "session lost; reconnecting");
                state = AGENT_DISCONNECTED;
            }
        });
        if (state == AGENT_DISCONNECTED && wifi_status == FISHBOT_WIFI_STATUS_GOT_IP)
        {
            display.updateWIFIInfo("ping timeout", FISHBOT_WIFI_STATUS_PING_FAILED);
        }
        if (state == AGENT_CONNECTED)
        {
            if (!rmw_uros_epoch_synchronized())
            {
                RCSOFTCHECK(rmw_uros_sync_session(1000));
                // 如果时间同步成功，则将当前时间设置为MicroROS代理的时间，并输出调试信息。
                if (rmw_uros_epoch_synchronized())
                {
                    // 该函数的参数是一个Unix时间戳，表示自1970年1月1日0时0分0秒以来的秒数
                    // rmw_uros_epoch_millis()返回MicroROS代理的当前时间（毫秒），除以1000将其转换为秒数。
                    // SECS_PER_HOUR表示一小时的秒数，乘以8表示东八区的时差。
                    // 因此，整个计算表达式的结果是将MicroROS代理的时间转换为本地时间
                    setTime(rmw_uros_epoch_millis() / 1000 + SECS_PER_HOUR * 8);
                    fishlog_debug("fishbot", "current_time:%ld", rmw_uros_epoch_millis());
                }
                delay(10);
                return;
            }
            // 闪烁LED
            digitalWrite(48, !digitalRead(48));
            // 函数调用rclc_executor_spin_some函数，在100毫秒内执行一些待处理的 ROS2 消息。
            rcl_ret_t spin_result = rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
            if (spin_result != RCL_RET_OK && spin_result != RCL_RET_TIMEOUT)
            {
                fishlog_debug("ros2", "executor failed rc=%d; reconnecting", (int)spin_result);
                rcl_reset_error();
                state = AGENT_DISCONNECTED;
            }
        }
        break;
    // 当状态为AGENT_DISCONNECTED时，函数将销毁fishbot传输并将状态设置为WAITING_AGENT，表示等待MicroROS代理连接。
    // AGENT_DISCONNECTED状态下无法与MicroROS代理通信，需要重新连接
    case AGENT_DISCONNECTED:  // 断线：销毁实体，回到等待状态重连
        invalidate_motion_command();
        destory_fishbot_transport();
        state = WAITING_AGENT;
        break;
    default:
        break;
    }

    if (state != AGENT_CONNECTED)
    {
        delay(10);
    }
}
// 用于设置MicroROS客户端的UDP传输。它不接受任何参数
/**
 * @brief 【WiFi 初始化】连 WiFi、设置 UDP 传输目标（agent 的 IP:端口）
 */
bool microros_setup_transport_udp_client_()
{
    // 从config对象中获取WiFi的SSID、密码、MicroROS客户端连接的IP地址和端口号等配置信息，并初始化数据接收配置
    String ssid = config.wifi_sta_ssid();
    String ip = config.microros_uclient_server_ip();
    String password = config.wifi_sta_pswd();
    uint32_t agent_port = config.microros_uclient_server_port();

    // 初始化数据接收配置
    init_config_service_strings();

    display.updateWIFISSID(ssid);
    display.updateWIFIPSWD(password);
    display.updateWIFIServerIp(ip + ":" + String(agent_port));

    IPAddress agent_ip;
    // 将IP地址转换为IPAddress类型
    agent_ip.fromString(ip);
    // 调用set_microros_wifi_transports函数，该函数用于设置MicroROS的WiFi传输，并将WiFi的SSID、密码、代理IP地址、代理端口和设备名称传递给它
    if (!set_microros_wifi_transports((char *)ssid.c_str(), (char *)password.c_str(), agent_ip, agent_port, config.board_name()))
    {
        return false;
    }
    return true;
}

bool microros_setup_transport_serial_(HardwareSerial &serial)
{
    // 从config对象中获取ROS 2节点名称、ROS 2命名空间、Twist和Odom等主题名称以及Odom帧ID等配置信息。
    String nodename = config.ros2_nodename();
    String ros2namespace = config.ros2_namespace();
    String twist_topic = config.ros2_twist_topic_name();
    String odom_topic = config.ros2_odom_topic_name();
    String odom_frameid_str = config.ros2_odom_frameid();
    String odom_child_frameid_str = config.ros2_odom_child_frameid();
    // 用于将odom_frameid_str的C字符串值设置为odom_msg的帧ID。
    // 该函数会将odom_msg中的帧ID指针所指向的字符串缓冲区中的数据替换为odom_frameid_str的C字符串值，并返回指向新字符串的指针。
    // 这样可以确保odom_msg的帧ID与配置中的值一致。
    odom_msg.header.frame_id = micro_ros_string_utilities_set(odom_msg.header.frame_id, odom_frameid_str.c_str());
    odom_msg.child_frame_id = micro_ros_string_utilities_set(odom_msg.child_frame_id, odom_frameid_str.c_str());
    imu_msg.header.frame_id = micro_ros_string_utilities_set(imu_msg.header.frame_id, "imu");
    apply_static_covariances();
    const unsigned int timer_timeout = config.odom_publish_period();
    // 初始化数据接收配置
    // 固定缓冲区在 transport/executor 启动之前初始化，不依赖堆分配。
    init_config_service_strings();
    // 获取串口波特率
    uint32_t serial_baudraate = config.serial_baudrate();
    // 使用Serial.updateBaudRate函数更新串口波特率
    serial.updateBaudRate(serial_baudraate);
    if (!set_microros_serial_transports(serial))
    {
        return false;
    }
    return true;
}

// 用于在定时器触发时发布机器人的位置和速度信息
/**
 * @brief 【发布定时器】每 50ms 触发一次，发布 /odom、/imu、/wheel_speeds
 */
void callback_sensor_publisher_timer_(rcl_timer_t *timer, int64_t last_call_time)
{
    RCLC_UNUSED(last_call_time);
    if (timer != NULL)
    {
        SensorSnapshot snapshot;
        // /odom 与 /wheel_speeds 只在“本拍编码器批次完整有效且未锁存”时发布（快照由控制核按此条件更新，
        // 锁存/批次无效/过期都会让 read_sensor_snapshot 返回 false）：宁可无数据，也不把不可信里程计送进 EKF/SLAM。
        // /imu 不依赖编码器：快照不可用时退化为只取 IMU，IMU 自身有效就照常发布。
        const bool odom_publishable = read_sensor_snapshot(snapshot);
        if (!odom_publishable && !read_imu_only_snapshot(snapshot))
            return;
        if (odom_publishable)
        {
            // 用于获取当前的时间戳，并将其存储在消息的头部中
            const int64_t stamp = snapshot.stamp_ms;
            // 获取机器人的位置和速度信息，并将其存储在一个ROS消息（odom_msg）中
            odom_t &odom = snapshot.odom; // Local copy; legacy display setters take non-const references.
            odom_msg.header.stamp.sec = static_cast<int32_t>(stamp / 1000);              // 秒部分
            odom_msg.header.stamp.nanosec = static_cast<uint32_t>((stamp % 1000) * 1e6); // 纳秒部分
            odom_msg.pose.pose.position.x = odom.x;
            odom_msg.pose.pose.position.y = odom.y;

            odom_msg.pose.pose.orientation.w = odom.quaternion.w;
            odom_msg.pose.pose.orientation.x = odom.quaternion.x;
            odom_msg.pose.pose.orientation.y = odom.quaternion.y;
            odom_msg.pose.pose.orientation.z = odom.quaternion.z;

            odom_msg.twist.twist.angular.z = odom.angular_speed;
            odom_msg.twist.twist.linear.x = odom.linear_x_speed;
            odom_msg.twist.twist.linear.y = odom.linear_y_speed;
            set_odom_twist_covariance(imu_math::wheels_still(snapshot.wheel, snapshot.outputs_zero));

            display.updateBotAngular(odom.angular_speed);
            display.updateBotLinear(odom.linear_x_speed);

            for (int wi = 0; wi < 4; wi++)
            {
                wheel_speed_data[wi] = snapshot.wheel[wi];
            }
            RCSOFTCHECK(rcl_publish(&wheel_speed_pub, &wheel_speed_msg, NULL));

            RCSOFTCHECK(rcl_publish(&odom_publisher, &odom_msg, NULL));  // 发布 /odom（曾因 MTU=512 一直失败）
        }

        if (snapshot.imu_valid)
        {
            const imu_t &imu_data = snapshot.imu;

            imu_msg.header.stamp.sec = static_cast<int32_t>(snapshot.imu_stamp_ms / 1000);
            imu_msg.header.stamp.nanosec = static_cast<uint32_t>((snapshot.imu_stamp_ms % 1000) * 1e6);

            imu_msg.angular_velocity.x = imu_data.angular_velocity.x;
            imu_msg.angular_velocity.y = imu_data.angular_velocity.y;
            imu_msg.angular_velocity.z = imu_data.angular_velocity.z;

            imu_msg.linear_acceleration.x = imu_data.linear_acceleration.x;
            imu_msg.linear_acceleration.y = imu_data.linear_acceleration.y;
            imu_msg.linear_acceleration.z = imu_data.linear_acceleration.z;

            imu_msg.orientation.x = imu_data.orientation.x;
            imu_msg.orientation.y = imu_data.orientation.y;
            imu_msg.orientation.z = imu_data.orientation.z;
            imu_msg.orientation.w = imu_data.orientation.w;

            RCSOFTCHECK(rcl_publish(&imu_publisher, &imu_msg, NULL));
        }
    }
}

// 用于处理接收到的Twist类型的ROS消息
/**
 * @brief 【速度指令回调】收到 /cmd_vel 时：逆解成四轮目标速度，设置给 PID
 */
void callback_twist_subscription_(const void *msgin)
{
    const uint32_t epoch = motion_command_epoch.load(std::memory_order_acquire);
    if (!motion_allowed.load(std::memory_order_acquire)) return;
    const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msgin;
    if (msg == nullptr || !std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y) ||
        !std::isfinite(msg->angular.z))
    {
        pending_control_faults.fetch_or(fishbot_safety::reason_bit(Reason::INVALID_COMMAND), std::memory_order_release);
        invalidate_motion_command();
        return;
    }
    float target_motor_speed1 = 0, target_motor_speed2 = 0, target_motor_speed3 = 0, target_motor_speed4 = 0;
    kinematics.kinematic_inverse(msg->linear.x * 1000, msg->linear.y * 1000, msg->angular.z,  // ×1000：ROS 用 m/s，固件内部用 mm/s
                                 target_motor_speed1, target_motor_speed2, target_motor_speed3, target_motor_speed4);
    if (!std::isfinite(target_motor_speed1) || !std::isfinite(target_motor_speed2) ||
        !std::isfinite(target_motor_speed3) || !std::isfinite(target_motor_speed4))
    {
        invalidate_motion_command();
        return;
    }
    portENTER_CRITICAL(&motion_command_mux);
    motion_command.wheel[0] = target_motor_speed1;
    motion_command.wheel[1] = target_motor_speed2;
    motion_command.wheel[2] = target_motor_speed3;
    motion_command.wheel[3] = target_motor_speed4;
    motion_command.received_ms = millis();
    motion_command.epoch = epoch;
    motion_command.valid = true;
    portEXIT_CRITICAL(&motion_command_mux);
}

/**
 * @brief 【配置服务回调】处理 /fishbot_config 调用（改配置 / 重启）
 */
void callback_config_service_(const void *req, void *res)
{
    const auto *req_in = static_cast<const fishbot_interfaces__srv__FishBotConfig_Request *>(req);
    auto *res_in = static_cast<fishbot_interfaces__srv__FishBotConfig_Response *>(res);
    if (res_in == nullptr)
    {
        fishlog_debug("fishbot", "config response unavailable");
        return;
    }
    // The wire interface has no success field: an empty response key denotes
    // failure. Never return an earlier request's response or log secret values.
    const auto fail = [res_in](const char *reason)
    {
        res_in->key.size = 0;
        res_in->value.size = 0;
        if (res_in->key.data != nullptr && res_in->key.capacity > 0)
            res_in->key.data[0] = '\0';
        if (res_in->value.data != nullptr && res_in->value.capacity > 0)
        {
            const size_t length = std::strlen(reason);
            const size_t count = length < res_in->value.capacity ? length : res_in->value.capacity - 1;
            std::memcpy(res_in->value.data, reason, count);
            res_in->value.data[count] = '\0';
            res_in->value.size = count;
        }
        fishlog_debug("fishbot", "config rejected: %s", reason);
    };
    const auto valid_string = [](const rosidl_runtime_c__String &str)
    {
        return str.data != nullptr && str.size < str.capacity &&
               str.data[str.size] == '\0' && std::memchr(str.data, '\0', str.size) == nullptr;
    };
    if (req_in == nullptr || !valid_string(req_in->key) || !valid_string(req_in->value))
    {
        fail("error:invalid_request");
        return;
    }
    // ESP-IDF NVS allows at most 15 key bytes. Preferences::putString returns
    // zero for both an empty value and an error; reject that ambiguous case
    // before writing. This service is a write/echo API, not a readback API.
    if (req_in->key.size == 0 || req_in->key.size > 15 || req_in->value.size == 0)
    {
        fail("error:unsupported_length");
        return;
    }
    if (res_in->key.data == nullptr || res_in->value.data == nullptr ||
        res_in->key.capacity <= req_in->key.size || res_in->value.capacity <= req_in->value.size)
    {
        fail("error:response_capacity");
        return;
    }
    String recv_key(req_in->key.data);
    String recv_value(req_in->value.data);
    if (recv_key.length() != req_in->key.size || recv_value.length() != req_in->value.size)
    {
        fail("error:allocation_failed");
        return;
    }
    if (!config.valid_config_value(recv_key, recv_value))
    {
        fail("error:invalid_value");
        return;
    }
    if (!config.config(recv_key, recv_value))
    {
        fail("error:storage_failed");
        return;
    }
    // PID相关配置
    if (recv_key.startsWith("pid_"))
    {
        stage_pid_configuration();
    }
    // 系统相关配置
    if (recv_key.equalsIgnoreCase("system"))
    {
        if (recv_value.equalsIgnoreCase("restart"))
        {
            if (xTaskCreate([](void *param)
                        {for(int i=0;i<3;i++)delay(1000);esp_restart(); },
                        "restart_task", 1024, NULL, 1, NULL) != pdPASS)
            {
                fail("error:restart_schedule_failed");
                return;
            }
        }
    }
    std::memcpy(res_in->key.data, req_in->key.data, req_in->key.size + 1);
    std::memcpy(res_in->value.data, req_in->value.data, req_in->value.size + 1);
    res_in->key.size = req_in->key.size;
    res_in->value.size = req_in->value.size;
    fishlog_debug("fishbot", "config stored; runtime application depends on key");
}
