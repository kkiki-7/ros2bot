#ifndef FISHBOT_NATIVE_TEST
#include "fishbot_internal.h"
#include <cmath>
#include <cstring>
#include <std_msgs/msg/float32_multi_array.h>

/*==================MicroROS消息与实体========================*/
static geometry_msgs__msg__Twist twist_msg;
static rcl_publisher_t wheel_speed_pub;
static std_msgs__msg__Float32MultiArray wheel_speed_msg;
static float wheel_speed_data[4];
static fishbot_interfaces__srv__FishBotConfig_Response config_res;
static fishbot_interfaces__srv__FishBotConfig_Request config_req;

static rcl_publisher_t odom_publisher;
static rcl_publisher_t imu_publisher;
static rcl_subscription_t twist_subscriber;
static rcl_service_t config_service;

static rclc_executor_t executor;
static rclc_support_t support;
static rcl_allocator_t allocator;
static rcl_node_t node;
static rcl_timer_t timer;
static bool support_initialized = false;
static uint8_t session_check_failures = 0;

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

static enum states
{
    WAITING_AGENT,
    AGENT_AVAILABLE,
    AGENT_CONNECTED,
    AGENT_DISCONNECTED
} state;
#endif

#if !defined(FISHBOT_NATIVE_TEST) || defined(FISHBOT_NATIVE_CONFIG_ONLY)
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
#endif

#if !defined(FISHBOT_NATIVE_TEST) || defined(FISHBOT_NATIVE_SETUP_TRANSPORT_ONLY)
/**
 * @brief 【选择通信方式】WiFi-UDP 还是 串口，并调用对应的初始化
 */
bool setup_fishbot_transport()
{
    bool setup_success = false;
    if (config.microros_transport_mode() == CONFIG_TRANSPORT_MODE_WIFI_UDP_CLIENT)
    {
        fishlog_set_target(Serial);
        WiFi.onEvent(WiFiEventCB);
        setup_success = microros_setup_transport_udp_client_();
        display.updateTransMode("udp_client");
    }
    else if (config.microros_transport_mode() == CONFIG_TRANSPORT_MODE_SERIAL)
    {
        fishlog_set_target_null();
        setup_success = microros_setup_transport_serial_(Serial);
        display.updateTransMode("serial");
    }
    return setup_success;
}
#endif

#ifndef FISHBOT_NATIVE_TEST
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
    String nodename = config.ros2_nodename();
    String ros2namespace = config.ros2_namespace();
    String twist_topic = config.ros2_twist_topic_name();
    String odom_topic = config.ros2_odom_topic_name();
    String odom_frameid_str = config.ros2_odom_frameid();
    String odom_child_frameid_str = config.ros2_odom_child_frameid();
    odom_msg.header.frame_id = micro_ros_string_utilities_set(odom_msg.header.frame_id, odom_frameid_str.c_str());
    odom_msg.child_frame_id = micro_ros_string_utilities_set(odom_msg.child_frame_id, odom_child_frameid_str.c_str());
    imu_msg.header.frame_id = micro_ros_string_utilities_set(imu_msg.header.frame_id, "imu");
    apply_static_covariances();
    const unsigned int timer_timeout = config.odom_publish_period();
    delay(500);
    allocator = rcl_get_default_allocator();
    TRANSPORT_INIT_CHECK(rclc_support_init(&support, 0, NULL, &allocator));
    support_initialized = true;
    TRANSPORT_INIT_CHECK(rclc_node_init_default(&node, nodename.c_str(), ros2namespace.c_str(), &support));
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
    TRANSPORT_INIT_CHECK(rclc_service_init_default(
        &config_service,
        &node,
        ROSIDL_GET_SRV_TYPE_SUPPORT(fishbot_interfaces, srv, FishBotConfig),
        "/fishbot_config"));
    TRANSPORT_INIT_CHECK(rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(timer_timeout), callback_sensor_publisher_timer_));
    wheel_speed_msg.data.data = wheel_speed_data;
    wheel_speed_msg.data.size = 4;
    wheel_speed_msg.data.capacity = 4;
    TRANSPORT_INIT_CHECK(rclc_executor_init(&executor, &support.context, 3, &allocator));
    TRANSPORT_INIT_CHECK(rclc_executor_add_subscription(&executor, &twist_subscriber, &twist_msg, &callback_twist_subscription_, ON_NEW_DATA));
    TRANSPORT_INIT_CHECK(rclc_executor_add_timer(&executor, &timer));
    TRANSPORT_INIT_CHECK(rclc_executor_add_service(&executor, &config_service, &config_req, &config_res, callback_config_service_));
    session_check_failures = 0;
    fishlog_debug("ros2", "transport ready heap=%u", ESP.getFreeHeap());
    return true;
}

/**
 * @brief 【销毁 ROS 实体】断线时清理，避免下次创建时资源泄漏
 */
bool destory_fishbot_transport()
{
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
        if (rcl_context_is_valid(&support.context)) RCSOFTCHECK(rcl_shutdown(&support.context));
        RCSOFTCHECK(rcl_context_fini(&support.context));
    }
    rcl_reset_error();
    fishlog_debug("ros2", "transport cleared heap=%u", ESP.getFreeHeap());
    return true;
}

/**
 * @brief 【通信状态机】跑在独立任务里：处理串口命令 + 维护与 agent 的连接
 */
void loop_fishbot_transport()
{
    service_slow_io();
    static char result[10][32];
    static int config_result;
    // Bound one batch so continuous UART traffic cannot starve the state machine.
    for (size_t bytes = 0; bytes < 128 && Serial.available(); ++bytes)
    {
        int c = Serial.read();
        config_result = config.loop_config_uart(c, result);
        if (config_result == CONFIG_PARSE_OK)
        {
            deal_command(result[0], result[1]);
        }
        else if (config_result == CONFIG_PARSE_ERROR)
        {
            Serial.print("$result=error parse\n");
        }
    }
    switch (state)
    {
    case WAITING_AGENT:  // 还没连上 agent：每 2 秒 ping 一次，闪灯提示
        EXECUTE_EVERY_N_MS(2000, state = (RMW_RET_OK == rmw_uros_ping_agent(100, 5)) ? AGENT_AVAILABLE : WAITING_AGENT;);
        digitalWrite(2, !digitalRead(2));
        if (state == WAITING_AGENT && wifi_status == FISHBOT_WIFI_STATUS_GOT_IP)
        {
            display.updateWIFIInfo("ping timeout", FISHBOT_WIFI_STATUS_PING_FAILED);
        }
        break;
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
    case AGENT_CONNECTED:  // 已连接：每 2 秒复查连接，然后 spin 处理所有回调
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
                if (rmw_uros_epoch_synchronized())
                {
                    setTime(rmw_uros_epoch_millis() / 1000 + SECS_PER_HOUR * 8);
                    fishlog_debug("fishbot", "current_time:%ld", rmw_uros_epoch_millis());
                }
                delay(10);
                return;
            }
            digitalWrite(48, !digitalRead(48));
            rcl_ret_t spin_result = rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
            if (spin_result != RCL_RET_OK && spin_result != RCL_RET_TIMEOUT)
            {
                fishlog_debug("ros2", "executor failed rc=%d; reconnecting", (int)spin_result);
                rcl_reset_error();
                state = AGENT_DISCONNECTED;
            }
        }
        break;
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

/**
 * @brief 【WiFi 初始化】连 WiFi、设置 UDP 传输目标（agent 的 IP:端口）
 */
bool microros_setup_transport_udp_client_()
{
    String ssid = config.wifi_sta_ssid();
    String ip = config.microros_uclient_server_ip();
    String password = config.wifi_sta_pswd();
    uint32_t agent_port = config.microros_uclient_server_port();

    init_config_service_strings();

    display.updateWIFISSID(ssid);
    display.updateWIFIPSWD(password);
    display.updateWIFIServerIp(ip + ":" + String(agent_port));

    IPAddress agent_ip;
    agent_ip.fromString(ip);
    if (!set_microros_wifi_transports((char *)ssid.c_str(), (char *)password.c_str(), agent_ip, agent_port, config.board_name()))
    {
        return false;
    }
    return true;
}

bool microros_setup_transport_serial_(HardwareSerial &serial)
{
    String nodename = config.ros2_nodename();
    String ros2namespace = config.ros2_namespace();
    String twist_topic = config.ros2_twist_topic_name();
    String odom_topic = config.ros2_odom_topic_name();
    String odom_frameid_str = config.ros2_odom_frameid();
    String odom_child_frameid_str = config.ros2_odom_child_frameid();
    odom_msg.header.frame_id = micro_ros_string_utilities_set(odom_msg.header.frame_id, odom_frameid_str.c_str());
    odom_msg.child_frame_id = micro_ros_string_utilities_set(odom_msg.child_frame_id, odom_frameid_str.c_str());
    imu_msg.header.frame_id = micro_ros_string_utilities_set(imu_msg.header.frame_id, "imu");
    apply_static_covariances();
    const unsigned int timer_timeout = config.odom_publish_period();
    // 固定缓冲区在 transport/executor 启动之前初始化，不依赖堆分配。
    init_config_service_strings();
    uint32_t serial_baudraate = config.serial_baudrate();
    serial.updateBaudRate(serial_baudraate);
    if (!set_microros_serial_transports(serial))
    {
        return false;
    }
    return true;
}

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
            const int64_t stamp = snapshot.stamp_ms;
            odom_t &odom = snapshot.odom; // Local copy; legacy display setters take non-const references.
            odom_msg.header.stamp.sec = static_cast<int32_t>(stamp / 1000);
            odom_msg.header.stamp.nanosec = static_cast<uint32_t>((stamp % 1000) * 1e6);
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
            RCSOFTCHECK(rcl_publish(&odom_publisher, &odom_msg, NULL));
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
#endif

#if !defined(FISHBOT_NATIVE_TEST) || defined(FISHBOT_NATIVE_TWIST_ONLY)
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
        pending_control_faults.fetch_or(fishbot_safety::reason_bit(fishbot_safety::Reason::INVALID_COMMAND), std::memory_order_release);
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
#endif

#if !defined(FISHBOT_NATIVE_TEST) || defined(FISHBOT_NATIVE_CONFIG_ONLY)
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
    if (recv_key.startsWith("pid_"))
    {
        stage_pid_configuration();
    }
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
#endif
