/**
 * @file fishbot_config.cpp
 * @author fishros (fishros@foxmail.com)
 * @brief 机器人配置处理类
 * @version V1.0.0
 * @date 2023-01-04
 *
 * @copyright Copyright (c) fishros.com & fishros.org.cn 2023
 *
 */
#include "fishbot_config.h"
#include <cerrno>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>

void FishBotConfig::init(String namespace_)
{
    preferences.begin(CONFIG_NAME_NAMESPACE);
    if (is_first_startup())
    {
        fishlog_debug("config", "config default setting.");

        preferences.putString("serial_baud", CONFIG_DEFAULT_TRANSPORT_SERIAL_BAUD);
        preferences.putString("wifi_ssid", CONFIG_DEFAULT_WIFI_STA_SSID);
        preferences.putString("wifi_pswd", CONFIG_DEFAULT_WIFI_STA_PSWK);

        preferences.putString("motion", CONFIG_MOTION_MODE_DIFFERENTIAL);

        preferences.putString("microros_mode", CONFIG_DEFAULT_TRANSPORT_MODE);
        preferences.putString("udpserver_ip", CONFIG_DEFAULT_TRANSPORT_MODE_WIFI_SERVER_IP);
        preferences.putString("udpserver_port", CONFIG_DEFAULT_TRANSPORT_MODE_WIFI_SERVER_PORT);

        preferences.putString("ros2_nodename", CONFIG_DEFAULT_ROS2_NODE_NAME);
        preferences.putString("ros2_namespace", CONFIG_DEFAULT_ROS2_NAMESPACE);
        preferences.putString("ros2_domainid", CONFIG_DEFAULT_ROS2_DOMAINID);
        
        preferences.putString("odom_topic", CONFIG_DEFAULT_ROS2_ODOM_TOPIC_NAME);
        preferences.putString("odom_frameid", CONFIG_DEFAULT_ROS2_ODOM_FRAME_ID);
        preferences.putString("odom_c_frameid", CONFIG_DEFAULT_ROS2_ODOM_CHILD_FRAME_ID);
        preferences.putString("odom_pub_period", CONFIG_DEFAULT_ROS2_ODOM_PUBLISH_PERIOD);
        preferences.putString("twist_topic", CONFIG_DEFAULT_ROS2_CMD_VEL_TOPIC_NAME);

        preferences.putString("wheel_dist", CONFIG_DEFAULT_KINEMATIC_WHEEL_DISTANCE);
        preferences.putString("wheel_dist_a", CONFIG_DEFAULT_KINEMATIC_WHEEL_DISTANCE_A);
        preferences.putString("wheel_dist_b", CONFIG_DEFAULT_KINEMATIC_WHEEL_DISTANCE_B);

        preferences.putString("dspeed_factor", CONFIG_DEFAULT_MOTOR_PARAM_DSPEED_FACTOR);
        preferences.putString("mspeed_facotr", CONFIG_DEFAULT_MOTOR_PARAM_MSPEED_FACTOR);
        preferences.putString("calib_mx", CONFIG_DEFAULT_KINEMATIC_ODOM_CALIB_MX);
        preferences.putString("calib_dx", CONFIG_DEFAULT_KINEMATIC_ODOM_CALIB_DX);
        preferences.putString("calib_myaw", CONFIG_DEFAULT_KINEMATIC_ODOM_CALIB_MYAW);
        preferences.putString("calib_dyaw", CONFIG_DEFAULT_KINEMATIC_ODOM_CALIB_DYAW);

        preferences.putString("pid_kp", CONFIG_DEFAULT_MOTOR_PID_KP);
        preferences.putString("pid_ki", CONFIG_DEFAULT_MOTOR_PID_KI);
        preferences.putString("pid_kd", CONFIG_DEFAULT_MOTOR_PID_KD);
        preferences.putString("pid_outlimit", CONFIG_DEFAULT_MOTOR_OUT_LIMIT_HIGH);

        preferences.putBool("first_startup", false);
    }
}

uint32_t FishBotConfig::is_first_startup()
{
    fishlog_debug("config", "first_startup=%d", preferences.getBool("first_startup", true) ? 1 : 0);
    return preferences.getBool("first_startup", true);
}

bool FishBotConfig::config(String key, String value)
{
    if (!valid_config_value(key, value))
        return false;
    fishlog_debug("config", "save config key=%s (%u bytes)", key.c_str(), static_cast<unsigned int>(value.length()));
    return preferences.putString(key.c_str(), value.c_str());
}

bool FishBotConfig::valid_config_value(String key, String value)
{
    if (key.length() == 0 || key.length() > 15 || value.length() == 0)
        return false;
    if (!key.startsWith("pid_"))
    {
        const char *k = key.c_str();
        const bool positive_kinematic =
            std::strcmp(k, "wheel_dist") == 0 ||
            std::strcmp(k, "wheel_dist_a") == 0 ||
            std::strcmp(k, "wheel_dist_b") == 0 ||
            std::strcmp(k, "dspeed_factor") == 0 ||
            std::strcmp(k, "mspeed_facotr") == 0 ||
            std::strcmp(k, "mspeed_factor") == 0 ||
            std::strcmp(k, "calib_mx") == 0 ||
            std::strcmp(k, "calib_dx") == 0 ||
            std::strcmp(k, "calib_myaw") == 0 ||
            std::strcmp(k, "calib_dyaw") == 0;
        if (!positive_kinematic)
            return true;
        const char *start = value.c_str();
        char *end = nullptr;
        errno = 0;
        const float parsed = std::strtof(start, &end);
        if (end == start || errno == ERANGE || !std::isfinite(parsed) || parsed < 1e-6f)
            return false;
        while (std::isspace(static_cast<unsigned char>(*end)))
            ++end;
        return *end == '\0';
    }
    const bool output_limit = std::strcmp(key.c_str(), "pid_outlimit") == 0;
    if (!output_limit && std::strcmp(key.c_str(), "pid_kp") != 0 &&
        std::strcmp(key.c_str(), "pid_ki") != 0 && std::strcmp(key.c_str(), "pid_kd") != 0)
        return false;
    const char *start = value.c_str();
    char *end = nullptr;
    errno = 0;
    if (output_limit)
    {
        // The existing getter is integer-valued, and MCPWM takes percent duty.
        // This is the software interface range, not a measured motion limit.
        const long duty = std::strtol(start, &end, 10);
        if (end == start || errno == ERANGE || duty < 0 || duty > 100)
            return false;
    }
    else
    {
        const float gain = std::strtof(start, &end);
        if (end == start || errno == ERANGE || !std::isfinite(gain))
            return false;
    }
    while (std::isspace(static_cast<unsigned char>(*end)))
        ++end;
    return *end == '\0';
}

String FishBotConfig::config_str()
{
    String config("");

    config.concat("\n$motion=");
    config.concat(motion_mode());
    config.concat("\n$wifi_ssid=");
    config.concat(wifi_sta_ssid());
    config.concat("\n$wifi_pswd=");
    config.concat(wifi_sta_pswd());

    config.concat("\n$serial_baud=");
    config.concat(serial_baudrate());
    config.concat("\n$wifi_ap_ssid=");
    config.concat(wifi_ap_ssid());
    config.concat("\n$wifi_ap_pswd=");
    config.concat(wifi_ap_pswd());
    config.concat("\n$microros_mode=");
    config.concat(microros_transport_mode());
    config.concat("\n$udpserver_ip=");
    config.concat(microros_uclient_server_ip());
    config.concat("\n$udpserver_port=");
    config.concat(microros_uclient_server_port());

    config.concat("\n$ros2_nodename=");
    config.concat(ros2_nodename());
    config.concat("\n$ros2_namespace=");
    config.concat(ros2_namespace());
    config.concat("\n$ros2_domainid=");
    config.concat(ros2_domainid());

    config.concat("\n$odom_topic=");
    config.concat(ros2_odom_topic_name());
    config.concat("\n$odom_frameid=");
    config.concat(ros2_odom_frameid());
    config.concat("\n$odom_c_frameid=");
    config.concat(ros2_odom_child_frameid());
    config.concat("\n$twist_topic=");
    config.concat(ros2_twist_topic_name());
    config.concat("\n$odom_pub_period=");
    config.concat(odom_publish_period());

    config.concat("\n$dspeed_factor=");
    config.concat(motor_param_dspeed_factor());
    config.concat("\n$mspeed_factor=");
    config.concat(motor_param_mspeed_factor());
    config.concat("\n$calib_mx=");
    config.concat(kinematics_calib_mx());
    config.concat("\n$calib_dx=");
    config.concat(kinematics_calib_dx());
    config.concat("\n$calib_myaw=");
    config.concat(kinematics_calib_myaw());
    config.concat("\n$calib_dyaw=");
    config.concat(kinematics_calib_dyaw());

    config.concat("\n$wheel_dist=");
    config.concat(kinematics_wheel_distance());
    config.concat("\n$wheel_dist_a=");
    config.concat(kinematics_wheel_distance_a());
    config.concat("\n$wheel_dist_b=");
    config.concat(kinematics_wheel_distance_b());

    config.concat("\n$pid_kp=");
    config.concat(kinematics_pid_kp());
    config.concat("\n$pid_ki=");
    config.concat(kinematics_pid_ki());
    config.concat("\n$pid_kd=");
    config.concat(kinematics_pid_kd());
    config.concat("\n$pid_outlimit=");
    config.concat(kinematics_pid_out_limit());

    config.concat("$first_startup=");
    config.concat(is_first_startup());
    config.concat("\n$board=fishbot_motion_4driver_v2");
    config.concat("\n$version=v2.0.0\n");

    return config;
}

String FishBotConfig::board_name()
{
    char board_name[16];
    uint8_t macAddr[6];
    WiFi.macAddress(macAddr);
    sprintf(board_name, "FISHBOT_%02X%02X", macAddr[4], macAddr[5]);
    return String(board_name);
}

uint32_t FishBotConfig::serial_baudrate()
{
    return preferences.getString("serial_baud", CONFIG_DEFAULT_TRANSPORT_SERIAL_BAUD).toInt();
}

String FishBotConfig::wifi_sta_ssid()
{
    return preferences.getString("wifi_ssid", CONFIG_DEFAULT_WIFI_STA_SSID);
}

String FishBotConfig::wifi_sta_pswd()
{

    return preferences.getString("wifi_pswd", CONFIG_DEFAULT_WIFI_STA_PSWK);
}

String FishBotConfig::wifi_ap_ssid()
{
    return board_name();
}
String FishBotConfig::wifi_ap_pswd()
{
    return "";
}
// MicroROS相关
String FishBotConfig::microros_transport_mode()
{
    return preferences.getString("microros_mode", CONFIG_DEFAULT_TRANSPORT_MODE);
}
String FishBotConfig::microros_uclient_server_ip()
{
    return preferences.getString("udpserver_ip", CONFIG_DEFAULT_TRANSPORT_MODE_WIFI_SERVER_IP);
}
uint32_t FishBotConfig::microros_uclient_server_port()
{
    return preferences.getString("udpserver_port", CONFIG_DEFAULT_TRANSPORT_MODE_WIFI_SERVER_PORT).toInt();
}
uint32_t FishBotConfig::microros_serial_id()
{
    return preferences.getString("serial_id", CONFIG_DEFAULT_SERIAL_ID).toInt();
}
// ROS2相关
String FishBotConfig::ros2_nodename()
{
    return preferences.getString("ros2_nodename", CONFIG_DEFAULT_ROS2_NODE_NAME);
}
String FishBotConfig::ros2_namespace()
{
    return preferences.getString("ros2_namespace", CONFIG_DEFAULT_ROS2_NAMESPACE);
}

uint16_t FishBotConfig::ros2_domainid()
{
    return preferences.getString("ros2_domainid", CONFIG_DEFAULT_ROS2_DOMAINID).toInt();
}

String FishBotConfig::ros2_odom_topic_name()
{
    return preferences.getString("odom_topic", CONFIG_DEFAULT_ROS2_ODOM_TOPIC_NAME);
}
String FishBotConfig::ros2_odom_frameid()
{
    return preferences.getString("odom_frameid", CONFIG_DEFAULT_ROS2_ODOM_FRAME_ID);
}
String FishBotConfig::ros2_odom_child_frameid()
{
    return preferences.getString("odom_c_frameid", CONFIG_DEFAULT_ROS2_ODOM_CHILD_FRAME_ID);
}
uint32_t FishBotConfig::odom_publish_period()
{
    return preferences.getString("odom_pub_period", CONFIG_DEFAULT_ROS2_ODOM_PUBLISH_PERIOD).toInt();
}
String FishBotConfig::ros2_twist_topic_name()
{
    return preferences.getString("twist_topic", CONFIG_DEFAULT_ROS2_CMD_VEL_TOPIC_NAME);
}
// 运动学相关配置
float FishBotConfig::sanitize_positive_param(float value, float default_value)
{
    constexpr float kMinPositiveParam = 1e-6f;
    if (!std::isfinite(value) || value <= 0.0f || value < kMinPositiveParam)
        return default_value;
    return value;
}

float FishBotConfig::load_positive_float_(const char *key, const char *default_str)
{
    const float fallback = std::strtof(default_str, nullptr);
    const float raw = preferences.getString(key, default_str).toFloat();
    const float sanitized = sanitize_positive_param(raw, fallback);
    if (sanitized != raw)
    {
        fishlog_debug("config", "invalid %s=%.6f, fallback=%.6f",
                      key, static_cast<double>(raw), static_cast<double>(fallback));
    }
    return sanitized;
}

float FishBotConfig::kinematics_wheel_distance()
{
    return load_positive_float_("wheel_dist", CONFIG_DEFAULT_KINEMATIC_WHEEL_DISTANCE);
}
float FishBotConfig::kinematics_wheel_distance_a()
{
    return load_positive_float_("wheel_dist_a", CONFIG_DEFAULT_KINEMATIC_WHEEL_DISTANCE_A);
}
float FishBotConfig::kinematics_wheel_distance_b()
{
    return load_positive_float_("wheel_dist_b", CONFIG_DEFAULT_KINEMATIC_WHEEL_DISTANCE_B);
}
float FishBotConfig::motor_param_dspeed_factor()
{
    return load_positive_float_("dspeed_factor", CONFIG_DEFAULT_MOTOR_PARAM_DSPEED_FACTOR);
}
float FishBotConfig::motor_param_mspeed_factor()
{
    return load_positive_float_("mspeed_facotr", CONFIG_DEFAULT_MOTOR_PARAM_MSPEED_FACTOR);
}
float FishBotConfig::kinematics_calib_mx()
{
    return load_positive_float_("calib_mx", CONFIG_DEFAULT_KINEMATIC_ODOM_CALIB_MX);
}
float FishBotConfig::kinematics_calib_dx()
{
    return load_positive_float_("calib_dx", CONFIG_DEFAULT_KINEMATIC_ODOM_CALIB_DX);
}
float FishBotConfig::kinematics_calib_myaw()
{
    return load_positive_float_("calib_myaw", CONFIG_DEFAULT_KINEMATIC_ODOM_CALIB_MYAW);
}
float FishBotConfig::kinematics_calib_dyaw()
{
    return load_positive_float_("calib_dyaw", CONFIG_DEFAULT_KINEMATIC_ODOM_CALIB_DYAW);
}
float FishBotConfig::kinematics_pid_kp()
{
    return preferences.getString("pid_kp", CONFIG_DEFAULT_MOTOR_PID_KP).toFloat();
}
float FishBotConfig::kinematics_pid_ki()
{
    return preferences.getString("pid_ki", CONFIG_DEFAULT_MOTOR_PID_KI).toFloat();
}
float FishBotConfig::kinematics_pid_kd()
{
    return preferences.getString("pid_kd", CONFIG_DEFAULT_MOTOR_PID_KD).toFloat();
}
float FishBotConfig::kinematics_pid_out_limit()
{
    return preferences.getString("pid_outlimit", CONFIG_DEFAULT_MOTOR_OUT_LIMIT_HIGH).toInt();
}
String FishBotConfig::motion_mode()
{
    return preferences.getString("motion", CONFIG_MOTION_MODE_DIFFERENTIAL);
}
/**
 * @brief
 * @param line
 * @param result  1 正常分割，-1 错误分割
 * @return int8_t
 */
int8_t FishBotConfig::split_str(const char *line, char result[][32])
{
    if (result == nullptr)
        return CONFIG_PARSE_ERROR;
    result[0][0] = result[1][0] = '\0';
    if (line == nullptr || line[0] != '$')
        return CONFIG_PARSE_ERROR;
    char fields[2][32] = {};
    size_t lengths[2] = {};
    size_t field = 0;
    for (size_t index = 1; index < 512; ++index)
    {
        if (line[index] == '\0')
        {
            if (field != 1 || lengths[0] == 0)
                return CONFIG_PARSE_ERROR;
            std::memcpy(result[0], fields[0], lengths[0] + 1);
            std::memcpy(result[1], fields[1], lengths[1] + 1);
            return CONFIG_PARSE_OK;
        }
        if (line[index] == '=')
        {
            if (field != 0)
                return CONFIG_PARSE_ERROR;
            field = 1;
            continue;
        }
        if (lengths[field] >= sizeof(fields[field]) - 1 ||
            static_cast<unsigned char>(line[index]) < 32 ||
            static_cast<unsigned char>(line[index]) >= 127)
            return CONFIG_PARSE_ERROR;
        fields[field][lengths[field]++] = line[index];
    }
    return CONFIG_PARSE_ERROR;
}

/**
 * @brief
 *
 * @param c
 * @param result  0无数据，1有配置，-1错误解析
 * @return int8_t
 */
int8_t FishBotConfig::loop_config_uart(int c, char result[][32])
{
    if (result == nullptr)
        return CONFIG_PARSE_ERROR;
    static char line[512];
    static size_t index = 0;
    static bool discard = false;
    if (c == '\n')
    {
        if (discard)
        {
            discard = false;
            index = 0;
            result[0][0] = result[1][0] = '\0';
            return CONFIG_PARSE_ERROR;
        }
        if (index > 0 && line[index - 1] == '\r')
            --index;
        line[index] = '\0';
        index = 0;
        return split_str(line, result);
    }
    if (c < 0 || discard)
        return CONFIG_PARSE_NODATA;
    if (index >= sizeof(line) - 1 || (c != '\r' && (c < 32 || c >= 127)))
    {
        // Drop the whole malformed/overflowing line, never a dangerous suffix.
        discard = true;
        return CONFIG_PARSE_NODATA;
    }
    line[index++] = static_cast<char>(c);
    return CONFIG_PARSE_NODATA;
}
