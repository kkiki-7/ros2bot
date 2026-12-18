/**
 * @file fishbot.cpp
 * @author fishros (fishros@foxmail.com)
 * @brief 硬件初始化、串口命令入口与全局对象定义
 * @copyright Copyright (c) fishros.com & fishros.org.cn 2023
 */
#ifndef FISHBOT_NATIVE_TEST
#include "fishbot_internal.h"
#include <cstring>

/*==================全局消息与硬件对象========================*/
nav_msgs__msg__Odometry odom_msg;
sensor_msgs__msg__Imu imu_msg;

PidController pid_controller[4]; // PID 控制器数组
float live_pid_out_limit = 100.0f; // 控制任务当前生效的 pid_outlimit，供前馈后钳位（仅控制任务读写）
TrustedPcnt encoders[4];         // 可信累计计数后端（见 pcnt_accumulator.h）
CheckedMotor motor;              // 同步 MCPWM 输出（带返回值检查）
Kinematics kinematics;           // 机器人运动学模型
FishBotConfig config;            // 机器人配置（NVS）
FishBotDisplay display;          // OLED 状态显示
float battery_voltage;           // 电池电压
OneButton button(0, true);       // 板载按键
static MPU6050 mpu(Wire);        // MPU6050 后备对象（仅构造 ImuDriver 使用）
ImuDriver imu(mpu);              // IMU 驱动对象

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

/**
 * @brief 【上电初始化】把用到的硬件全部初始化好，只执行一次
 *        顺序：串口 → 配置 → OLED → 按键 → 电机/编码器 → PID → 运动学 → 电池 → IMU
 */
bool setup_fishbot()
{
    // 1.初始化
    Serial.begin(115200);
    fishlog_set_target(Serial);
    config.init(CONFIG_NAME_NAMESPACE);
    Serial.println(FIRST_START_TIP);
    Serial.println(config.config_str());
    pinMode(48, OUTPUT);  // GPIO48 = 板载 LED，用于心跳闪烁
    display.updateVersionCode(VERSION_CODE);
    display.init();
    display.updateTransMode(config.microros_transport_mode());
    display.updateBaudRate(config.serial_baudrate());
    display.updateStartupInfo();
    display.updateMotionMode(config.motion_mode());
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
    for (size_t i = 0; i < 4; ++i)
        if (!motor.updateMotorSpeed(static_cast<int8_t>(i), 0)) failed |= uint8_t{1} << i;
    if (failed)
    {
        record_control_fault(fishbot_safety::Reason::INIT, failed);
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
    // 6.初始化IMU：电机输出已为 0。I2C：SDA=GPIO12, SCL=GPIO13，复用 display.init() 的 Wire 总线。
    imu.begin(12, 13);
    log_imu_status();
    display.updateImuInfo(imu.chipShortName());
    return true;
}
#endif

#if !defined(FISHBOT_NATIVE_TEST) || defined(FISHBOT_NATIVE_DEAL_ONLY)
void deal_command(char key[32], char value[32])
{
    if (strcmp(key, "command") == 0)
    {
        if (strcmp(value, "restart") == 0)
        {
            esp_restart();
        }
        else if (strcmp(value, "read_config") == 0)
        {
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
    else
    {
        String recv_key(key);
        String recv_value(value);
        if (!config.valid_config_value(recv_key, recv_value))
        {
            Serial.print("$result=error value\n");
            return;
        }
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
#endif
