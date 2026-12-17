/**
 * @file Kinematics.cpp
 * @brief 运动学 + 里程计
 *
 * 这个文件是整个机器人"会不会算"的核心，只有两件事：
 *   1) 正解（forward）：四个轮子转多快 → 车走多快、转多快
 *   2) 逆解（inverse）：车想走多快、转多快 → 四个轮子该转多快
 * 再加上：编码器脉冲 → 轮速、轮速 → 位姿积分（里程计）
 *
 * 注意：本工程支持两种底盘（麦轮 / 差速），用 motion_motion_ 区分。
 *      你的车是差速，所以只走 else if (MOTION_DIFFERENTIAL_DRIVE) 分支。
 */
#include "Kinematics.h"        // 类声明：motor_param_t / odom_t / 各函数原型
#include <cmath>
#if defined(__has_include)
#if __has_include("fishlog.h")
#include "fishlog.h"
#endif
#endif
#ifndef FISHLOG_WARN
#define FISHLOG_WARN(log_name, fmt, ...) Serial.printf("W[%s]: " fmt "\n", log_name, ##__VA_ARGS__)
#endif

/**
 * @brief 欧拉角 → 四元数（ROS 的 orientation 必须用四元数）
 * @param roll  绕 X 轴（横滚）
 * @param pitch 绕 Y 轴（俯仰）
 * @param yaw   绕 Z 轴（偏航，我们只关心这个）
 * @param q     输出的四元数
 *
 * 公式是标准的 ZYX 顺序欧拉角转四元数，这里 roll=pitch=0，只有 yaw 有效。
 */
void Kinematics::Euler2Quaternion(float roll, float pitch, float yaw, quaternion_t &q)
{
    double cr = cos(roll * 0.5);        // 半角余弦（四元数用半角）
    double sr = sin(roll * 0.5);        // 半角正弦
    double cy = cos(yaw * 0.5);         // yaw 半角余弦
    double sy = sin(yaw * 0.5);         // yaw 半角正弦
    double cp = cos(pitch * 0.5);       // pitch 半角余弦
    double sp = sin(pitch * 0.5);       // pitch 半角正弦
    q.w = cy * cp * cr + sy * sp * sr;  // 四元数 w 分量
    q.x = cy * cp * sr - sy * sp * cr;  // 四元数 x 分量
    q.y = sy * cp * sr + cy * sp * cr;  // 四元数 y 分量
    q.z = sy * cp * cr - cy * sp * sr;  // 四元数 z 分量（yaw 主要影响这一项）
}

/**
 * @brief 把角度规整到 [-PI, PI] 区间
 * @param angle     输入角度
 * @param out_angle 输出角度
 *
 * 为什么需要：yaw 一直累加会变成 100、200 弧度，但物理上转 360° 等于没转。
 * 规整后 ROS 那边看到的始终是 -180°~180°，避免数值越滚越大。
 * 注意：本函数只在"传入同一个变量"时正确（调用处是 TransAngleInPI(yaw, yaw)）。
 */
void Kinematics::TransAngleInPI(float angle, float &out_angle)
{
    if (angle > PI)                     // 超过 +180°
    {
        out_angle -= 2 * PI;            // 减 360°
    }
    else if (angle < -PI)               // 小于 -180°
    {
        out_angle += 2 * PI;            // 加 360°
    }
}

/**
 * @brief 设置单个电机的速度因子
 * @param id           电机编号 0~3
 * @param speed_factor 速度因子 = (轮径×π)/(减速比×脉冲比) × 10^6
 *
 * 物理含义：每个编码器脉冲，轮子前进多少（换算成 mm/s 需要乘时间）
 * 公式推导： 轮周长 = D×π；轮转一圈的脉冲数 = 减速比 × 脉冲比
 *           → 单脉冲距离 = D×π/(R×P)
 *           → 速度(mm/s) = 脉冲数 × 单脉冲距离 / 时间(s)
 * 所以 speed = dticks × speed_factor / dt(us)
 */
void Kinematics::set_motor_param(uint8_t id, uint32_t speed_factor)
{
    if (id >= kMaxMotors)
    {
        FISHLOG_WARN("kinematics", "set_motor_param: invalid motor id=%u (max=%u)",
                     static_cast<unsigned>(id), static_cast<unsigned>(kMaxMotors));
        return;
    }
    motor_param_[id].id = id;                           // 记录编号
    motor_param_[id].speed_factor = speed_factor;       // 记录速度因子（本工程由配置传入 ×1000）
    motor_param_[id].last_encoder_tick = 0;             // 上次脉冲数清零（第一次计算时用）
    Serial.printf("init motor param %d: speed_factor=%d\n", id, motor_param_[id].speed_factor);  // 调试打印
}

/**
 * @brief 设置左右轮距（差速模型用）
 * @param wheel_distance 左右轮中心距离，单位 mm
 *
 * 你的车实测 170mm。这个值直接影响角速度计算：
 *   ω = (v_right - v_left) / L
 * L 填小了 → 算出来的转角偏大；填大了 → 偏小。
 */
void Kinematics::set_kinematic_param(float wheel_distance)
{
    wheel_distance_ = wheel_distance;   // 保存轮距
}

/**
 * @brief 设置里程计标定系数（用来修正系统误差）
 * @param calib_mx   麦轮模式：线速度修正系数
 * @param calib_dx   差速模式：线速度修正系数
 * @param calib_myaw 麦轮模式：角速度修正系数
 * @param calib_dyaw 差速模式：角速度修正系数
 *
 * 用途：如果实测发现"走 1 米只算 0.9 米"，把 calib_dx 设为 1/0.9≈1.11 即可，
 *      不用改公式。这是比改 speed_factor 更安全的标定手段。
 */
void Kinematics::set_kinematic_calib(float calib_mx, float calib_dx, float calib_myaw, float calib_dyaw)
{
    calib_mx_ = calib_mx;       // 麦轮线速度系数
    calib_dx_ = calib_dx;       // 差速线速度系数
    calib_myaw_ = calib_myaw;   // 麦轮角速度系数
    calib_dyaw_ = calib_dyaw;   // 差速角速度系数
}

/**
 * @brief 核心：读取编码器 → 算四个轮子速度 → 更新里程计
 * @param current_time 当前时间（微秒，来自 micros()）
 * @param motor_tick1~4 四个编码器的累计脉冲数
 *
 * 调用频率：主循环约 100Hz（delay(10)）
 */
void Kinematics::rebase_motor_ticks(uint32_t current_time, const int32_t ticks[4])
{
    for (size_t i = 0; i < 4; ++i)
    {
        motor_param_[i].last_encoder_tick = ticks[i];
        motor_param_[i].last_update_time = current_time;
        motor_param_[i].motor_speed = 0; // Internal baseline, not a published measured zero.
    }
}

void Kinematics::update_motor_ticks(uint64_t current_time, int32_t motor_tick1, int32_t motor_tick2, int32_t motor_tick3, int32_t motor_tick4)
{
    uint32_t dt = current_time - motor_param_[0].last_update_time;  // 距上次的时间差（微秒）
    // Keep the previous encoder baseline until a nonzero interval is available.
    if (dt == 0) return;
    static int32_t dticks[4];      // 本次时间内的脉冲增量
    static int32_t motor_ticks[4]; // 当前四个编码器的累计脉冲

    motor_ticks[0] = motor_tick1;  // 轮 1 累计脉冲
    motor_ticks[1] = motor_tick2;  // 轮 2 累计脉冲
    motor_ticks[2] = motor_tick3;  // 轮 3 累计脉冲
    motor_ticks[3] = motor_tick4;  // 轮 4 累计脉冲

    for (int index = 0; index < 4; index++)   // 四个轮子分别计算
    {
        // Defined modular arithmetic, then explicit sign conversion; no
        // implementation-defined int64->int32 narrowing at signed rollover.
        const uint32_t delta = static_cast<uint32_t>(motor_ticks[index]) -
            static_cast<uint32_t>(motor_param_[index].last_encoder_tick);
        const int64_t signed_delta = delta <= INT32_MAX ? static_cast<int64_t>(delta) :
            static_cast<int64_t>(delta) - (int64_t{1} << 32);
        dticks[index] = static_cast<int32_t>(signed_delta);
        // Cast before division and retain the fraction through the PID/odom path.
        motor_param_[index].motor_speed = static_cast<float>(dticks[index]) *
            static_cast<float>(motor_param_[index].speed_factor) / static_cast<float>(dt);
        motor_param_[index].last_encoder_tick = motor_ticks[index];  // 记录本次脉冲，供下次用
        motor_param_[index].last_update_time = current_time;         // 记录本次时间
    }

    this->update_bot_odom_(dt);   // 用四个轮速更新里程计
}

/**
 * @brief 里程计推算：轮速 → 机器人速度 → 位姿积分
 * @param dt 时间差（微秒）
 *
 * 这是"轮式里程计"的经典做法：
 *   速度 × 时间 = 位移（先在车体坐标系算，再按当前朝向旋转到世界坐标系）
 */
void Kinematics::update_bot_odom_(uint32_t dt)
{
    static float linear_x_speed, linear_y_speed, angular_speed;  // 车体速度
    float dt_s = static_cast<float>(dt) * 1e-6f;   // 微秒 → 秒，不先截断到毫秒

    // 正解：四个轮速 → 车体速度
    this->kinematic_forward(motor_param_[0].motor_speed,   // 轮1（左前）速度 mm/s
                            motor_param_[1].motor_speed,   // 轮2（右前）
                            motor_param_[2].motor_speed,   // 轮3（左后）
                            motor_param_[3].motor_speed,   // 轮4（右后）
                            linear_x_speed,                // 输出：前进速度 mm/s
                            linear_y_speed,                // 输出：横移速度（差速车恒为0）
                            angular_speed);                // 输出：角速度 rad/s

    odom_.angular_speed = angular_speed;              // 保存角速度
    odom_.linear_x_speed = linear_x_speed / 1000;     // mm/s → m/s（ROS 用 m/s）
    odom_.linear_y_speed = linear_y_speed / 1000;     // mm/s → m/s

    if (motion_motion_ == MOTION_OMNIDIRECTIONAL)     // 麦轮模式
    {
        odom_.linear_x_speed *= calib_mx_;            // 用麦轮的线速度系数修正
        odom_.angular_speed *= calib_myaw_;           // 用麦轮的角速度系数修正
    }
    else                                              // 差速模式（你的车）
    {
        odom_.linear_x_speed *= calib_dx_;            // 用差速的线速度系数修正
        odom_.angular_speed *= calib_dyaw_;           // 用差速的角速度系数修正
    }

    /* 位姿积分：把车体速度按当前朝向投影到世界坐标系 */
    // x 方向位移 = 前进分量×cos(yaw) + 横移分量×sin(yaw)
    odom_.x += odom_.linear_x_speed * cos(odom_.yaw) * dt_s + odom_.linear_y_speed * sin(odom_.yaw) * dt_s;
    // y 方向位移 = 横移分量×cos(yaw) + 前进分量×sin(yaw)
    odom_.y += odom_.linear_y_speed * cos(odom_.yaw) * dt_s + odom_.linear_x_speed * sin(odom_.yaw) * dt_s;
    // 角度积分：角速度 × 时间
    odom_.yaw += odom_.angular_speed * dt_s;
    // 规整到 [-π, π]，防止数值无限增长
    Kinematics::TransAngleInPI(odom_.yaw, odom_.yaw);
    // Serial.printf("odom(%f,%f)\n", odom_.x, odom_.y);   // 调试打印（已注释）
}

/**
 * @brief 逆解：车体速度 → 四个轮子目标速度
 * @param linear_x_speed 前进速度 mm/s
 * @param linear_y_speed 横移速度 mm/s（差速车忽略）
 * @param angular_speed  角速度 rad/s
 * @param out_wheel_speed1~4 输出：四个轮子的目标速度 mm/s
 *
 * 调用时机：收到 /cmd_vel 时（callback_twist_subscription_）
 */
void Kinematics::kinematic_inverse(float linear_x_speed, float linear_y_speed, float angular_speed,
                                   float &out_wheel_speed1, float &out_wheel_speed2, float &out_wheel_speed3, float &out_wheel_speed4)
{
    if (motion_motion_ == MOTION_OMNIDIRECTIONAL)   // 麦轮：四轮独立解算
    {
        out_wheel_speed1 = linear_x_speed - linear_y_speed - angular_speed * (wheel_distance_a_and_b_);  // 左前
        out_wheel_speed2 = linear_x_speed + linear_y_speed + angular_speed * (wheel_distance_a_and_b_);  // 右前
        out_wheel_speed3 = linear_x_speed + linear_y_speed - angular_speed * (wheel_distance_a_and_b_);  // 左后
        out_wheel_speed4 = linear_x_speed - linear_y_speed + angular_speed * (wheel_distance_a_and_b_);  // 右后
    }
    else if (motion_motion_ == MOTION_DIFFERENTIAL_DRIVE)   // 差速：左右各一组
    {
        // 转弯时内侧轮慢、外侧轮快，差值是 ω×L
        out_wheel_speed1 = linear_x_speed - (angular_speed * wheel_distance_ / 2);  // 左前 = v - ωL/2
        out_wheel_speed3 = linear_x_speed - (angular_speed * wheel_distance_ / 2);  // 左后 = 同左前（同组同速）
        out_wheel_speed2 = linear_x_speed + (angular_speed * wheel_distance_ / 2);  // 右前 = v + ωL/2
        out_wheel_speed4 = linear_x_speed + (angular_speed * wheel_distance_ / 2);  // 右后 = 同右前
    }
}

bool Kinematics::check_safe_divisor_(float denom, const char *label)
{
    constexpr float kMinDivisorAbs = 1e-6f;
    constexpr uint32_t kDivGuardWarnThrottle = 100;
    if (std::isfinite(denom) && std::fabs(denom) >= kMinDivisorAbs)
    {
        return true;
    }
    if ((div_guard_warn_count_ % kDivGuardWarnThrottle) == 0)
    {
        FISHLOG_WARN("kinematics", "invalid divisor %s=%f, clamping angular_speed=0 (count=%lu)",
                     label, static_cast<double>(denom), static_cast<unsigned long>(div_guard_warn_count_ + 1));
    }
    ++div_guard_warn_count_;
    return false;
}

/**
 * @brief 正解：四个轮子速度 → 车体速度
 * @param wheel1_speed~4 四个轮子的实测速度 mm/s
 * @param linear_x_speed  输出：前进速度 mm/s
 * @param linear_y_speed  输出：横移速度 mm/s
 * @param angular_speed   输出：角速度 rad/s
 */
void Kinematics::kinematic_forward(float wheel1_speed, float wheel2_speed, float wheel3_speed, float wheel4_speed,
                                   float &linear_x_speed, float &linear_y_speed, float &angular_speed)
{
    if (motion_motion_ == MOTION_OMNIDIRECTIONAL)   // 麦轮
    {
        linear_x_speed = (wheel1_speed + wheel2_speed + wheel3_speed + wheel4_speed) / 4.0f;   // 四轮平均
        linear_y_speed = (-wheel1_speed + wheel2_speed + wheel3_speed - wheel4_speed) / 4.0f;  // 横移分量
        const float denom = 4.0f * wheel_distance_a_and_b_;
        if (!check_safe_divisor_(denom, "4*wheel_dist_ab"))
        {
            angular_speed = 0.0f;
        }
        else
        {
            angular_speed = float(-wheel1_speed + wheel2_speed - wheel3_speed + wheel4_speed) / denom;  // 旋转分量
        }
    }
    else if (motion_motion_ == MOTION_DIFFERENTIAL_DRIVE)   // 差速（你的车）
    {
        linear_x_speed = (wheel1_speed + wheel2_speed + wheel3_speed + wheel4_speed) / 4.0f;   // 前进 = 四轮平均
        linear_y_speed = 0.0f;   // 差速车不能横移，恒为 0（所以 odom 的 y 不会漂）
        // 角速度 = (右轮和 - 左轮和) / (2L)
        // 左轮 = 轮1+轮3，右轮 = 轮2+轮4；除以 2L 是因为每组有两个轮子
        const float denom = 2.0f * wheel_distance_;
        if (!check_safe_divisor_(denom, "2*wheel_dist"))
        {
            angular_speed = 0.0f;
        }
        else
        {
            angular_speed = (wheel2_speed + wheel4_speed - wheel1_speed - wheel3_speed) / denom;
        }
    }
    // Serial.printf(...)   // 调试打印（已注释）
}

/**
 * @brief 获取里程计数据（每次调用都会顺便刷新四元数）
 * @return odom_t 引用（x, y, yaw, 四元数, 线速度, 角速度）
 */
odom_t &Kinematics::odom()
{
    // 把当前 yaw 转成四元数塞进去（ROS 的 Odometry 消息必须用四元数表示姿态）
    Kinematics::Euler2Quaternion(0, 0, odom_.yaw, odom_.quaternion);
    return odom_;   // 返回引用，调用者可直接读字段
}

/**
 * @brief 切换运动模型
 * @param model MOTION_DIFFERENTIAL_DRIVE（差速）或 MOTION_OMNIDIRECTIONAL（麦轮）
 */
void Kinematics::set_motion_model(motion_model_t model)
{
    motion_motion_ = model;   // 本工程开机时根据配置 $motion 设置
}

/**
 * @brief 读取某个轮子的当前速度
 * @param id 轮子编号 0~3
 * @return 速度 mm/s
 */
float Kinematics::motor_speed(uint8_t id)
{
    if (id >= kMaxMotors)
    {
        FISHLOG_WARN("kinematics", "motor_speed: invalid motor id=%u (max=%u)",
                     static_cast<unsigned>(id), static_cast<unsigned>(kMaxMotors));
        return 0.0f;
    }
    return motor_param_[id].motor_speed;   // 供 PID 和调试话题使用
}

/**
 * @brief 设置麦轮的两个几何参数 a、b
 * @param wheel_distance_a 轮子到中心纵向距离
 * @param wheel_distance_b 轮子到中心横向距离
 *
 * 麦轮需要 a+b 作为等效力臂；本参数对差速模式无影响。
 */
void Kinematics::set_kinematic_param(float wheel_distance_a, float wheel_distance_b)
{
    wheel_distance_a_ = wheel_distance_a;                              // 保存 a
    wheel_distance_b_ = wheel_distance_b;                              // 保存 b
    wheel_distance_a_and_b_ = (wheel_distance_a_ + wheel_distance_b_) / 2;  // 平均力臂（麦轮逆解用）
}
